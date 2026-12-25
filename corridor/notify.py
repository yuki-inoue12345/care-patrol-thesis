"""Staff notification payload builder, real multipart HTTP transport, and dual-lane bounded async queue.

Design rules (v13):
- Strict separation between external staff-facing payload and local audit data.
- Never includes ASR transcripts (`transcript`, `asr_text`, `utterances`, etc.)
  or raw exception strings / local NUC filesystem paths in external payloads:
  external `audio_error` and `image_error` use ONLY allowlisted fixed error codes and Japanese messages.
- Real file upload via `multipart/form-data` (`metadata` JSON + `staff_image` + `audio`).
  If an expected attachment file is missing at send time, NEVER pretend it succeeded:
  explicitly mark `image_status='missing'` / `audio_status='processing_failed'` with fixed error codes
  while still delivering all available information in one notification (and never blocking fall alerts).
- Authentication token read from `auth_token` arg or `CARE_NOTIFY_TOKEN` env var (never hardcoded).
- Server acceptance is only recorded after HTTP 2xx with `accepted=true`; `delivered_at` is
  captured strictly AFTER server acceptance returns (never before HTTP send) and is never
  reused across different processes/boot sessions.
- Separate bounded priority lane (`fall_suspect`) and normal lane (max 2 worker threads total,
  independent queue capacities) and a separate `_spool_lock` so disk I/O / compaction NEVER blocks
  `Runtime.tick()` or the priority lane.
- Durable fsync-backed spooling (`unsent_notifications.jsonl` + `accepted_notifications.jsonl`):
  never evicts an unsent notification from RAM before confirming durable disk write; aligns
  accepted-key dedup retention with server `retention_days` (default 7 days).
- Non-blocking asynchronous `HttpResumePoller` (1 dedicated daemon thread) with ACK retry,
  explicit failure retention (no silent drops on queue overflow), and clean shutdown.
"""
from collections import OrderedDict, deque
from datetime import datetime, timezone
import json
import mimetypes
import os
from pathlib import Path
import re
import shutil
import threading
import time
import urllib.error
import urllib.request
import uuid

FORBIDDEN_EXTERNAL_KEYS = frozenset({
    'transcript', 'asr_text', 'utterances', 'recognized_text', 'raw_text',
    'local_path', 'staff_image_path', 'raw_image_path', 'audio_path',
    'file_path', 'folder', 'raw_audio_error',
})

ALLOWED_TYPES = frozenset({'normal', 'fall_suspect'})
ALLOWED_AUDIO_STATUS = frozenset({'ok', 'not_applicable', 'capture_failed', 'processing_failed'})
ALLOWED_IMAGE_STATUS = frozenset({'ok', 'missing', 'not_applicable'})
ALLOWED_POSITION_SOURCES = frozenset({'robot_pose_at_detection', 'estimated_person_pose', 'unavailable'})

AUDIO_ERROR_CATALOG = {
    'CAPTURE_FAILED': '録音に失敗しました。',
    'PROCESSING_FAILED': '音声の加工処理に失敗しました。',
    'AUDIO_FILE_MISSING': '音声ファイルが見つからないため添付できませんでした。',
    'WORKER_BUSY': '前の音声処理中のため音声を添付できませんでした。',
    'STOP_PROOF_EXPIRED': '停止確認の有効期限切れにより録音を中断しました。',
    'UNKNOWN_AUDIO_ERROR': '音声処理でエラーが発生しました。',
}

IMAGE_ERROR_CATALOG = {
    'IMAGE_MISSING': '職員向け画像を取得できませんでした。',
    'IMAGE_UNAVAILABLE': '画像を添付できませんでした。',
}

_LOCAL_PATH_RE = re.compile(
    r"(?:file://[^\s'\"<>]+|[A-Za-z]:\\[^\s'\"<>]+|~/(?:[^\s'\"<>]+)|(?:\.\.?/[^\s'\"<>]+)|(?:/[^\s'\"<>:]+){2,})"
)


def sanitize_error_text(exc_or_msg, *, max_len=240):
    """Strip local filesystem paths (absolute, ~/, relative, file://) from error strings for internal/diagnostic use."""
    if exc_or_msg is None:
        return None
    text = str(exc_or_msg).strip()
    if not text:
        return None
    cleaned = _LOCAL_PATH_RE.sub('[redacted_path]', text)
    return cleaned[:int(max_len)]


def classify_audio_error(audio_status, raw_error=None):
    """Map any raw exception/error into an allowlisted (error_code, fixed_japanese_message) pair.

    Never passes arbitrary exception strings or filesystem paths into external staff notifications.
    """
    if audio_status in ('ok', 'not_applicable') and not raw_error:
        return None, None
    raw_str = str(raw_error or '')
    if raw_str in AUDIO_ERROR_CATALOG:
        return raw_str, AUDIO_ERROR_CATALOG[raw_str]
    low = raw_str.lower()
    if '失効' in raw_str or 'expired' in low:
        code = 'STOP_PROOF_EXPIRED'
    elif 'previous_worker_busy' in low or 'worker_busy' in low:
        code = 'WORKER_BUSY'
    elif 'missing' in low or 'not_found' in low or 'filenotfound' in low or 'no such file' in low:
        code = 'AUDIO_FILE_MISSING'
    elif audio_status == 'capture_failed':
        code = 'CAPTURE_FAILED'
    elif audio_status == 'processing_failed':
        code = 'PROCESSING_FAILED'
    else:
        code = 'UNKNOWN_AUDIO_ERROR'
    return code, AUDIO_ERROR_CATALOG[code]


def _opaque_ref(path):
    if not path:
        return None
    return Path(path).name


def _ns_to_iso(ts_ns):
    if ts_ns is None:
        return None
    return datetime.fromtimestamp(int(ts_ns) / 1e9, tz=timezone.utc).isoformat()


def _fsync_file(f):
    f.flush()
    os.fsync(f.fileno())


def _fsync_dir(dir_path):
    try:
        fd = os.open(str(dir_path), os.O_RDONLY)
        try:
            os.fsync(fd)
        finally:
            os.close(fd)
    except OSError:
        pass


def build_staff_notification(
    *,
    encounter_id,
    notification_type,
    staff_image_path,
    raw_image_path,
    audio_path=None,
    audio_status='ok',
    audio_error=None,
    image_status=None,
    image_error_code=None,
    position=None,
    position_source=None,
    detected_at_ns=None,
    notification_created_at_ns=None,
    recording_started_at_ns=None,
    recording_ended_at_ns=None,
    track_id=None,
    person_count=1,
    fall_suspect=False,
    fall_evidence=None,
):
    """Build (external_payload, internal_audit) strictly separating external vs local-only fields."""
    if not encounter_id:
        raise ValueError('encounter_id is required')
    if notification_type not in ALLOWED_TYPES:
        raise ValueError(f'unsupported notification_type: {notification_type}')
    if audio_status not in ALLOWED_AUDIO_STATUS:
        raise ValueError(f'unsupported audio_status: {audio_status}')

    created_ns = int(time.time_ns() if notification_created_at_ns is None else notification_created_at_ns)
    det_ns = int(created_ns if detected_at_ns is None else detected_at_ns)

    pos_clean = None
    if isinstance(position, dict) and 'x' in position and 'y' in position:
        try:
            x_val = float(position['x'])
            y_val = float(position['y'])
            if x_val == x_val and y_val == y_val:
                pos_clean = dict(x=round(x_val, 3), y=round(y_val, 3))
                if 'ros_ns' in position and position['ros_ns'] is not None:
                    pos_clean['ros_ns'] = int(position['ros_ns'])
        except (TypeError, ValueError):
            pos_clean = None

    if pos_clean is None:
        pos_src = 'unavailable'
    else:
        pos_src = position_source if position_source in ALLOWED_POSITION_SOURCES else 'robot_pose_at_detection'

    # Strict allowlist mapping for audio_error (no raw exception strings or local paths externally).
    aud_code, aud_msg = classify_audio_error(audio_status, audio_error)

    # Image status explicitness.
    if image_status is not None and image_status in ALLOWED_IMAGE_STATUS:
        img_st = image_status
    elif staff_image_path:
        img_st = 'ok'
    else:
        img_st = 'missing'

    if img_st == 'missing':
        img_code = image_error_code if image_error_code in IMAGE_ERROR_CATALOG else 'IMAGE_MISSING'
        img_msg = IMAGE_ERROR_CATALOG[img_code]
        staff_img_ref = None
    else:
        img_code = None
        img_msg = None
        staff_img_ref = _opaque_ref(staff_image_path)

    payload = dict(
        schema_version=2,
        encounter_id=str(encounter_id),
        notification_type=str(notification_type),
        staff_image_ref=staff_img_ref,
        raw_image_ref=_opaque_ref(raw_image_path),
        image_status=img_st,
        image_error_code=img_code,
        image_error=img_msg,
        image_error_message=img_msg,
        audio_ref=_opaque_ref(audio_path) if audio_status == 'ok' else None,
        audio_status=str(audio_status),
        audio_error_code=aud_code,
        audio_error=aud_msg,
        position=pos_clean,
        position_source=pos_src,
        detected_at_ns=det_ns,
        detected_at_iso=_ns_to_iso(det_ns),
        notification_created_at_ns=created_ns,
        notification_created_at_iso=_ns_to_iso(created_ns),
        recording_started_at_ns=(int(recording_started_at_ns) if recording_started_at_ns is not None else None),
        recording_ended_at_ns=(int(recording_ended_at_ns) if recording_ended_at_ns is not None else None),
        track_id=(int(track_id) if isinstance(track_id, int) else (str(track_id) if track_id is not None else None)),
        person_count=max(0, int(person_count)),
        fall_suspect=bool(fall_suspect or notification_type == 'fall_suspect'),
        fall_evidence=(dict(fall_evidence) if isinstance(fall_evidence, dict) else None),
    )

    for k in FORBIDDEN_EXTERNAL_KEYS:
        if k in payload:
            raise AssertionError(f'forbidden external key leaked: {k}')

    internal_audit = dict(
        encounter_id=str(encounter_id),
        staff_image_local_path=str(staff_image_path) if staff_image_path else None,
        raw_image_local_path=str(raw_image_path) if raw_image_path else None,
        audio_local_path=str(audio_path) if audio_path else None,
        raw_audio_error=(str(audio_error)[:500] if audio_error else None),
    )
    return payload, internal_audit


def encode_multipart_formdata(fields, files):
    """Encode text fields and binary files into an RFC 7578 multipart/form-data body."""
    boundary = f'----CarePatrolBoundary{uuid.uuid4().hex}'
    chunks = []
    for name, value in fields.items():
        chunks.append(f'--{boundary}\r\n'.encode('ascii'))
        chunks.append(f'Content-Disposition: form-data; name="{name}"\r\n\r\n'.encode('utf-8'))
        chunks.append(str(value).encode('utf-8'))
        chunks.append(b'\r\n')
    for field_name, filename, content_type, data in files:
        safe_name = Path(filename).name.replace('"', '_')
        chunks.append(f'--{boundary}\r\n'.encode('ascii'))
        chunks.append(
            f'Content-Disposition: form-data; name="{field_name}"; filename="{safe_name}"\r\n'.encode('utf-8')
        )
        chunks.append(f'Content-Type: {content_type}\r\n\r\n'.encode('ascii'))
        chunks.append(bytes(data))
        chunks.append(b'\r\n')
    chunks.append(f'--{boundary}--\r\n'.encode('ascii'))
    body = b''.join(chunks)
    content_type = f'multipart/form-data; boundary={boundary}'
    return body, content_type


def _resolve_robot_auth_token(explicit_token):
    """Resolve robot-side auth token.

    In external mode (CARE_EXTERNAL_MODE=1), strictly uses CARE_ROBOT_TOKEN only
    (no fallback to CARE_NOTIFY_TOKEN and no override from legacy notify_auth_token).
    In local mode, preserves: explicit non-empty value > CARE_ROBOT_TOKEN > CARE_NOTIFY_TOKEN.
    """
    if os.environ.get('CARE_EXTERNAL_MODE', '').strip().lower() in ('1', 'true', 'yes'):
        return os.environ.get('CARE_ROBOT_TOKEN', '').strip()
    if explicit_token is not None:
        tok = str(explicit_token).strip()
        if tok:
            return tok
    return (
        os.environ.get('CARE_ROBOT_TOKEN', '').strip()
        or os.environ.get('CARE_NOTIFY_TOKEN', '').strip()
    )


class HttpStaffNotifier:
    """Multipart HTTP staff notification sender.

    Sends `metadata` JSON + actual `staff_image` + actual `audio` files via `multipart/form-data`.
    Never pretends a missing attachment succeeded: verifies file presence before send and marks
    missing image/audio explicitly in the outgoing metadata while still delivering available info.
    """

    def __init__(self, notify_url=None, *, timeout_s=5.0, auth_token=None, headers=None):
        self.notify_url = (notify_url or '').strip() or None
        self.timeout_s = float(timeout_s)
        self.auth_token = auth_token
        self.headers = dict(headers or {})

    def _auth_headers(self):
        token = _resolve_robot_auth_token(self.auth_token)
        hdrs = dict(self.headers)
        if token:
            hdrs['X-Care-Token'] = token
        return hdrs

    def send(self, payload, *, attachments=None):
        if not self.notify_url:
            return dict(
                accepted=False,
                transport='unconfigured',
                error='notify_url is not configured (external staff notification server unconnected)',
            )
        attachments = attachments or {}
        out_payload = dict(payload)
        files = []
        missing_attachments = []

        img_path = attachments.get('staff_image_local_path') or attachments.get('staff_image_path')
        if img_path:
            if Path(img_path).is_file():
                ctype = mimetypes.guess_type(str(img_path))[0] or 'image/jpeg'
                files.append(('staff_image', Path(img_path).name, ctype, Path(img_path).read_bytes()))
                out_payload['image_status'] = 'ok'
                out_payload['image_error_code'] = None
                out_payload['image_error'] = None
                out_payload['image_error_message'] = None
            else:
                missing_attachments.append('staff_image')
                out_payload['staff_image_ref'] = None
                out_payload['image_status'] = 'missing'
                out_payload['image_error_code'] = 'IMAGE_MISSING'
                out_payload['image_error'] = IMAGE_ERROR_CATALOG['IMAGE_MISSING']
                out_payload['image_error_message'] = IMAGE_ERROR_CATALOG['IMAGE_MISSING']
        elif out_payload.get('staff_image_ref') or out_payload.get('image_status') == 'ok':
            missing_attachments.append('staff_image')
            out_payload['staff_image_ref'] = None
            out_payload['image_status'] = 'missing'
            out_payload['image_error_code'] = 'IMAGE_MISSING'
            out_payload['image_error'] = IMAGE_ERROR_CATALOG['IMAGE_MISSING']
            out_payload['image_error_message'] = IMAGE_ERROR_CATALOG['IMAGE_MISSING']

        audio_path = attachments.get('audio_local_path') or attachments.get('audio_path')
        if out_payload.get('audio_status') == 'ok':
            if audio_path and Path(audio_path).is_file():
                files.append(('audio', Path(audio_path).name, 'audio/wav', Path(audio_path).read_bytes()))
            else:
                missing_attachments.append('audio')
                out_payload['audio_ref'] = None
                out_payload['audio_status'] = 'processing_failed'
                out_payload['audio_error_code'] = 'AUDIO_FILE_MISSING'
                out_payload['audio_error'] = AUDIO_ERROR_CATALOG['AUDIO_FILE_MISSING']

        meta_json = json.dumps(out_payload, ensure_ascii=False)
        body, content_type = encode_multipart_formdata({'metadata': meta_json}, files)
        hdrs = {'Content-Type': content_type, **self._auth_headers()}
        req = urllib.request.Request(self.notify_url, data=body, headers=hdrs, method='POST')
        try:
            with urllib.request.urlopen(req, timeout=self.timeout_s) as resp:
                code = int(getattr(resp, 'status', 200))
                raw = resp.read().decode('utf-8', errors='replace')
                parsed = {}
                try:
                    parsed = json.loads(raw) if raw.strip() else {}
                except Exception:
                    parsed = {}
                if 200 <= code < 300 and isinstance(parsed, dict) and parsed.get('accepted') is True:
                    return dict(
                        accepted=True,
                        transport='http_multipart',
                        status_code=code,
                        receipt_id=parsed.get('receipt_id') or parsed.get('id'),
                        deduplicated=bool(parsed.get('deduplicated', False)),
                        files_sent=[f[0] for f in files],
                        missing_attachments=missing_attachments,
                        effective_audio_status=out_payload.get('audio_status'),
                        effective_image_status=out_payload.get('image_status'),
                    )
                return dict(
                    accepted=False,
                    transport='http_multipart',
                    status_code=code,
                    error=parsed.get('error') or f'HTTP {code} without accepted=true',
                )
        except urllib.error.HTTPError as exc:
            return dict(accepted=False, transport='http_multipart', status_code=exc.code, error=f'HTTP {exc.code}')
        except (urllib.error.URLError, TimeoutError, OSError) as exc:
            return dict(accepted=False, transport='http_multipart', error=type(exc).__name__)


class HttpResumePoller:
    """Strictly non-blocking asynchronous HTTP client for polling and acking staff resume requests.

    - Single dedicated daemon thread (`care-resume-poller`): `poll_if_due()` and `ack()` NEVER
      perform network I/O on the `Camera.step()` / `Runtime.tick()` control thread.
    - Retries failed ACKs up to `max_ack_retries`, then retains unacknowledged items in
      `unacked_failed` with explicit logging (no silent drops on queue overflow or ACK failure).
    """

    def __init__(self, base_url=None, *, auth_token=None, timeout_s=1.5, poll_interval_s=2.0,
                 clock=time.monotonic, max_ack_queue=128, max_fetched=64,
                 max_ack_retries=5, ack_retry_interval_s=1.0,
                 failed_ack_retry_interval_s=15.0, max_failed_ack_cycles=6, log=None):
        url = (base_url or '').strip().rstrip('/')
        if url.endswith('/api/notifications'):
            url = url[:-len('/api/notifications')]
        self.base_url = url or None
        self.auth_token = auth_token
        self.timeout_s = float(timeout_s)
        self.poll_interval_s = float(poll_interval_s)
        self.clock = clock
        self.max_ack_queue = max(4, int(max_ack_queue))
        self.max_fetched = max(8, int(max_fetched))
        self.max_ack_retries = max(1, int(max_ack_retries))
        self.ack_retry_interval_s = float(ack_retry_interval_s)
        self.failed_ack_retry_interval_s = max(0.05, float(failed_ack_retry_interval_s))
        self.max_failed_ack_cycles = max(1, int(max_failed_ack_cycles))
        self.log = log or (lambda *a, **kw: None)
        self._lock = threading.Lock()
        self._cv = threading.Condition(self._lock)
        self._last_poll_trigger = None
        self._last_failed_ack_retry = None
        self.ack_retry_cycles_exhausted = 0
        self._poll_requested = False
        self._poll_inflight = False
        self._ack_inflight = False
        self._fetched = []
        self._ack_q = OrderedDict()
        self.unacked_failed = OrderedDict()
        self.unacked_overflow = OrderedDict()
        self.ack_overflow_events = 0
        self.fetched_overflow_events = 0
        self._closed = False
        self._worker = None

    def _headers(self):
        token = _resolve_robot_auth_token(self.auth_token)
        hdrs = {'Accept': 'application/json'}
        if token:
            hdrs['X-Care-Token'] = token
        return hdrs

    def _ensure_worker(self):
        if not self.base_url or self._closed:
            return
        if self._worker is None or not self._worker.is_alive():
            self._worker = threading.Thread(
                target=self._run_loop, daemon=True, name='care-resume-poller',
            )
            self._worker.start()

    def _do_http_poll(self):
        req = urllib.request.Request(f'{self.base_url}/api/resume/pending', headers=self._headers(), method='GET')
        try:
            with urllib.request.urlopen(req, timeout=self.timeout_s) as resp:
                data = json.loads(resp.read().decode('utf-8', errors='replace') or '{}')
                self._last_poll_ok = True
                return list(data.get('requests') or [])
        except Exception:
            self._last_poll_ok = False
            return []

    def _do_http_ack(self, request_id, status, note):
        body = json.dumps({'status': status, 'note': note}).encode('utf-8')
        hdrs = {'Content-Type': 'application/json', **self._headers()}
        req = urllib.request.Request(
            f'{self.base_url}/api/resume/{int(request_id)}/ack',
            data=body, headers=hdrs, method='POST',
        )
        try:
            with urllib.request.urlopen(req, timeout=self.timeout_s) as resp:
                return 200 <= int(getattr(resp, 'status', 200)) < 300
        except Exception:
            return False

    def _next_due_ack_locked(self, now_mono):
        earliest = None
        for req_id, item in list(self._ack_q.items()):
            due_at = item['next_retry_at']
            if now_mono >= due_at:
                return self._ack_q.pop(req_id), 0.0
            if earliest is None or due_at < earliest:
                earliest = due_at
        wait_s = max(0.02, min(0.5, (earliest - now_mono))) if earliest is not None else 0.5
        return None, wait_s

    def _run_loop(self):
        while True:
            do_poll = False
            ack_item = None
            with self._cv:
                while True:
                    if self._closed and not self._ack_q:
                        return
                    now_mono = time.monotonic()
                    ack_item, wait_s = self._next_due_ack_locked(now_mono)
                    if ack_item is not None:
                        self._ack_inflight = True
                        break
                    if self._poll_requested and not self._closed:
                        self._poll_requested = False
                        do_poll = True
                        self._poll_inflight = True
                        break
                    if self._closed:
                        # Closed while retrying delayed ACKs -> do not hang indefinitely
                        return
                    self._cv.wait(timeout=wait_s)

            if ack_item is not None:
                ok = False
                try:
                    ok = self._do_http_ack(ack_item['request_id'], ack_item['status'], ack_item['note'])
                finally:
                    with self._cv:
                        if not ok:
                            attempts = int(ack_item.get('attempts', 0)) + 1
                            req_id = ack_item['request_id']
                            if attempts < self.max_ack_retries and not self._closed:
                                ack_item['attempts'] = attempts
                                ack_item['next_retry_at'] = time.monotonic() + self.ack_retry_interval_s
                                self._ack_q[req_id] = ack_item
                            else:
                                ack_item['attempts'] = attempts
                                self.unacked_failed[req_id] = dict(ack_item)
                                while len(self.unacked_failed) > self.max_ack_queue:
                                    self.unacked_failed.popitem(last=False)
                                self.log('再開要求ACK上限到達・未確認保持',
                                         request_id=req_id, status=ack_item['status'], attempts=attempts)
                        else:
                            self.unacked_failed.pop(ack_item['request_id'], None)
                            self.unacked_overflow.pop(ack_item['request_id'], None)
                            # Promote one overflow item if room opened
                            if self.unacked_overflow and len(self._ack_q) < self.max_ack_queue:
                                ov_id, ov_item = self.unacked_overflow.popitem(last=False)
                                ov_item['next_retry_at'] = time.monotonic()
                                self._ack_q[ov_id] = ov_item
                        self._ack_inflight = False
                        self._cv.notify_all()
            elif do_poll:
                reqs = []
                self._last_poll_ok = False
                try:
                    reqs = self._do_http_poll()
                finally:
                    with self._cv:
                        for item in reqs:
                            if len(self._fetched) >= self.max_fetched:
                                self.fetched_overflow_events += 1
                                self.log('再開要求取得キュー上限警告', max_fetched=self.max_fetched)
                                break
                            self._fetched.append(item)
                        if self._last_poll_ok and not self._closed:
                            self._promote_failed_acks_locked()
                        self._poll_inflight = False
                        self._cv.notify_all()

    def poll_if_due(self, now=None):
        """Non-blocking: trigger background GET if interval elapsed, and drain already-fetched requests."""
        if not self.base_url:
            return []
        t = self.clock() if now is None else float(now)
        with self._cv:
            if (self._last_poll_trigger is None or t - self._last_poll_trigger >= self.poll_interval_s):
                if not self._poll_inflight and not self._poll_requested:
                    self._last_poll_trigger = t
                    self._poll_requested = True
                    self._ensure_worker()
                    self._cv.notify_all()
            drained = list(self._fetched)
            self._fetched.clear()
        return drained

    def ack(self, request_id, *, status='consumed', note=''):
        """Non-blocking: enqueue async POST /api/resume/<id>/ack with retry and overflow retention."""
        if not self.base_url or request_id is None:
            return False
        rid = int(request_id)
        item = dict(
            request_id=rid,
            status=str(status),
            note=str(note),
            attempts=0,
            next_retry_at=0.0,
        )
        with self._cv:
            if self._closed:
                return False
            if rid in self._ack_q:
                self._ack_q[rid].update(status=item['status'], note=item['note'])
                return True
            if len(self._ack_q) >= self.max_ack_queue:
                self.ack_overflow_events += 1
                self.unacked_overflow[rid] = item
                while len(self.unacked_overflow) > self.max_ack_queue:
                    self.unacked_overflow.popitem(last=False)
                self.log('再開要求ACKキュー満杯・未確認保持', request_id=rid, status=item['status'])
                return False
            self._ack_q[rid] = item
            self._ensure_worker()
            self._cv.notify_all()
        return True

    def _promote_failed_acks_locked(self):
        requeued = 0
        for src in (self.unacked_overflow, self.unacked_failed):
            for rid in list(src.keys()):
                if len(self._ack_q) >= self.max_ack_queue:
                    break
                item = src[rid]
                cycles = int(item.get('retry_cycles', 0))
                if cycles >= self.max_failed_ack_cycles:
                    continue
                src.pop(rid)
                item['retry_cycles'] = cycles + 1
                item['attempts'] = 0
                item['next_retry_at'] = 0.0
                self._ack_q[rid] = item
                requeued += 1
        return requeued

    def retry_failed_acks(self):
        """Re-enqueue previously failed or overflowed ACK items for another bounded retry cycle."""
        with self._cv:
            if self._closed:
                return 0
            requeued = self._promote_failed_acks_locked()
            if requeued:
                self._ensure_worker()
                self._cv.notify_all()
        return requeued

    def retry_failed_acks_if_due(self, now=None):
        """Non-blocking periodic trigger to re-enqueue failed/overflowed ACKs without unbounded loops."""
        if not self.base_url:
            return 0
        t = self.clock() if now is None else float(now)
        with self._cv:
            if self._closed or (not self.unacked_failed and not self.unacked_overflow):
                return 0
            if (self._last_failed_ack_retry is not None
                    and t - self._last_failed_ack_retry < self.failed_ack_retry_interval_s):
                return 0
            self._last_failed_ack_retry = t
            requeued = self._promote_failed_acks_locked()
            if requeued:
                self._ensure_worker()
                self._cv.notify_all()
        return requeued

    def wait_idle(self, timeout=2.0):
        deadline = time.monotonic() + float(timeout)
        with self._cv:
            while self._poll_requested or self._poll_inflight or self._ack_q or self._ack_inflight:
                rem = deadline - time.monotonic()
                if rem <= 0:
                    return False
                self._cv.wait(timeout=min(0.1, rem))
        return True

    def close(self, timeout=2.0):
        with self._cv:
            self._closed = True
            self._cv.notify_all()
        if self._worker and self._worker.is_alive():
            self._worker.join(timeout=timeout)


class HttpStatusPublisher:
    """Strictly non-blocking async HTTP publisher for periodic robot status (/api/status).

    Coalesces the latest `(phase, detail)` snapshot in memory (zero queue growth) and dispatches
    on a single daemon thread so detection, approach, stop, recording, and patrol control never block.
    """

    def __init__(self, base_url=None, *, auth_token=None, timeout_s=1.5,
                 publish_interval_s=5.0, min_change_interval_s=0.25,
                 clock=time.monotonic, log=None):
        url = (base_url or '').strip().rstrip('/')
        if url.endswith('/api/notifications'):
            url = url[:-len('/api/notifications')]
        elif url.endswith('/api/status'):
            url = url[:-len('/api/status')]
        self.base_url = url or None
        self.auth_token = auth_token
        self.timeout_s = float(timeout_s)
        self.publish_interval_s = max(0.1, float(publish_interval_s))
        self.min_change_interval_s = max(0.0, float(min_change_interval_s))
        self.clock = clock
        self.log = log or (lambda *a, **kw: None)
        self._lock = threading.Lock()
        self._cv = threading.Condition(self._lock)
        self._pending_snapshot = None
        self._last_triggered_at = None
        self._last_triggered_snapshot = None
        self._inflight = False
        self._closed = False
        self._worker = None
        self.sent_count = 0
        self.failed_count = 0

    def _headers(self):
        token = _resolve_robot_auth_token(self.auth_token)
        hdrs = {'Content-Type': 'application/json', 'Accept': 'application/json'}
        if token:
            hdrs['X-Care-Token'] = token
        return hdrs

    def _ensure_worker(self):
        if not self.base_url or self._closed:
            return
        if self._worker is None or not self._worker.is_alive():
            self._worker = threading.Thread(
                target=self._run_loop, daemon=True, name='care-status-publisher',
            )
            self._worker.start()

    def _do_http_post(self, phase, detail):
        body = json.dumps({'phase': str(phase or 'unknown'), 'detail': str(detail or '')},
                          ensure_ascii=False).encode('utf-8')
        req = urllib.request.Request(
            f'{self.base_url}/api/status', data=body, headers=self._headers(), method='POST',
        )
        try:
            with urllib.request.urlopen(req, timeout=self.timeout_s) as resp:
                return 200 <= int(getattr(resp, 'status', 200)) < 300
        except Exception:
            return False

    def _run_loop(self):
        while True:
            snap = None
            with self._cv:
                while self._pending_snapshot is None and not self._closed:
                    self._cv.wait(timeout=0.5)
                if self._closed and self._pending_snapshot is None:
                    return
                snap = self._pending_snapshot
                self._pending_snapshot = None
                self._inflight = True
            if snap is not None:
                ok = False
                try:
                    ok = self._do_http_post(snap[0], snap[1])
                finally:
                    with self._cv:
                        if ok:
                            self.sent_count += 1
                        else:
                            self.failed_count += 1
                        self._inflight = False
                        self._cv.notify_all()

    def publish_if_due(self, phase, detail='', now=None):
        """Non-blocking: coalesce latest status and wake worker on phase change or heartbeat interval."""
        if not self.base_url:
            return False
        t = self.clock() if now is None else float(now)
        snap = (str(phase or 'unknown'), str(detail or '')[:120])
        with self._cv:
            if self._closed:
                return False
            changed = (self._last_triggered_snapshot is None or snap[0] != self._last_triggered_snapshot[0])
            due = (
                self._last_triggered_at is None
                or (t - self._last_triggered_at >= self.publish_interval_s)
                or (changed and (t - self._last_triggered_at >= self.min_change_interval_s))
            )
            if not due:
                return False
            self._last_triggered_at = t
            self._last_triggered_snapshot = snap
            self._pending_snapshot = snap
            self._ensure_worker()
            self._cv.notify_all()
        return True

    def wait_idle(self, timeout=2.0):
        deadline = time.monotonic() + float(timeout)
        with self._cv:
            while self._pending_snapshot is not None or self._inflight:
                rem = deadline - time.monotonic()
                if rem <= 0:
                    return False
                self._cv.wait(timeout=min(0.1, rem))
        return True

    def close(self, timeout=2.0):
        with self._cv:
            self._closed = True
            self._pending_snapshot = None
            self._cv.notify_all()
        if self._worker and self._worker.is_alive():
            self._worker.join(timeout=timeout)


class NotificationManager:
    """Deduplicating, retry-capable, dual-lane bounded-async staff notification coordinator (v13).

    - Deduplicates by `(encounter_id, notification_type)` once server acceptance is confirmed,
      preserving dedup across both RAM eviction and process restarts within `retention_days` (default 7d).
    - Records `delivered_at` strictly AFTER server acceptance returns, tagged with `boot_session_id`
      so monotonic timestamps from a prior process are NEVER reused for a 60s timer after restart.
    - Uses TWO dedicated bounded lanes with INDEPENDENT capacities (`max_priority_queue`, `max_normal_queue`)
      and a SEPARATE `_spool_lock` so disk I/O / compaction NEVER blocks `Runtime.tick()` or fall alerts.
    - NEVER evicts an unsent notification from RAM before durable fsync disk persistence succeeds.
    """

    def __init__(self, notifier=None, *, clock=time.monotonic, wall_clock=time.time,
                 retry_interval_s=5.0, max_retries=5, max_queue=16,
                 max_priority_queue=None, max_normal_queue=None,
                 max_history=200, max_accepted_keys=500, max_states=500, max_pending=256,
                 max_pending_emergency=None,
                 retention_days=7, compact_every=16,
                 spool_dir=None, min_free_bytes=100 * 1024 * 1024, log=None):
        self.notifier = notifier if notifier is not None else HttpStaffNotifier(None)
        self.clock = clock
        self.wall_clock = wall_clock
        self.retry_interval_s = float(retry_interval_s)
        self.max_retries = int(max_retries)
        self.max_queue = int(max_queue)
        self.max_normal_queue = max(1, int(max_queue if max_normal_queue is None else max_normal_queue))
        self.max_priority_queue = max(1, int(max(4, max_queue) if max_priority_queue is None else max_priority_queue))
        self.max_history = max(1, int(max_history))
        self.max_accepted_keys = max(1, int(max_accepted_keys))
        self.max_states = max(1, int(max_states))
        self.max_pending = max(1, int(max_pending))
        self.max_pending_emergency = max(
            self.max_pending,
            int(max(self.max_pending * 4, 512) if max_pending_emergency is None else max_pending_emergency),
        )
        self.retention_days = max(1, int(retention_days))
        self.compact_every = max(1, int(compact_every))
        self.spool_dir = Path(spool_dir) if spool_dir else None
        self.min_free_bytes = int(min_free_bytes)
        self.log = log or (lambda *a, **kw: None)
        self.boot_session_id = uuid.uuid4().hex
        self._lock = threading.Lock()
        self._spool_lock = threading.Lock()
        self.accepted_keys = OrderedDict()
        self.pending = OrderedDict()
        self.states = OrderedDict()
        self.history = deque(maxlen=self.max_history)
        self._priority_q = []
        self._normal_q = []
        self._queued_keys = set()
        self._has_disk_backlog = False
        self._disk_backlog_reload_requested = False
        self._accepted_evicted_any = False
        self._accepts_since_compact = 0
        self._cv = threading.Condition(self._lock)
        self._inflight_priority = 0
        self._inflight_normal = 0
        self._closed = False
        self._priority_worker = None
        self._normal_worker = None
        self.disk_low = False
        self.queue_full_events = 0
        self.spooled_evicted_count = 0
        self.spool_write_failures = 0
        self.last_spool_error = None
        self.spool_degraded = False
        self.memory_emergency_evictions = 0
        if self.spool_dir is not None:
            self.load_spool()

    def _unsent_spool_path(self):
        return (self.spool_dir / 'unsent_notifications.jsonl') if self.spool_dir else None

    def _accepted_spool_path(self):
        return (self.spool_dir / 'accepted_notifications.jsonl') if self.spool_dir else None

    def _retention_cutoff_epoch(self):
        return float(self.wall_clock()) - self.retention_days * 86400.0

    def _set_state_locked(self, dedup_key, state):
        if dedup_key in self.states:
            self.states.move_to_end(dedup_key)
        self.states[dedup_key] = state
        while len(self.states) > self.max_states:
            evict_key = None
            for k in self.states:
                if k not in self.pending and k not in self._queued_keys:
                    evict_key = k
                    break
            if evict_key is None:
                evict_key = next(iter(self.states))
            if evict_key == dedup_key and len(self.states) == 1:
                break
            self.states.pop(evict_key, None)

    def _record_accepted_locked(self, dedup_key, record):
        if dedup_key in self.accepted_keys:
            self.accepted_keys.move_to_end(dedup_key)
        self.accepted_keys[dedup_key] = record
        while len(self.accepted_keys) > self.max_accepted_keys:
            self.accepted_keys.popitem(last=False)
            self._accepted_evicted_any = True

    def _lookup_accepted_disk_spool(self, dedup_key):
        """Check accepted_notifications.jsonl within retention_days when RAM cache has evicted older keys."""
        acc_file = self._accepted_spool_path()
        if not acc_file or not acc_file.is_file():
            return None
        cutoff = self._retention_cutoff_epoch()
        found = None
        with self._spool_lock:
            try:
                with acc_file.open('r', encoding='utf-8') as f:
                    for line in f:
                        line = line.strip()
                        if not line:
                            continue
                        try:
                            row = json.loads(line)
                        except Exception:
                            continue
                        dk = tuple(row.get('dedup_key') or ())
                        if dk != dedup_key:
                            continue
                        ep = row.get('delivered_at_epoch_s')
                        if ep is not None and float(ep) < cutoff:
                            continue
                        found = dict(
                            encounter_id=dk[0],
                            notification_type=dk[1],
                            accepted=True,
                            delivered_at=(row.get('delivered_at')
                                          if row.get('boot_session_id') == self.boot_session_id else None),
                            delivered_at_epoch_s=ep,
                            receipt_id=row.get('receipt_id'),
                            transport=row.get('transport') or 'spool_verified',
                            deduplicated=True,
                            from_prior_process=(row.get('boot_session_id') != self.boot_session_id),
                        )
            except OSError:
                return None
        return found

    def _lookup_accepted(self, dedup_key):
        with self._lock:
            prev = self.accepted_keys.get(dedup_key)
            if prev is not None:
                return prev
            check_disk = self._accepted_evicted_any and self.spool_dir is not None
        if check_disk:
            found = self._lookup_accepted_disk_spool(dedup_key)
            if found is not None:
                with self._lock:
                    self._record_accepted_locked(dedup_key, found)
                return found
        return None

    def check_disk_space(self):
        target = self.spool_dir if (self.spool_dir and self.spool_dir.exists()) else Path('/tmp')
        try:
            usage = shutil.disk_usage(target)
            low = usage.free < self.min_free_bytes
            if low and not self.disk_low:
                self.log('ディスク残量低下警告', free_bytes=usage.free, min_free_bytes=self.min_free_bytes)
            self.disk_low = low
            return dict(free_bytes=usage.free, disk_low=low)
        except OSError:
            return dict(free_bytes=None, disk_low=False)

    def _persist_unsent_spool(self, dedup_key, payload, internal_audit, state, *, attempts=0, priority=False):
        """Durably append one unsent record under _spool_lock (never holds _lock)."""
        spool_file = self._unsent_spool_path()
        if not spool_file:
            return False
        with self._spool_lock:
            try:
                self.check_disk_space()
                self.spool_dir.mkdir(parents=True, exist_ok=True)
                row = dict(
                    saved_at_ns=time.time_ns(),
                    saved_at_epoch_s=float(self.wall_clock()),
                    state=state,
                    dedup_key=list(dedup_key),
                    attempts=int(attempts),
                    priority=bool(priority),
                    payload=payload,
                    internal_audit=internal_audit,
                )
                with spool_file.open('a', encoding='utf-8') as f:
                    f.write(json.dumps(row, ensure_ascii=False) + '\n')
                    _fsync_file(f)
                self.spool_degraded = False
                return True
            except OSError as exc:
                self.spool_degraded = True
                self.spool_write_failures += 1
                self.last_spool_error = type(exc).__name__
                self.log('未送信スプール保存失敗', error=repr(exc), failures=self.spool_write_failures)
                return False

    def _persist_accepted_spool(self, dedup_key, record):
        """Durably append one accepted record under _spool_lock (never holds _lock)."""
        acc_file = self._accepted_spool_path()
        if not acc_file:
            return False
        with self._spool_lock:
            try:
                self.spool_dir.mkdir(parents=True, exist_ok=True)
                row = dict(
                    saved_at_ns=time.time_ns(),
                    delivered_at_epoch_s=record.get('delivered_at_epoch_s', float(self.wall_clock())),
                    boot_session_id=self.boot_session_id,
                    dedup_key=list(dedup_key),
                    delivered_at=record.get('delivered_at'),
                    receipt_id=record.get('receipt_id'),
                    transport=record.get('transport'),
                )
                with acc_file.open('a', encoding='utf-8') as f:
                    f.write(json.dumps(row, ensure_ascii=False) + '\n')
                    _fsync_file(f)
                return True
            except OSError as exc:
                self.spool_write_failures += 1
                self.last_spool_error = type(exc).__name__
                self.log('受理済みスプール保存失敗', error=repr(exc))
                return False

    def _compact_spools(self, *, remove_unsent_keys=None):
        """Compact unsent and accepted spools safely under _spool_lock (NEVER holds _lock).

        Because all spool appends also acquire `_spool_lock`, concurrent appends cannot race or be lost.
        """
        if not self.spool_dir:
            return
        remove_set = set(remove_unsent_keys or ())
        with self._lock:
            ram_accepted = set(self.accepted_keys.keys())
        cutoff = self._retention_cutoff_epoch()

        with self._spool_lock:
            # 1. Compact accepted_notifications.jsonl by retention_days
            acc_file = self._accepted_spool_path()
            all_accepted = set(ram_accepted)
            if acc_file and acc_file.is_file():
                try:
                    latest_acc = OrderedDict()
                    with acc_file.open('r', encoding='utf-8') as f:
                        for line in f:
                            line = line.strip()
                            if not line:
                                continue
                            try:
                                row = json.loads(line)
                            except Exception:
                                continue
                            dk = tuple(row.get('dedup_key') or ())
                            if len(dk) != 2:
                                continue
                            ep = row.get('delivered_at_epoch_s')
                            if ep is not None and float(ep) < cutoff:
                                continue
                            latest_acc[dk] = row
                            all_accepted.add(dk)
                    tmp_acc = acc_file.with_name(f'.{acc_file.name}.{uuid.uuid4().hex[:8]}.tmp')
                    with tmp_acc.open('w', encoding='utf-8') as f:
                        for row in latest_acc.values():
                            f.write(json.dumps(row, ensure_ascii=False) + '\n')
                        _fsync_file(f)
                    os.replace(tmp_acc, acc_file)
                    _fsync_dir(self.spool_dir)
                except OSError as exc:
                    self.log('受理済みスプール整理失敗', error=repr(exc))

            # 2. Compact unsent_notifications.jsonl removing accepted keys
            spool_file = self._unsent_spool_path()
            if spool_file and spool_file.is_file():
                try:
                    latest = OrderedDict()
                    with spool_file.open('r', encoding='utf-8') as f:
                        for line in f:
                            line = line.strip()
                            if not line:
                                continue
                            try:
                                row = json.loads(line)
                            except Exception:
                                continue
                            dk = tuple(row.get('dedup_key') or ())
                            if len(dk) != 2:
                                continue
                            if dk in remove_set or dk in all_accepted:
                                latest.pop(dk, None)
                            else:
                                latest[dk] = row
                    tmp = spool_file.with_name(f'.{spool_file.name}.{uuid.uuid4().hex[:8]}.tmp')
                    with tmp.open('w', encoding='utf-8') as f:
                        for row in latest.values():
                            f.write(json.dumps(row, ensure_ascii=False) + '\n')
                        _fsync_file(f)
                    os.replace(tmp, spool_file)
                    _fsync_dir(self.spool_dir)
                except OSError as exc:
                    self.log('未送信スプール整理失敗', error=repr(exc))

    def _put_pending_and_spill(self, dedup_key, entry):
        """Insert into self.pending and spill excess entries to disk ONLY after durable write succeeds."""
        while True:
            evict_candidate = None
            with self._lock:
                if dedup_key in self.pending:
                    self.pending.move_to_end(dedup_key)
                self.pending[dedup_key] = entry
                if len(self.pending) <= self.max_pending or not self.spool_dir:
                    return
                for k, item in self.pending.items():
                    if k != dedup_key and item.get('state') == 'failed_max_retries':
                        evict_candidate = (k, dict(item))
                        break
                if evict_candidate is None:
                    for k, item in self.pending.items():
                        if k != dedup_key:
                            evict_candidate = (k, dict(item))
                            break
                if evict_candidate is None:
                    return

            # Perform durable disk write OUTSIDE self._lock BEFORE removing from self.pending!
            evict_key, evicted = evict_candidate
            persisted = self._persist_unsent_spool(
                evict_key, evicted['payload'], evicted['internal_audit'], evicted['state'],
                attempts=evicted.get('attempts', 0), priority=evicted.get('priority', False),
            )
            if not persisted:
                self.log('未送信通知メモリ退避中止（ディスク保存失敗・安全側保持）',
                         encounter_id=evict_key[0], notification_type=evict_key[1])
                # Under prolonged disk failure, cap RAM at max_pending_emergency (preserving priority alerts first)
                with self._lock:
                    while len(self.pending) > self.max_pending_emergency:
                        drop_k = next(
                            (k for k, v in self.pending.items()
                             if k != dedup_key and v.get('state') == 'failed_max_retries' and not v.get('priority')),
                            None,
                        )
                        if drop_k is None:
                            drop_k = next(
                                (k for k, v in self.pending.items() if k != dedup_key and not v.get('priority')),
                                None,
                            )
                        if drop_k is None:
                            drop_k = next((k for k in self.pending if k != dedup_key), None)
                        if drop_k is None:
                            break
                        self.pending.pop(drop_k, None)
                        self.memory_emergency_evictions += 1
                        self.log('ディスク長期障害・緊急メモリ上限超過退避',
                                 encounter_id=drop_k[0], notification_type=drop_k[1],
                                 memory_emergency_evictions=self.memory_emergency_evictions)
                return

            with self._lock:
                # Only pop if still present and unchanged; mark disk backlog flag
                cur = self.pending.get(evict_key)
                if cur is not None and cur.get('attempts') == evicted.get('attempts'):
                    self.pending.pop(evict_key, None)
                    if evicted.get('state') != 'failed_max_retries':
                        self._has_disk_backlog = True
                    self.spooled_evicted_count += 1
                else:
                    return

    def load_spool(self, now=None):
        """Restore accepted dedup keys (within retention_days) and unsent notifications from spool_dir."""
        if not self.spool_dir:
            return dict(restored_unsent=0, restored_accepted=0)
        t = float(self.clock() if now is None else now)
        cutoff = self._retention_cutoff_epoch()
        restored_accepted = 0
        restored_unsent = 0
        acc_rows = OrderedDict()
        unsent_rows = OrderedDict()

        with self._spool_lock:
            acc_file = self._accepted_spool_path()
            if acc_file and acc_file.is_file():
                try:
                    with acc_file.open('r', encoding='utf-8') as f:
                        for line in f:
                            line = line.strip()
                            if not line:
                                continue
                            try:
                                row = json.loads(line)
                            except Exception:
                                continue
                            dk = tuple(row.get('dedup_key') or ())
                            if len(dk) != 2:
                                continue
                            ep = row.get('delivered_at_epoch_s')
                            if ep is not None and float(ep) < cutoff:
                                continue
                            acc_rows[dk] = row
                except OSError as exc:
                    self.log('受理済みスプール読込失敗', error=repr(exc))

            spool_file = self._unsent_spool_path()
            if spool_file and spool_file.is_file():
                try:
                    with spool_file.open('r', encoding='utf-8') as f:
                        for line in f:
                            line = line.strip()
                            if not line:
                                continue
                            try:
                                row = json.loads(line)
                            except Exception:
                                continue
                            dk = tuple(row.get('dedup_key') or ())
                            if len(dk) != 2 or dk in acc_rows:
                                continue
                            unsent_rows[dk] = row
                except OSError as exc:
                    self.log('未送信スプール読込失敗', error=repr(exc))

        with self._lock:
            for dk, row in acc_rows.items():
                same_boot = (row.get('boot_session_id') == self.boot_session_id)
                rec = dict(
                    encounter_id=dk[0],
                    notification_type=dk[1],
                    accepted=True,
                    # NEVER reuse a monotonic timestamp from a different process/boot session!
                    delivered_at=(row.get('delivered_at') if same_boot else None),
                    delivered_at_epoch_s=row.get('delivered_at_epoch_s'),
                    receipt_id=row.get('receipt_id'),
                    transport=row.get('transport') or 'spool_restored',
                    deduplicated=False,
                    from_prior_process=(not same_boot),
                )
                self._record_accepted_locked(dk, rec)
                self._set_state_locked(dk, 'accepted')
                restored_accepted += 1

            remaining_on_disk = False
            for dk, row in unsent_rows.items():
                if dk in self.pending or dk in self._queued_keys or dk in self.accepted_keys:
                    continue
                payload = dict(row.get('payload') or {})
                if not payload.get('encounter_id') or not payload.get('notification_type'):
                    continue
                if len(self.pending) >= self.max_pending:
                    remaining_on_disk = True
                    continue
                audit = dict(row.get('internal_audit') or {})
                state = str(row.get('state') or 'retrying')
                attempts = int(row.get('attempts', 0))
                is_prio = bool(row.get('priority') or payload.get('notification_type') == 'fall_suspect')
                entry = dict(
                    payload=payload,
                    internal_audit=audit,
                    attempts=attempts,
                    next_retry_at=t,
                    last_error='restored_from_spool',
                    state=state,
                    priority=is_prio,
                    on_accepted=None,
                )
                self.pending[dk] = entry
                self._set_state_locked(dk, state)
                restored_unsent += 1
            if remaining_on_disk:
                self._has_disk_backlog = True

        self._compact_spools()
        if restored_unsent or restored_accepted:
            self.log('スプール復元完了', restored_unsent=restored_unsent, restored_accepted=restored_accepted)
        return dict(restored_unsent=restored_unsent, restored_accepted=restored_accepted)

    def _reload_disk_backlog(self, now):
        """Reload spilled unsent items from disk into self.pending up to max_pending (runs outside _lock)."""
        spool_file = self._unsent_spool_path()
        if not spool_file or not spool_file.is_file():
            with self._lock:
                self._has_disk_backlog = False
            return 0
        with self._lock:
            capacity = self.max_pending - len(self.pending)
            if capacity <= 0:
                return 0
            skip_keys = set(self.pending.keys()) | set(self._queued_keys) | set(self.accepted_keys.keys())

        latest = OrderedDict()
        disk_accepted = set()
        acc_file = self._accepted_spool_path()
        cutoff = self._retention_cutoff_epoch()
        with self._spool_lock:
            if acc_file and acc_file.is_file():
                try:
                    with acc_file.open('r', encoding='utf-8') as f:
                        for line in f:
                            line = line.strip()
                            if not line:
                                continue
                            try:
                                row = json.loads(line)
                            except Exception:
                                continue
                            dk = tuple(row.get('dedup_key') or ())
                            ep = row.get('delivered_at_epoch_s')
                            if len(dk) == 2 and (ep is None or float(ep) >= cutoff):
                                disk_accepted.add(dk)
                except OSError:
                    pass
            try:
                with spool_file.open('r', encoding='utf-8') as f:
                    for line in f:
                        line = line.strip()
                        if not line:
                            continue
                        try:
                            row = json.loads(line)
                        except Exception:
                            continue
                        dk = tuple(row.get('dedup_key') or ())
                        if len(dk) == 2:
                            latest[dk] = row
            except OSError:
                return 0

        loaded = 0
        still_remaining = False
        with self._lock:
            for dk, row in latest.items():
                if dk in skip_keys or dk in disk_accepted or dk in self.pending or dk in self._queued_keys or dk in self.accepted_keys:
                    continue
                state = str(row.get('state') or 'unsent_overflow')
                if state == 'failed_max_retries' or int(row.get('attempts', 0)) >= self.max_retries:
                    continue
                if len(self.pending) >= self.max_pending:
                    still_remaining = True
                    continue
                payload = dict(row.get('payload') or {})
                if not payload.get('encounter_id') or not payload.get('notification_type'):
                    continue
                entry = dict(
                    payload=payload,
                    internal_audit=dict(row.get('internal_audit') or {}),
                    attempts=int(row.get('attempts', 0)),
                    next_retry_at=float(now),
                    last_error='reloaded_from_spool',
                    state=state,
                    priority=bool(row.get('priority') or payload.get('notification_type') == 'fall_suspect'),
                    on_accepted=None,
                )
                self.pending[dk] = entry
                self._set_state_locked(dk, state)
                loaded += 1
            self._has_disk_backlog = still_remaining
        return loaded

    def _ensure_workers(self, is_priority):
        if is_priority:
            if self._priority_worker is None or not self._priority_worker.is_alive():
                self._priority_worker = threading.Thread(
                    target=self._run_lane, args=(True,), daemon=True, name='care-notify-priority',
                )
                self._priority_worker.start()
        else:
            if self._normal_worker is None or not self._normal_worker.is_alive():
                self._normal_worker = threading.Thread(
                    target=self._run_lane, args=(False,), daemon=True, name='care-notify-normal',
                )
                self._normal_worker.start()

    def _run_lane(self, is_priority):
        q = self._priority_q if is_priority else self._normal_q
        while True:
            do_reload = False
            item = None
            with self._cv:
                while not q and not self._closed and (is_priority or not self._disk_backlog_reload_requested):
                    self._cv.wait(timeout=0.5)
                if self._closed and not q:
                    return
                if not is_priority and self._disk_backlog_reload_requested and not q:
                    self._disk_backlog_reload_requested = False
                    do_reload = True
                elif q:
                    item = q.pop(0)
                    payload, internal_audit, on_accepted = item
                    dedup_key = (payload['encounter_id'], payload['notification_type'])
                    self._queued_keys.discard(dedup_key)
                    self._set_state_locked(dedup_key, 'sending')
                    if is_priority:
                        self._inflight_priority += 1
                    else:
                        self._inflight_normal += 1

            if do_reload:
                self._reload_disk_backlog(float(self.clock()))
                continue

            if item is not None:
                payload, internal_audit, on_accepted = item
                try:
                    res = self.send(payload, internal_audit=internal_audit)
                    if res.get('accepted') and on_accepted is not None:
                        try:
                            on_accepted(res)
                        except Exception as exc:
                            self.log('通知受理コールバックエラー', error=repr(exc))
                finally:
                    with self._cv:
                        if is_priority:
                            self._inflight_priority -= 1
                        else:
                            self._inflight_normal -= 1
                        self._cv.notify_all()

    def enqueue(self, payload, *, internal_audit=None, priority=False, on_accepted=None):
        """Non-blocking dual-lane bounded enqueue with independent priority/normal capacities."""
        for k in FORBIDDEN_EXTERNAL_KEYS:
            if k in payload:
                raise ValueError(f'forbidden key in staff notification payload: {k}')
        dedup_key = (payload['encounter_id'], payload['notification_type'])
        is_prio = bool(priority or payload.get('notification_type') == 'fall_suspect')
        now = float(self.clock())

        prev = self._lookup_accepted(dedup_key)
        if prev is not None:
            res = dict(queued=False, accepted=True, deduplicated=True,
                       delivered_at=prev.get('delivered_at'),
                       delivered_at_epoch_s=prev.get('delivered_at_epoch_s'),
                       from_prior_process=bool(prev.get('from_prior_process', False)),
                       receipt_id=prev.get('receipt_id'))
            if on_accepted is not None:
                try:
                    on_accepted(res)
                except Exception as exc:
                    self.log('重複受理コールバックエラー', error=repr(exc))
            return res

        overflow_entry = None
        with self._cv:
            if dedup_key in self._queued_keys:
                return dict(queued=False, deduplicated=True)
            target_q = self._priority_q if is_prio else self._normal_q
            lane_cap = self.max_priority_queue if is_prio else self.max_normal_queue
            if len(target_q) >= lane_cap:
                self.queue_full_events += 1
                self._set_state_locked(dedup_key, 'unsent_overflow')
                overflow_entry = dict(
                    payload=dict(payload),
                    internal_audit=dict(internal_audit or {}),
                    attempts=0,
                    next_retry_at=now + self.retry_interval_s,
                    last_error='queue_full_retained',
                    state='unsent_overflow',
                    priority=is_prio,
                    on_accepted=on_accepted,
                )
            else:
                target_q.append((dict(payload), dict(internal_audit or {}), on_accepted))
                self._queued_keys.add(dedup_key)
                self._set_state_locked(dedup_key, 'queued')
                self._ensure_workers(is_prio)
                self._cv.notify_all()
                return dict(queued=True, priority=is_prio)

        # Overflow handling: durable spool write OUTSIDE self._lock so tick/priority never stall.
        self._persist_unsent_spool(
            dedup_key, payload, internal_audit or {}, 'unsent_overflow',
            attempts=0, priority=is_prio,
        )
        self._put_pending_and_spill(dedup_key, overflow_entry)
        self.log('通知キュー満杯・未送信保持', encounter_id=payload['encounter_id'],
                 notification_type=payload['notification_type'],
                 lane=('priority' if is_prio else 'normal'))
        return dict(queued=False, retained_unsent=True, state='unsent_overflow')

    def status_summary(self):
        with self._lock:
            return dict(
                queued_priority=len(self._priority_q),
                queued_normal=len(self._normal_q),
                max_priority_queue=self.max_priority_queue,
                max_normal_queue=self.max_normal_queue,
                inflight_priority=self._inflight_priority,
                inflight_normal=self._inflight_normal,
                pending_count=len(self.pending),
                has_disk_backlog=self._has_disk_backlog,
                accepted_count=len(self.accepted_keys),
                history_count=len(self.history),
                states_count=len(self.states),
                disk_low=self.disk_low,
                queue_full_events=self.queue_full_events,
                spooled_evicted_count=self.spooled_evicted_count,
                spool_write_failures=self.spool_write_failures,
                spool_degraded=self.spool_degraded,
                memory_emergency_evictions=self.memory_emergency_evictions,
                states={f'{k[0]}:{k[1]}': v for k, v in self.states.items()},
            )

    def wait_idle(self, timeout=2.0):
        deadline = time.monotonic() + float(timeout)
        with self._cv:
            while (self._priority_q or self._normal_q
                   or self._inflight_priority > 0 or self._inflight_normal > 0
                   or self._disk_backlog_reload_requested):
                rem = deadline - time.monotonic()
                if rem <= 0:
                    return False
                self._cv.wait(timeout=min(0.1, rem))
        return True

    def close(self, timeout=2.0):
        with self._cv:
            self._closed = True
            self._cv.notify_all()
        for w in (self._priority_worker, self._normal_worker):
            if w and w.is_alive():
                w.join(timeout=timeout)

    def _call_transport(self, payload, attachments):
        if hasattr(self.notifier, 'send'):
            return self.notifier.send(payload, attachments=attachments)
        return self.notifier(payload, attachments=attachments)

    def send(self, payload, *, internal_audit=None, now=None):
        """Send a notification once per (encounter_id, notification_type).

        `delivered_at` is captured strictly AFTER transport returns `accepted=True`.
        """
        for k in FORBIDDEN_EXTERNAL_KEYS:
            if k in payload:
                raise ValueError(f'forbidden key in staff notification payload: {k}')
        dedup_key = (payload['encounter_id'], payload['notification_type'])
        attachments = dict(internal_audit or {})

        prev = self._lookup_accepted(dedup_key)
        if prev is not None:
            return dict(
                accepted=True,
                deduplicated=True,
                delivered_at=prev.get('delivered_at'),
                delivered_at_epoch_s=prev.get('delivered_at_epoch_s'),
                from_prior_process=bool(prev.get('from_prior_process', False)),
                receipt_id=prev.get('receipt_id'),
            )

        try:
            raw_res = self._call_transport(payload, attachments)
        except Exception as exc:
            raw_res = dict(accepted=False, error=repr(exc))

        # Capture monotonic and wall-clock timestamps strictly AFTER server response / acceptance.
        t_after = float(self.clock() if now is None else now)
        epoch_after = float(self.wall_clock())

        accepted = bool(isinstance(raw_res, dict) and raw_res.get('accepted') is True)
        if accepted:
            record = dict(
                encounter_id=payload['encounter_id'],
                notification_type=payload['notification_type'],
                accepted=True,
                delivered_at=t_after,
                delivered_at_epoch_s=epoch_after,
                boot_session_id=self.boot_session_id,
                from_prior_process=False,
                receipt_id=raw_res.get('receipt_id'),
                transport=raw_res.get('transport'),
                deduplicated=bool(raw_res.get('deduplicated', False)),
                files_sent=raw_res.get('files_sent'),
                missing_attachments=raw_res.get('missing_attachments'),
                audio_status=raw_res.get('effective_audio_status') or payload.get('audio_status'),
                image_status=raw_res.get('effective_image_status') or payload.get('image_status'),
            )
            should_compact = False
            should_reload = False
            with self._lock:
                self._record_accepted_locked(dedup_key, record)
                self.pending.pop(dedup_key, None)
                self._set_state_locked(dedup_key, 'accepted')
                self.history.append(dict(record, payload=dict(payload), internal_audit=attachments))
                self._accepts_since_compact += 1
                if self._accepts_since_compact >= self.compact_every:
                    self._accepts_since_compact = 0
                    should_compact = True
                should_reload = self._has_disk_backlog and len(self.pending) < self.max_pending

            # All disk I/O strictly OUTSIDE self._lock (under _spool_lock only).
            self._persist_accepted_spool(dedup_key, record)
            if should_compact:
                self._compact_spools(remove_unsent_keys=(dedup_key,))
            if should_reload:
                self._reload_disk_backlog(t_after)

            self.log(
                '職員通知受理',
                encounter_id=payload['encounter_id'],
                notification_type=payload['notification_type'],
                receipt_id=record['receipt_id'],
                delivered_at=t_after,
                deduplicated=record['deduplicated'],
                files_sent=record['files_sent'],
                missing_attachments=record['missing_attachments'],
                audio_status=record['audio_status'],
                image_status=record['image_status'],
            )
            return record

        err = raw_res.get('error') if isinstance(raw_res, dict) else 'invalid notifier response'
        with self._lock:
            prev_pending = self.pending.get(dedup_key, {})
            attempts = int(prev_pending.get('attempts', 0)) + 1
            state = 'failed_max_retries' if attempts >= self.max_retries else 'retrying'
            is_prio = bool(prev_pending.get('priority') or payload.get('notification_type') == 'fall_suspect')
            self._set_state_locked(dedup_key, state)
            entry = dict(
                payload=dict(payload),
                internal_audit=attachments,
                attempts=attempts,
                next_retry_at=t_after + self.retry_interval_s,
                last_error=err,
                state=state,
                priority=is_prio,
                on_accepted=prev_pending.get('on_accepted'),
            )
        self._persist_unsent_spool(
            dedup_key, payload, attachments, state, attempts=attempts, priority=is_prio,
        )
        self._put_pending_and_spill(dedup_key, entry)
        self.log(
            '職員通知失敗',
            encounter_id=payload['encounter_id'],
            notification_type=payload['notification_type'],
            attempts=attempts,
            state=state,
            error=err,
            retry_at=t_after + self.retry_interval_s,
        )
        return dict(
            accepted=False,
            deduplicated=False,
            delivered_at=None,
            attempts=attempts,
            state=state,
            error=err,
        )

    def retry_due(self, now=None, *, async_dispatch=False, on_accepted=None):
        """Retry failed or overflow-retained notifications whose retry interval has elapsed.

        When `async_dispatch=True` (e.g. from `Runtime.tick()`), performs ZERO synchronous disk I/O.
        """
        t = float(self.clock() if now is None else now)
        if not async_dispatch:
            with self._lock:
                need_reload = self._has_disk_backlog and len(self.pending) < self.max_pending
            if need_reload:
                self._reload_disk_backlog(t)

        due = []
        with self._cv:
            if async_dispatch and self._has_disk_backlog and len(self.pending) < self.max_pending:
                self._disk_backlog_reload_requested = True
                self._ensure_workers(False)
                self._cv.notify_all()
            for key, item in list(self.pending.items()):
                if key in self.accepted_keys or key in self._queued_keys:
                    continue
                if item['state'] == 'failed_max_retries' or item['attempts'] >= self.max_retries:
                    continue
                if t >= item['next_retry_at']:
                    due.append((key, item['payload'], item['internal_audit'], item.get('priority', False), item.get('on_accepted')))
        results = []
        for key, payload, audit, is_prio, item_cb in due:
            if async_dispatch:
                cb = None
                if on_accepted is not None or item_cb is not None:
                    def _cb(res, _k=key, _icb=item_cb):
                        if _icb is not None:
                            _icb(res)
                        if on_accepted is not None:
                            on_accepted(_k, res)
                    cb = _cb
                results.append((key, self.enqueue(payload, internal_audit=audit, priority=is_prio, on_accepted=cb)))
            else:
                res = self.send(payload, internal_audit=audit, now=t)
                if res.get('accepted'):
                    if item_cb is not None:
                        item_cb(res)
                    if on_accepted is not None:
                        on_accepted(key, res)
                results.append((key, res))
        return results
