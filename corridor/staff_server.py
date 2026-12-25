"""Flask + SQLite + HTML/CSS/JS staff notification web server for ココ介護.

- Receives multipart/form-data (`metadata` JSON + `staff_image` + `audio`) from robot.
- Enforces server-side idempotency via SQLite UNIQUE(encounter_id, notification_type).
- Saves validated image/WAV files with opaque server filenames (no NUC local path exposure,
  no path traversal, no ASR transcript storage/exposure).
- Serves a mobile-browser smartphone UI with JS polling (foreground browser; closed-screen
  background push requires HTTPS + Web Push/PWA in a later phase).
- Converts ROS map coordinates (origin/resolution/yaw) to image pixels; displays
  "位置取得不能" whenever position is unavailable (never plots a fabricated location).
- Authentication token is read from `auth_token` argument or `CARE_NOTIFY_TOKEN` env var
  (never hardcoded in source).
"""
import argparse
import base64
from datetime import datetime, timezone
from email.parser import BytesParser
from email.policy import default as email_policy
import hashlib
import hmac
import json
import math
import os
from pathlib import Path
import re
import signal
from socketserver import ThreadingMixIn
import sqlite3
import struct
import sys
import threading
import time
import uuid
import zlib
from urllib.parse import urlparse
from wsgiref.simple_server import WSGIRequestHandler, WSGIServer

import cv2
import yaml

from .notify import (
    ALLOWED_AUDIO_STATUS,
    ALLOWED_IMAGE_STATUS,
    ALLOWED_TYPES,
    FORBIDDEN_EXTERNAL_KEYS,
    IMAGE_ERROR_CATALOG,
)

SAFE_MEDIA_RE = re.compile(r'^[a-f0-9]{32}\.(jpg|jpeg|png|wav)$')
_LOCAL_PATH_RE = re.compile(r"((?:/[A-Za-z0-9._-]+){2,}|[A-Za-z]:\\[^\s\"']+)")


_TOKEN_QUERY_RE = re.compile(r'([?&]token=)[^&\s]+', re.IGNORECASE)


def _sanitize_error(exc_or_msg):
    """Strip any local filesystem paths or auth tokens from HTTP error messages."""
    text = str(exc_or_msg or 'request_error')
    cleaned = _LOCAL_PATH_RE.sub('[redacted_path]', text)
    cleaned = _TOKEN_QUERY_RE.sub(r'\1[redacted]', cleaned)
    return cleaned[:200]
ALLOWED_IMAGE_EXTS = frozenset({'.jpg', '.jpeg', '.png'})
MAX_IMAGE_BYTES = 10 * 1024 * 1024
MAX_AUDIO_BYTES = 20 * 1024 * 1024
SESSION_COOKIE_NAME = 'care_staff_session'
DEFAULT_SESSION_TTL_S = 7 * 24 * 3600
MIN_EXTERNAL_TOKEN_LEN = 32


def load_ros_map(map_yaml_path):
    """Load ROS map_server YAML metadata and resolve image dimensions."""
    if not map_yaml_path:
        return None
    yp = Path(map_yaml_path).resolve(strict=True)
    meta = yaml.safe_load(yp.read_text(encoding='utf-8'))
    if not isinstance(meta, dict) or not isinstance(meta.get('image'), str):
        raise ValueError('Invalid ROS map YAML')
    img_path = (yp.parent / meta['image']).resolve(strict=True)
    img = cv2.imread(str(img_path), cv2.IMREAD_UNCHANGED)
    if img is None:
        raise ValueError(f'Failed to read ROS map image: {img_path}')
    h, w = int(img.shape[0]), int(img.shape[1])
    origin = meta.get('origin')
    res = float(meta.get('resolution', 0.0))
    if not (isinstance(origin, list) and len(origin) == 3 and math.isfinite(res) and res > 0):
        raise ValueError('Invalid ROS map origin/resolution')
    return dict(
        image_path=str(img_path),
        width=w,
        height=h,
        resolution=res,
        origin=[float(origin[0]), float(origin[1]), float(origin[2])],
    )


def ros_map_to_pixel(map_meta, position):
    """Convert ROS map (x, y) meters to top-left image pixel (px, py), or None if unavailable."""
    if not map_meta or not isinstance(position, dict):
        return None
    x = position.get('x')
    y = position.get('y')
    if type(x) not in (int, float) or type(y) not in (int, float):
        return None
    if not (math.isfinite(x) and math.isfinite(y)):
        return None
    ox, oy, oyaw = map_meta['origin']
    res = float(map_meta['resolution'])
    dx, dy = float(x) - ox, float(y) - oy
    c, s = math.cos(-oyaw), math.sin(-oyaw)
    mx = c * dx - s * dy
    my = s * dx + c * dy
    px = mx / res
    py = (map_meta['height'] - 1) - (my / res)
    in_bounds = (0.0 <= px < map_meta['width']) and (0.0 <= py < map_meta['height'])
    return dict(px=round(px, 2), py=round(py, 2), in_bounds=in_bounds)


class StaffNotificationStore:
    """SQLite + local media directory storage with transactional file/DB integrity."""

    def __init__(self, db_path, media_dir, *, auth_token=None, robot_auth_token=None,
                 external_mode=False, session_ttl_s=DEFAULT_SESSION_TTL_S,
                 min_token_len=MIN_EXTERNAL_TOKEN_LEN,
                 map_yaml=None, retention_days=7, status_stale_s=30.0):
        self.external_mode = bool(external_mode)
        self.session_ttl_s = max(60, int(session_ttl_s))
        self.min_token_len = max(1, int(min_token_len))
        raw_staff = (auth_token if auth_token is not None else os.environ.get('CARE_NOTIFY_TOKEN', ''))
        raw_staff = str(raw_staff or '').strip()
        if robot_auth_token is not None:
            raw_robot = str(robot_auth_token or '').strip()
        else:
            raw_robot = os.environ.get('CARE_ROBOT_TOKEN', '').strip()
        if self.external_mode:
            if not raw_staff or len(raw_staff) < self.min_token_len:
                raise ValueError(
                    f'external_mode requires CARE_NOTIFY_TOKEN with length >= {self.min_token_len}'
                )
            if not raw_robot or len(raw_robot) < self.min_token_len:
                raise ValueError(
                    f'external_mode requires CARE_ROBOT_TOKEN with length >= {self.min_token_len}'
                )
            if hmac.compare_digest(raw_staff, raw_robot):
                raise ValueError(
                    'external_mode requires CARE_NOTIFY_TOKEN and CARE_ROBOT_TOKEN to be distinct'
                )
            self.robot_auth_token = raw_robot
        else:
            self.robot_auth_token = raw_robot if raw_robot else raw_staff
        self.auth_token = raw_staff
        self.db_path = Path(db_path)
        self.media_dir = Path(media_dir)
        self.db_path.parent.mkdir(parents=True, exist_ok=True)
        self.media_dir.mkdir(mode=0o700, parents=True, exist_ok=True)
        self.retention_days = max(1, int(retention_days))
        self.status_stale_s = max(1.0, float(status_stale_s))
        self.map_meta = load_ros_map(map_yaml) if map_yaml else None
        self._lock = threading.Lock()
        self._purge_lock = threading.Lock()
        self._purge_stop = threading.Event()
        self._purge_thread = None
        self._session_lock = threading.Lock()
        self._boot_secret = os.urandom(32)
        self._session_signing_key = hmac.new(
            self._boot_secret,
            f'care-staff-session-v1:{self.auth_token}'.encode('utf-8'),
            hashlib.sha256,
        ).digest()
        self._revoked_sids = {}
        self.journal_mode = 'unknown'
        self._init_db()

    def _connect(self):
        conn = sqlite3.connect(str(self.db_path), timeout=30.0)
        conn.row_factory = sqlite3.Row
        conn.execute('PRAGMA busy_timeout = 10000')
        conn.execute('PRAGMA foreign_keys = ON')
        conn.execute('PRAGMA synchronous = NORMAL')
        return conn

    def _init_db(self):
        with self._lock, self._connect() as conn:
            mode_row = conn.execute('PRAGMA journal_mode = WAL').fetchone()
            self.journal_mode = str(mode_row[0]).lower() if mode_row else 'unknown'
            conn.execute('PRAGMA wal_autocheckpoint = 1000')
            conn.executescript(
                """
                CREATE TABLE IF NOT EXISTS notifications (
                    id INTEGER PRIMARY KEY AUTOINCREMENT,
                    receipt_id TEXT NOT NULL UNIQUE,
                    encounter_id TEXT NOT NULL,
                    notification_type TEXT NOT NULL,
                    staff_image_file TEXT,
                    raw_image_ref TEXT,
                    image_status TEXT NOT NULL DEFAULT 'ok',
                    image_error_code TEXT,
                    image_error_message TEXT,
                    audio_file TEXT,
                    audio_status TEXT NOT NULL,
                    audio_error TEXT,
                    pos_x REAL,
                    pos_y REAL,
                    position_source TEXT NOT NULL DEFAULT 'unavailable',
                    detected_at_ns INTEGER NOT NULL,
                    detected_at_iso TEXT NOT NULL,
                    person_count INTEGER NOT NULL,
                    fall_suspect INTEGER NOT NULL,
                    fall_evidence_json TEXT,
                    created_at_s REAL NOT NULL,
                    UNIQUE(encounter_id, notification_type)
                );
                CREATE TABLE IF NOT EXISTS robot_status (
                    id INTEGER PRIMARY KEY CHECK (id = 1),
                    phase TEXT NOT NULL,
                    detail TEXT,
                    updated_at_s REAL NOT NULL
                );
                CREATE TABLE IF NOT EXISTS resume_requests (
                    id INTEGER PRIMARY KEY AUTOINCREMENT,
                    encounter_id TEXT,
                    operator TEXT NOT NULL,
                    note TEXT,
                    status TEXT NOT NULL,
                    created_at_s REAL NOT NULL
                );
                CREATE INDEX IF NOT EXISTS idx_notifications_created_at
                    ON notifications(created_at_s);
                CREATE INDEX IF NOT EXISTS idx_resume_requests_status_enc
                    ON resume_requests(status, encounter_id);
                """
            )
            cols = {r['name'] for r in conn.execute('PRAGMA table_info(notifications)').fetchall()}
            if 'position_source' not in cols:
                conn.execute("ALTER TABLE notifications ADD COLUMN position_source TEXT NOT NULL DEFAULT 'unavailable'")
            migrated_image_cols = False
            if 'image_status' not in cols:
                conn.execute("ALTER TABLE notifications ADD COLUMN image_status TEXT NOT NULL DEFAULT 'ok'")
                migrated_image_cols = True
            if 'image_error_code' not in cols:
                conn.execute('ALTER TABLE notifications ADD COLUMN image_error_code TEXT')
            if 'image_error_message' not in cols:
                conn.execute('ALTER TABLE notifications ADD COLUMN image_error_message TEXT')
            if migrated_image_cols:
                conn.execute(
                    """
                    UPDATE notifications
                    SET image_status = 'missing',
                        image_error_code = 'IMAGE_MISSING',
                        image_error_message = ?
                    WHERE staff_image_file IS NULL AND image_status = 'ok'
                    """,
                    (IMAGE_ERROR_CATALOG['IMAGE_MISSING'],),
                )
            conn.commit()

    def check_auth(self, token):
        if not self.auth_token:
            return False
        if not token or not isinstance(token, str):
            return False
        return hmac.compare_digest(token.strip(), self.auth_token)

    def check_robot_auth(self, token):
        if not self.robot_auth_token:
            return False
        if not token or not isinstance(token, str):
            return False
        return hmac.compare_digest(token.strip(), self.robot_auth_token)

    def _sign_session_payload(self, payload_b64):
        sig = hmac.new(
            self._session_signing_key,
            payload_b64.encode('ascii'),
            hashlib.sha256,
        ).digest()
        return base64.urlsafe_b64encode(sig).rstrip(b'=').decode('ascii')

    def create_session_cookie(self, *, now_s=None):
        now_int = int(time.time() if now_s is None else now_s)
        payload = {
            'sid': uuid.uuid4().hex,
            'iat': now_int,
            'exp': now_int + self.session_ttl_s,
        }
        raw = json.dumps(payload, separators=(',', ':'), sort_keys=True).encode('utf-8')
        payload_b64 = base64.urlsafe_b64encode(raw).rstrip(b'=').decode('ascii')
        sig_b64 = self._sign_session_payload(payload_b64)
        return f'{payload_b64}.{sig_b64}', self.session_ttl_s

    def _decode_signed_session(self, cookie_val):
        if not self.auth_token or not cookie_val or not isinstance(cookie_val, str):
            return None
        parts = cookie_val.strip().split('.')
        if len(parts) != 2 or not parts[0] or not parts[1]:
            return None
        payload_b64, sig_b64 = parts
        expected_sig = self._sign_session_payload(payload_b64)
        if not hmac.compare_digest(sig_b64, expected_sig):
            return None
        try:
            pad = '=' * (-len(payload_b64) % 4)
            data = json.loads(base64.urlsafe_b64decode((payload_b64 + pad).encode('ascii')).decode('utf-8'))
        except Exception:
            return None
        if not isinstance(data, dict):
            return None
        sid = data.get('sid')
        iat = data.get('iat')
        exp = data.get('exp')
        if not (isinstance(sid, str) and len(sid) == 32):
            return None
        if not (isinstance(iat, (int, float)) and isinstance(exp, (int, float))):
            return None
        return data

    def verify_session_cookie(self, cookie_val, *, now_s=None):
        data = self._decode_signed_session(cookie_val)
        if data is None:
            return False
        now = float(time.time() if now_s is None else now_s)
        if now >= float(data['exp']) or float(data['iat']) > now + 60.0:
            return False
        sid = data['sid']
        with self._session_lock:
            if sid in self._revoked_sids:
                return False
        return True

    def revoke_session_cookie(self, cookie_val, *, now_s=None):
        data = self._decode_signed_session(cookie_val)
        if data is None:
            return False
        now = float(time.time() if now_s is None else now_s)
        with self._session_lock:
            expired = [k for k, exp in self._revoked_sids.items() if exp <= now]
            for k in expired:
                self._revoked_sids.pop(k, None)
            self._revoked_sids[data['sid']] = float(data['exp'])
        return True

    def _save_validated_file(self, data, orig_name, *, kind):
        if not data:
            return None
        ext = Path(str(orig_name or '')).suffix.lower()
        if kind == 'image':
            if ext not in ALLOWED_IMAGE_EXTS:
                raise ValueError(f'unsupported image extension: {ext}')
            if len(data) > MAX_IMAGE_BYTES:
                raise ValueError('image exceeds max allowed size')
            # Validate magic header (JPEG or PNG)
            if not (data.startswith(b'\xff\xd8\xff') or data.startswith(b'\x89PNG\r\n\x1a\n')):
                raise ValueError('invalid image binary header')
        elif kind == 'audio':
            if ext != '.wav':
                raise ValueError(f'unsupported audio extension: {ext}')
            if len(data) > MAX_AUDIO_BYTES:
                raise ValueError('audio exceeds max allowed size')
            if not (data.startswith(b'RIFF') and data[8:12] == b'WAVE'):
                raise ValueError('invalid WAV binary header')
        else:
            raise ValueError(f'unknown media kind: {kind}')

        safe_name = f'{uuid.uuid4().hex}{ext}'
        target = self.media_dir / safe_name
        tmp = self.media_dir / f'.tmp-{safe_name}'
        tmp.write_bytes(data)
        os.replace(tmp, target)
        return safe_name

    def register_notification(self, meta, *, image_bytes=None, image_name=None,
                              audio_bytes=None, audio_name=None):
        if not isinstance(meta, dict):
            raise ValueError('metadata must be a JSON object')
        for k in FORBIDDEN_EXTERNAL_KEYS:
            if k in meta:
                raise ValueError(f'forbidden field in external notification: {k}')
        enc_id = str(meta.get('encounter_id') or '').strip()
        ntype = str(meta.get('notification_type') or '').strip()
        audio_status = str(meta.get('audio_status') or 'ok').strip()
        if not enc_id:
            raise ValueError('encounter_id is required')
        if ntype not in ALLOWED_TYPES:
            raise ValueError(f'unsupported notification_type: {ntype}')
        if audio_status not in ALLOWED_AUDIO_STATUS:
            raise ValueError(f'unsupported audio_status: {audio_status}')
        raw_img_status = meta.get('image_status')
        if raw_img_status is not None:
            image_status = str(raw_img_status).strip()
            if image_status not in ALLOWED_IMAGE_STATUS:
                raise ValueError(f'unsupported image_status: {image_status}')
        else:
            image_status = 'ok' if image_bytes else 'missing'

        pos = meta.get('position') if isinstance(meta.get('position'), dict) else None
        pos_x = float(pos['x']) if pos and type(pos.get('x')) in (int, float) and math.isfinite(pos['x']) else None
        pos_y = float(pos['y']) if pos and type(pos.get('y')) in (int, float) and math.isfinite(pos['y']) else None
        det_ns = int(meta.get('detected_at_ns') or time.time_ns())
        det_iso = str(meta.get('detected_at_iso') or datetime.fromtimestamp(det_ns / 1e9, tz=timezone.utc).isoformat())
        person_count = int(meta.get('person_count', 1))
        fall_suspect = 1 if (meta.get('fall_suspect') or ntype == 'fall_suspect') else 0
        raw_ref = Path(str(meta['raw_image_ref'])).name if meta.get('raw_image_ref') else None
        fall_ev = json.dumps(meta['fall_evidence'], ensure_ascii=False) if isinstance(meta.get('fall_evidence'), dict) else None

        with self._lock:
            # Fast idempotency check before writing files.
            with self._connect() as conn:
                existing = conn.execute(
                    'SELECT receipt_id FROM notifications WHERE encounter_id=? AND notification_type=?',
                    (enc_id, ntype),
                ).fetchone()
                if existing is not None:
                    return dict(accepted=True, deduplicated=True, receipt_id=existing['receipt_id'])

            saved_files = []
            try:
                img_file = self._save_validated_file(image_bytes, image_name, kind='image') if image_bytes else None
                if img_file:
                    saved_files.append(img_file)
                    eff_img_status = 'ok'
                    img_err_code = None
                    img_err_msg = None
                elif image_status == 'not_applicable':
                    eff_img_status = 'not_applicable'
                    img_err_code = None
                    img_err_msg = None
                else:
                    eff_img_status = 'missing'
                    raw_code = str(meta.get('image_error_code') or '').strip()
                    img_err_code = raw_code if raw_code in IMAGE_ERROR_CATALOG else 'IMAGE_MISSING'
                    img_err_msg = IMAGE_ERROR_CATALOG[img_err_code]
                aud_file = None
                if audio_bytes and audio_status == 'ok':
                    aud_file = self._save_validated_file(audio_bytes, audio_name, kind='audio')
                    if aud_file:
                        saved_files.append(aud_file)
                safe_audio_error = _sanitize_error(meta.get('audio_error')) if meta.get('audio_error') else None
                receipt_id = f'rcpt-{uuid.uuid4().hex[:16]}'
                with self._connect() as conn:
                    conn.execute(
                        """
                        INSERT INTO notifications (
                            receipt_id, encounter_id, notification_type,
                            staff_image_file, raw_image_ref,
                            image_status, image_error_code, image_error_message,
                            audio_file, audio_status, audio_error, pos_x, pos_y, position_source,
                            detected_at_ns, detected_at_iso, person_count,
                            fall_suspect, fall_evidence_json, created_at_s
                        ) VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)
                        """,
                        (
                            receipt_id, enc_id, ntype,
                            img_file, raw_ref,
                            eff_img_status, img_err_code, img_err_msg,
                            aud_file, audio_status, safe_audio_error, pos_x, pos_y,
                            (str(meta.get('position_source') or 'robot_pose_at_detection') if pos_x is not None else 'unavailable'),
                            det_ns, det_iso, person_count,
                            fall_suspect, fall_ev, time.time(),
                        ),
                    )
                    conn.commit()
                return dict(accepted=True, deduplicated=False, receipt_id=receipt_id,
                            staff_image_file=img_file, audio_file=aud_file,
                            image_status=eff_img_status, image_error_code=img_err_code,
                            image_error_message=img_err_msg)
            except sqlite3.IntegrityError:
                for fn in saved_files:
                    (self.media_dir / fn).unlink(missing_ok=True)
                with self._connect() as conn:
                    row = conn.execute(
                        'SELECT receipt_id FROM notifications WHERE encounter_id=? AND notification_type=?',
                        (enc_id, ntype),
                    ).fetchone()
                return dict(accepted=True, deduplicated=True, receipt_id=row['receipt_id'] if row else None)
            except Exception:
                for fn in saved_files:
                    (self.media_dir / fn).unlink(missing_ok=True)
                raise

    def _row_to_dict(self, row):
        pos = dict(x=row['pos_x'], y=row['pos_y']) if row['pos_x'] is not None and row['pos_y'] is not None else None
        pixel = ros_map_to_pixel(self.map_meta, pos) if pos is not None else None
        keys = row.keys()
        img_status = row['image_status'] if 'image_status' in keys and row['image_status'] else ('ok' if row['staff_image_file'] else 'missing')
        img_code = row['image_error_code'] if 'image_error_code' in keys else (None if img_status == 'ok' else 'IMAGE_MISSING')
        img_msg = row['image_error_message'] if 'image_error_message' in keys else (
            IMAGE_ERROR_CATALOG.get(img_code, IMAGE_ERROR_CATALOG['IMAGE_MISSING']) if img_status == 'missing' else None
        )
        return dict(
            id=row['id'],
            receipt_id=row['receipt_id'],
            encounter_id=row['encounter_id'],
            notification_type=row['notification_type'],
            staff_image_url=(f"/api/media/{row['staff_image_file']}" if row['staff_image_file'] else None),
            raw_image_ref=row['raw_image_ref'],
            image_status=img_status,
            image_error_code=img_code,
            image_error_message=img_msg,
            image_error=img_msg,
            audio_url=(f"/api/media/{row['audio_file']}" if row['audio_file'] else None),
            audio_status=row['audio_status'],
            audio_error=row['audio_error'],
            position=pos,
            position_source=(row['position_source'] if 'position_source' in row.keys() else ('robot_pose_at_detection' if pos else 'unavailable')),
            map_pixel=pixel,
            detected_at_ns=row['detected_at_ns'],
            detected_at_iso=row['detected_at_iso'],
            person_count=row['person_count'],
            fall_suspect=bool(row['fall_suspect']),
            fall_evidence=(json.loads(row['fall_evidence_json']) if row['fall_evidence_json'] else None),
            created_at_s=row['created_at_s'],
        )

    def list_notifications(self, *, after_id=0, limit=50):
        with self._connect() as conn:
            rows = conn.execute(
                'SELECT * FROM notifications WHERE id > ? ORDER BY id DESC LIMIT ?',
                (int(after_id), max(1, min(200, int(limit)))),
            ).fetchall()
        return [self._row_to_dict(r) for r in rows]

    def get_media_path(self, filename):
        if not filename or not SAFE_MEDIA_RE.fullmatch(str(filename)):
            return None
        path = (self.media_dir / filename).resolve()
        if not path.is_relative_to(self.media_dir.resolve()) or not path.is_file():
            return None
        return path

    def update_status(self, phase, detail=''):
        with self._lock, self._connect() as conn:
            conn.execute(
                """
                INSERT INTO robot_status (id, phase, detail, updated_at_s)
                VALUES (1, ?, ?, ?)
                ON CONFLICT(id) DO UPDATE SET phase=excluded.phase, detail=excluded.detail, updated_at_s=excluded.updated_at_s
                """,
                (str(phase), str(detail or ''), time.time()),
            )
            conn.commit()
        return self.get_status()

    def get_status(self, *, now_s=None):
        now = time.time() if now_s is None else float(now_s)
        with self._connect() as conn:
            row = conn.execute('SELECT phase, detail, updated_at_s FROM robot_status WHERE id=1').fetchone()
        if row is None or row['updated_at_s'] is None:
            return dict(
                phase='unknown',
                detail='未接続',
                updated_at_s=None,
                age_s=None,
                stale=True,
                connection_state='disconnected',
                display_status='未接続',
            )
        age_s = max(0.0, now - float(row['updated_at_s']))
        is_stale = age_s > self.status_stale_s
        if is_stale:
            return dict(
                phase='disconnected',
                last_phase=row['phase'],
                detail=row['detail'],
                updated_at_s=row['updated_at_s'],
                age_s=round(age_s, 1),
                stale=True,
                connection_state='stale',
                display_status=f'通信途絶（最終更新から{int(age_s)}秒経過）',
            )
        detail = row['detail'] or ''
        return dict(
            phase=row['phase'],
            last_phase=row['phase'],
            detail=detail,
            updated_at_s=row['updated_at_s'],
            age_s=round(age_s, 1),
            stale=False,
            connection_state='connected',
            display_status=(f"{row['phase']} ({detail})" if detail else str(row['phase'])),
        )

    def create_resume_request(self, *, encounter_id=None, operator='staff', note=''):
        op = str(operator or '').strip()
        if not op:
            raise ValueError('operator is required')
        enc = str(encounter_id or '').strip()
        if not enc:
            raise ValueError('encounter_id is required')
        with self._lock, self._connect() as conn:
            exists = conn.execute(
                'SELECT id FROM notifications WHERE encounter_id = ? LIMIT 1', (enc,),
            ).fetchone()
            if exists is None:
                raise KeyError('unknown_encounter_id')
            cur = conn.execute(
                'INSERT INTO resume_requests (encounter_id, operator, note, status, created_at_s) VALUES (?, ?, ?, ?, ?)',
                (enc, op, str(note or ''), 'requested', time.time()),
            )
            conn.commit()
            rid = cur.lastrowid
        return dict(id=rid, encounter_id=enc, operator=op, status='requested',
                    note='再開要求を受理しました（ロボットの安全条件確認後に再開されます）')

    def ack_resume_request(self, request_id, *, status='consumed', note=''):
        if status not in ('consumed', 'rejected'):
            raise ValueError('invalid resume ack status')
        with self._lock, self._connect() as conn:
            cur = conn.execute(
                'UPDATE resume_requests SET status=?, note=? WHERE id=?',
                (str(status), str(note or ''), int(request_id)),
            )
            conn.commit()
            if cur.rowcount == 0:
                raise KeyError('unknown_resume_request')
        return dict(id=int(request_id), status=str(status), note=str(note or ''))

    def list_resume_requests(self, *, status='requested'):
        with self._connect() as conn:
            rows = conn.execute(
                'SELECT * FROM resume_requests WHERE status=? ORDER BY id DESC LIMIT 20',
                (str(status),),
            ).fetchall()
        return [dict(r) for r in rows]

    def purge_expired(self, *, now_s=None):
        if not self._purge_lock.acquire(blocking=False):
            return 0
        try:
            cutoff = (time.time() if now_s is None else float(now_s)) - self.retention_days * 86400.0
            files_to_unlink = []
            deleted_count = 0
            with self._lock, self._connect() as conn:
                rows = conn.execute(
                    """
                    SELECT id, staff_image_file, audio_file
                    FROM notifications
                    WHERE created_at_s < ?
                      AND encounter_id NOT IN (
                          SELECT encounter_id FROM resume_requests
                          WHERE status = 'requested'
                            AND encounter_id IS NOT NULL
                            AND created_at_s >= ?
                      )
                    """,
                    (cutoff, cutoff),
                ).fetchall()
                ids = [int(r['id']) for r in rows]
                if ids:
                    placeholders = ','.join('?' for _ in ids)
                    conn.execute(f'DELETE FROM notifications WHERE id IN ({placeholders})', ids)
                    deleted_count = len(ids)
                conn.execute(
                    'DELETE FROM resume_requests WHERE created_at_s < ?',
                    (cutoff,),
                )
                conn.commit()
                # Check remaining references before unlinking media files so shared/active files are never removed
                if rows:
                    candidates = set()
                    for r in rows:
                        for col in ('staff_image_file', 'audio_file'):
                            if r[col]:
                                candidates.add(r[col])
                    for fn in candidates:
                        still_ref = conn.execute(
                            'SELECT 1 FROM notifications WHERE staff_image_file=? OR audio_file=? LIMIT 1',
                            (fn, fn),
                        ).fetchone()
                        if still_ref is None:
                            files_to_unlink.append(fn)
            for fn in files_to_unlink:
                try:
                    (self.media_dir / fn).unlink(missing_ok=True)
                except OSError:
                    pass
            return deleted_count
        finally:
            self._purge_lock.release()

    def start_purge_scheduler(self, interval_s=3600.0):
        interval = float(interval_s)
        if interval <= 0:
            return
        if self._purge_thread is not None and self._purge_thread.is_alive():
            return
        self._purge_stop.clear()

        def _loop():
            while not self._purge_stop.wait(timeout=interval):
                try:
                    self.purge_expired()
                except Exception:
                    pass

        self._purge_thread = threading.Thread(target=_loop, daemon=True, name='care-staff-purge')
        self._purge_thread.start()

    def stop_purge_scheduler(self, timeout=2.0):
        self._purge_stop.set()
        if self._purge_thread is not None and self._purge_thread.is_alive():
            self._purge_thread.join(timeout=timeout)


PWA_MANIFEST_JSON = json.dumps(
    {
        'name': 'ココ介護',
        'short_name': 'ココ介護',
        'start_url': '/',
        'scope': '/',
        'display': 'standalone',
        'background_color': '#ffffff',
        'theme_color': '#2563a0',
        'icons': [
            {'src': '/icon-192.png', 'sizes': '192x192', 'type': 'image/png'},
            {'src': '/icon-512.png', 'sizes': '512x512', 'type': 'image/png'},
        ],
    },
    ensure_ascii=False,
    indent=2,
)

PWA_SW_JS = """self.addEventListener('install', (event) => {
  self.skipWaiting();
});
self.addEventListener('activate', (event) => {
  event.waitUntil(self.clients.claim());
});
// Do not cache person images, recorded audio, auth tokens, or notification API responses.
self.addEventListener('notificationclick', (event) => {
  event.notification.close();
  event.waitUntil(
    self.clients.matchAll({type: 'window', includeUncontrolled: true}).then((list) => {
      for (const client of list) {
        if ('focus' in client) return client.focus();
      }
      if (self.clients.openWindow) return self.clients.openWindow('/');
      return undefined;
    })
  );
});
"""

_PWA_ICON_CACHE = {}


def _make_pwa_icon_png(size):
    """Generate a minimal solid blue (#2563a0) PNG icon with a centered white cross."""
    size = int(size)
    if size in _PWA_ICON_CACHE:
        return _PWA_ICON_CACHE[size]
    bg = bytes((0x25, 0x63, 0xA0))
    fg = bytes((0xFF, 0xFF, 0xFF))
    arm_half = max(1, size // 10)
    span_lo = size // 4
    span_hi = size - span_lo
    mid = size // 2
    rows = []
    bg_row = b'\x00' + bg * size
    for y in range(size):
        in_v = (span_lo <= y < span_hi)
        in_h = (mid - arm_half <= y < mid + arm_half)
        if not in_v and not in_h:
            rows.append(bg_row)
            continue
        buf = bytearray(1 + size * 3)
        buf[0] = 0
        for x in range(size):
            px = fg if ((in_v and mid - arm_half <= x < mid + arm_half) or (in_h and span_lo <= x < span_hi)) else bg
            off = 1 + x * 3
            buf[off:off + 3] = px
        rows.append(bytes(buf))
    raw = b''.join(rows)

    def _chunk(tag, data):
        crc = zlib.crc32(tag + data) & 0xFFFFFFFF
        return struct.pack('>I', len(data)) + tag + data + struct.pack('>I', crc)

    ihdr = struct.pack('>IIBBBBB', size, size, 8, 2, 0, 0, 0)
    png = (
        b'\x89PNG\r\n\x1a\n'
        + _chunk(b'IHDR', ihdr)
        + _chunk(b'IDAT', zlib.compress(raw, level=6))
        + _chunk(b'IEND', b'')
    )
    _PWA_ICON_CACHE[size] = png
    return png


SMARTPHONE_HTML = """<!DOCTYPE html>
<html lang="ja">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<meta name="theme-color" content="#2563a0">
<meta name="apple-mobile-web-app-capable" content="yes">
<link rel="manifest" href="/manifest.webmanifest">
<link rel="apple-touch-icon" href="/icon-192.png">
<title>ココ介護 職員向け通知</title>
<style>
  body { font-family: system-ui, sans-serif; margin: 0; background: #f4f6f8; color: #1f2937; }
  header { background: #1e3a5f; color: #fff; padding: 12px 16px; display: flex; justify-content: space-between; align-items: center; }
  header h1 { margin: 0; font-size: 1.05rem; }
  .status-pill { font-size: 0.8rem; padding: 4px 8px; border-radius: 999px; background: #2d5585; }
  .status-pill.stale { background: #b45309; color: #fff; font-weight: 700; }
  .media-missing { background: #fffbeb; border: 1px solid #f59e0b; border-radius: 6px; padding: 6px 10px; color: #92400e; margin-top: 8px; }
  main { padding: 12px; max-width: 720px; margin: 0 auto; }
  .notice-bar { background: #eef2ff; border-left: 4px solid #3b82f6; padding: 8px 10px; font-size: 0.82rem; margin-bottom: 12px; }
  .auth-box { background: #fff; padding: 12px; border-radius: 10px; box-shadow: 0 1px 3px rgba(0,0,0,.08); margin-bottom: 12px; display: flex; gap: 8px; }
  .auth-box input { flex: 1; padding: 8px; border: 1px solid #cbd5e1; border-radius: 6px; }
  .btn-logout { background: #64748b; color: #fff; }
  .alert-bar { background: #fff; padding: 10px 12px; border-radius: 10px; box-shadow: 0 1px 3px rgba(0,0,0,.08); margin-bottom: 12px; display: flex; justify-content: space-between; align-items: center; gap: 8px; flex-wrap: wrap; font-size: 0.84rem; }
  .alert-status { color: #475569; }
  .btn-alert { background: #2563a0; color: #fff; padding: 7px 12px; font-size: 0.84rem; }
  .btn { border: none; border-radius: 8px; padding: 10px 14px; font-weight: 600; cursor: pointer; }
  .btn-primary { background: #2563eb; color: #fff; }
  .btn-resume { background: #059669; color: #fff; width: 100%; margin-top: 8px; font-size: 1rem; }
  .card { background: #fff; border-radius: 12px; padding: 14px; margin-bottom: 14px; box-shadow: 0 2px 6px rgba(0,0,0,.08); border-left: 6px solid #2563eb; }
  .card.fall { border-left-color: #dc2626; background: #fef2f2; }
  .badge { display: inline-block; padding: 3px 8px; border-radius: 6px; font-size: 0.78rem; font-weight: 700; color: #fff; }
  .badge.normal { background: #2563eb; }
  .badge.fall { background: #dc2626; }
  .meta { font-size: 0.85rem; color: #475569; margin: 6px 0; }
  img.person { width: 100%; max-height: 360px; object-fit: contain; border-radius: 8px; background: #111; margin-top: 8px; }
  audio { width: 100%; margin-top: 8px; }
  .map-wrap { position: relative; margin-top: 8px; background: #e2e8f0; border-radius: 8px; overflow: hidden; }
  .map-wrap img { width: 100%; display: block; }
  .pin { position: absolute; width: 14px; height: 14px; background: #dc2626; border: 2px solid #fff; border-radius: 50%; transform: translate(-50%, -50%); }
</style>
</head>
<body>
<header>
  <h1>ココ介護 職員向け通知</h1>
  <span class="status-pill" id="robot-status">状態: 未確認</span>
</header>
<main>
  <div class="notice-bar">
    ブラウザを開いている間、3秒ごとに新着通知を自動確認します（画面を閉じた状態のバックグラウンド通知には未対応です）。
  </div>
  <div class="auth-box">
    <input id="token-input" type="password" placeholder="認証トークンを入力">
    <button class="btn btn-primary" onclick="saveToken()">接続</button>
    <button class="btn btn-logout" id="logout-btn" onclick="logout()">ログアウト</button>
  </div>
  <div class="alert-bar">
    <span class="alert-status" id="alert-status">新着通知（音・振動）: タップで有効化</span>
    <button class="btn btn-alert" id="alert-enable-btn" onclick="enableAlertsFromUserGesture()">通知音・振動を有効化</button>
  </div>
  <section>
    <h2 style="font-size:0.95rem;margin:8px 0;">最新の通知</h2>
    <div id="latest"></div>
  </section>
  <section>
    <h2 style="font-size:0.95rem;margin:12px 0 8px;">過去の通知履歴</h2>
    <div id="history"></div>
  </section>
</main>
<script>
function clearLegacyStoredToken() {
  try {
    if (typeof localStorage !== 'undefined') {
      if (typeof localStorage.removeItem === 'function') localStorage.removeItem('care_token');
      else if (typeof localStorage.setItem === 'function') localStorage.setItem('care_token', '');
    }
  } catch (e) {}
  try {
    if (typeof sessionStorage !== 'undefined') {
      if (typeof sessionStorage.removeItem === 'function') sessionStorage.removeItem('care_token');
      else if (typeof sessionStorage.setItem === 'function') sessionStorage.setItem('care_token', '');
    }
  } catch (e) {}
}
clearLegacyStoredToken();
let sessionActive = true;
let authGeneration = 0;
let pollInFlightGen = -1;
let pollInFlightPromise = null;
let mapMeta = null;
let lastItems = [];
const cardStore = new Map();
let audioCtx = null;
let swRegPromise = null;
let alertBaselineReady = false;
const MAX_SEEN_ALERT_KEYS = 500;
const seenAlertKeys = new Set();
let maxSeenNumericId = 0;
const NORMAL_NOTES = [[880, 0, 0.4], [1175, 0.25, 0.4]];
const FALL_NOTES = [
  [1047, 0, 0.16], [1319, 0.18, 0.16], [1568, 0.36, 0.3],
  [1047, 0.85, 0.16], [1319, 1.03, 0.16], [1568, 1.21, 0.3],
];
const NORMAL_VIBRATE = [400, 200, 400];
const FALL_VIBRATE = [400, 200, 400, 200, 400];

function resetAlertState() {
  alertBaselineReady = false;
  seenAlertKeys.clear();
  maxSeenNumericId = 0;
}
function clearSensitiveDisplay(emptyLatestText) {
  for (const entry of cardStore.values()) {
    try {
      const a = entry.el.querySelector('audio');
      if (a) {
        if (typeof a.pause === 'function') a.pause();
        if (typeof a.removeAttribute === 'function') a.removeAttribute('src');
        if (typeof a.load === 'function') a.load();
      }
    } catch (e) {}
    if (entry.el.parentNode) entry.el.parentNode.removeChild(entry.el);
  }
  cardStore.clear();
  mapMeta = null;
  lastItems = [];
  const latestEl = document.getElementById('latest');
  const historyEl = document.getElementById('history');
  if (latestEl) syncContainer(latestEl, [], emptyLatestText || '通知はまだありません', null);
  if (historyEl) syncContainer(historyEl, [], '履歴なし', null);
  const pill = document.getElementById('robot-status');
  if (pill) {
    pill.textContent = '状態: 未確認';
    pill.classList.toggle('stale', false);
  }
}
function registerServiceWorker() {
  try {
    if (swRegPromise) return swRegPromise;
    if (typeof navigator !== 'undefined' && navigator.serviceWorker && typeof navigator.serviceWorker.register === 'function') {
      swRegPromise = navigator.serviceWorker.register('/sw.js').catch(() => null);
      return swRegPromise;
    }
  } catch (e) {}
  return Promise.resolve(null);
}
function ensureAudioContext() {
  try {
    if (audioCtx) return audioCtx;
    const Ctor = (typeof AudioContext !== 'undefined' ? AudioContext : (typeof webkitAudioContext !== 'undefined' ? webkitAudioContext : null));
    if (!Ctor) return null;
    audioCtx = new Ctor();
    return audioCtx;
  } catch (e) {
    return null;
  }
}
function updateAlertStatusUI() {
  const stEl = document.getElementById('alert-status');
  const btnEl = document.getElementById('alert-enable-btn');
  if (!stEl) return;
  const audioReady = Boolean(audioCtx && audioCtx.state === 'running');
  const notifPerm = (typeof Notification !== 'undefined' && Notification.permission) ? Notification.permission : 'unsupported';
  if (audioReady && notifPerm === 'granted') {
    stEl.textContent = '新着通知（音・振動・OS通知）: 有効';
    if (btnEl) btnEl.textContent = '通知を再確認';
  } else if (audioReady) {
    stEl.textContent = notifPerm === 'denied'
      ? '新着通知（音・振動）: 有効（OS通知は端末設定で拒否）'
      : '新着通知（音・振動）: 有効';
    if (btnEl) btnEl.textContent = '通知を有効化';
  } else {
    stEl.textContent = '新着通知（音・振動）: タップで有効化（ブラウザ制約）';
    if (btnEl) btnEl.textContent = '通知音・振動を有効化';
  }
}
async function enableAlertsFromUserGesture() {
  try {
    const ctx = ensureAudioContext();
    if (ctx && typeof ctx.resume === 'function' && ctx.state !== 'running') {
      await ctx.resume();
    }
  } catch (e) {}
  try {
    await registerServiceWorker();
  } catch (e) {}
  try {
    if (typeof Notification !== 'undefined' && Notification.permission === 'default' && typeof Notification.requestPermission === 'function') {
      await Notification.requestPermission();
    }
  } catch (e) {}
  updateAlertStatusUI();
}
function playAlertSound(isFall) {
  try {
    const ctx = ensureAudioContext();
    if (!ctx) return false;
    if (typeof ctx.resume === 'function' && ctx.state === 'suspended') {
      try { ctx.resume(); } catch (e) {}
    }
    const now = ctx.currentTime;
    const notes = isFall ? FALL_NOTES : NORMAL_NOTES;
    notes.forEach(([freq, offset, duration]) => {
      const osc = ctx.createOscillator();
      const gain = ctx.createGain();
      const t = now + offset;
      osc.type = 'sine';
      osc.frequency.value = freq;
      gain.gain.setValueAtTime(0, t);
      gain.gain.linearRampToValueAtTime(0.4, t + 0.02);
      gain.gain.exponentialRampToValueAtTime(0.001, t + duration);
      osc.connect(gain);
      gain.connect(ctx.destination);
      osc.start(t);
      osc.stop(t + duration);
    });
    return true;
  } catch (e) {
    return false;
  }
}
function triggerAlertVibration(isFall) {
  try {
    if (typeof navigator !== 'undefined' && typeof navigator.vibrate === 'function') {
      navigator.vibrate(isFall ? FALL_VIBRATE : NORMAL_VIBRATE);
      return true;
    }
  } catch (e) {}
  return false;
}
async function showOsNotification(item) {
  try {
    if (typeof Notification === 'undefined' || Notification.permission !== 'granted') return false;
    let reg = await registerServiceWorker();
    if (!reg && typeof navigator !== 'undefined' && navigator.serviceWorker && navigator.serviceWorker.ready) {
      reg = await navigator.serviceWorker.ready;
    }
    if (!reg || typeof reg.showNotification !== 'function') return false;
    const isFall = Boolean(item.fall_suspect || item.notification_type === 'fall_suspect');
    const title = isFall ? '【緊急・転倒疑い】ココ介護' : '【見守り通知】ココ介護';
    const body = isFall
      ? '転倒の疑いがあります。至急確認してください。'
      : `人物を検知しました（人数: ${item.person_count ?? 1}名）`;
    const tag = `care-${item.encounter_id || itemKey(item)}-${item.notification_type || 'normal'}`;
    await reg.showNotification(title, {
      body,
      icon: '/icon-192.png',
      silent: true,
      tag,
    });
    return true;
  } catch (e) {
    return false;
  }
}
function isAlertAlreadySeen(item) {
  const k = itemKey(item);
  if (seenAlertKeys.has(k)) return true;
  if (item && item.id != null) {
    const n = Number(item.id);
    if (Number.isFinite(n) && n > 0 && n <= maxSeenNumericId) return true;
  }
  return false;
}
function rememberAlertKey(item) {
  const k = itemKey(item);
  if (seenAlertKeys.has(k)) seenAlertKeys.delete(k);
  seenAlertKeys.add(k);
  if (item && item.id != null) {
    const n = Number(item.id);
    if (Number.isFinite(n) && n > maxSeenNumericId) maxSeenNumericId = n;
  }
  while (seenAlertKeys.size > MAX_SEEN_ALERT_KEYS) {
    const oldest = seenAlertKeys.values().next().value;
    seenAlertKeys.delete(oldest);
  }
}
function handleNewNotificationAlerts(items) {
  const list = items || [];
  if (!alertBaselineReady) {
    for (const item of list) rememberAlertKey(item);
    alertBaselineReady = true;
    return;
  }
  const newItems = [];
  for (const item of list) {
    if (!isAlertAlreadySeen(item)) {
      newItems.push(item);
    }
  }
  for (const item of list) {
    rememberAlertKey(item);
  }
  if (!newItems.length) return;
  const anyFall = newItems.some(it => Boolean(it.fall_suspect || it.notification_type === 'fall_suspect'));
  playAlertSound(anyFall);
  triggerAlertVibration(anyFall);
  for (const item of newItems) {
    showOsNotification(item);
  }
}
const _initTokInp = document.getElementById('token-input');
if (_initTokInp) _initTokInp.value = '';
function handleUnauthorized(myGen) {
  if (myGen !== authGeneration) return;
  sessionActive = false;
  resetAlertState();
  clearSensitiveDisplay('認証が必要です');
  const pill = document.getElementById('robot-status');
  if (pill) {
    pill.textContent = '状態: 認証エラー（トークンを入力して接続してください）';
    pill.classList.add('stale');
  }
}
async function logout() {
  authGeneration += 1;
  sessionActive = false;
  clearLegacyStoredToken();
  const inp = document.getElementById('token-input');
  if (inp) inp.value = '';
  resetAlertState();
  clearSensitiveDisplay('ログアウト済み');
  try {
    await fetch('/api/logout', {
      method: 'POST',
      credentials: 'same-origin',
      headers: {'Content-Type': 'application/json', 'X-Care-CSRF': '1'},
      body: '{}',
    });
  } catch (e) {}
}
function extractAndScrubInviteToken() {
  try {
    const rawHash = (typeof location !== 'undefined' && location && location.hash) ? String(location.hash) : '';
    if (!rawHash || rawHash === '#') return '';
    const body = rawHash.startsWith('#') ? rawHash.slice(1) : rawHash;
    let inviteTok = '';
    const kept = [];
    for (const part of body.split('&')) {
      if (!part) continue;
      const eq = part.indexOf('=');
      const rawKey = eq >= 0 ? part.slice(0, eq) : part;
      const rawVal = eq >= 0 ? part.slice(eq + 1) : '';
      let key = rawKey;
      try { key = decodeURIComponent(rawKey.replace(/\+/g, ' ')); } catch (e) {}
      if (key === 'invite') {
        if (!inviteTok) {
          try { inviteTok = decodeURIComponent(rawVal.replace(/\+/g, ' ')).trim(); }
          catch (e) { inviteTok = rawVal.trim(); }
        }
        continue;
      }
      kept.push(part);
    }
    if (!inviteTok) return '';
    const remaining = kept.join('&');
    const cleanUrl = ((location.pathname || '/') + (location.search || '') + (remaining ? ('#' + remaining) : ''));
    try {
      if (typeof history !== 'undefined' && history && typeof history.replaceState === 'function') {
        history.replaceState(null, '', cleanUrl);
      } else {
        location.hash = remaining;
      }
    } catch (e) {
      try { location.hash = remaining; } catch (_e) {}
    }
    return inviteTok;
  } catch (e) {
    return '';
  }
}
async function authenticateWithToken(nextTok, opts) {
  const fromUserGesture = Boolean(opts && opts.fromUserGesture);
  const clearInput = Boolean(opts && opts.clearInput);
  authGeneration += 1;
  const myGen = authGeneration;
  sessionActive = false;
  clearLegacyStoredToken();
  resetAlertState();
  clearSensitiveDisplay('接続中...');
  if (fromUserGesture) enableAlertsFromUserGesture();
  try {
    const res = await fetch('/api/session', {
      method: 'POST',
      credentials: 'same-origin',
      headers: {'Content-Type': 'application/json', 'X-Care-CSRF': '1'},
      body: JSON.stringify({token: nextTok}),
    });
    if (myGen !== authGeneration) return false;
    if (!res.ok) {
      handleUnauthorized(myGen);
      return false;
    }
    if (clearInput) {
      const inp = document.getElementById('token-input');
      if (inp) inp.value = '';
    }
    sessionActive = true;
    await pollAll();
    return true;
  } catch (e) {
    if (myGen !== authGeneration) return false;
    const pill = document.getElementById('robot-status');
    if (pill) {
      pill.textContent = '状態: サーバー通信エラー';
      pill.classList.add('stale');
    }
    return false;
  }
}
function tryInviteAutoLogin() {
  const inviteTok = extractAndScrubInviteToken();
  if (!inviteTok) return null;
  return authenticateWithToken(inviteTok, {fromUserGesture: false, clearInput: false});
}
async function saveToken() {
  const inp = document.getElementById('token-input');
  const nextTok = inp ? inp.value.trim() : '';
  if (!nextTok) {
    await logout();
    return;
  }
  await authenticateWithToken(nextTok, {fromUserGesture: true, clearInput: true});
}
function escapeHtml(s) {
  return String(s ?? '').replace(/[&<>"']/g, c => ({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[c]));
}
async function requestResume(encId) {
  const res = await fetch('/api/resume', {
    method: 'POST',
    credentials: 'same-origin',
    headers: {'Content-Type': 'application/json', 'X-Care-CSRF': '1'},
    body: JSON.stringify({encounter_id: encId, operator: 'staff_browser'})
  });
  if (res.status === 401) {
    handleUnauthorized(authGeneration);
  }
  const data = await res.json();
  alert(res.ok ? (data.note || '再開要求を送信しました') : ('再開要求失敗: ' + (data.error || res.status)));
}
function itemKey(item) {
  return String(item.id != null ? item.id : item.encounter_id);
}
function isAudioPlaying(cardEl) {
  const audio = cardEl ? cardEl.querySelector('audio') : null;
  return Boolean(audio && !audio.paused && !audio.ended);
}
function buildCardParts(item, isLatest) {
  const isFall = Boolean(item.fall_suspect || item.notification_type === 'fall_suspect');
  const badge = isFall ? '<span class="badge fall">転倒疑い・優先通知</span>' : '<span class="badge normal">通常見守り通知</span>';
  const posText = item.position ? `x=${item.position.x.toFixed(2)}m, y=${item.position.y.toFixed(2)}m` : '位置取得不能';
  const headHtml = `${badge} <span class="meta">ID: ${escapeHtml(item.encounter_id)}</span>`;
  const metaHtml = `発見時刻: ${escapeHtml(item.detected_at_iso)} / 人数: ${escapeHtml(item.person_count)}名 / 位置: ${escapeHtml(posText)}`;
  let imgHtml = '';
  if (item.staff_image_url) {
    imgHtml = `<img class="person" src="${escapeHtml(item.staff_image_url)}" alt="人物画像">`;
  } else if (item.image_status !== 'not_applicable') {
    const imgReason = item.image_error_message || item.image_error || '職員向け画像を取得できませんでした。';
    imgHtml = `<div class="meta media-missing">画像なし: ${escapeHtml(imgReason)}</div>`;
  }
  const audioSrc = item.audio_url ? String(item.audio_url) : '';
  let audioFallbackHtml = '';
  if (!audioSrc && item.audio_status && item.audio_status !== 'not_applicable') {
    audioFallbackHtml = `<div class="meta">音声状態: ${escapeHtml(item.audio_status)} (${escapeHtml(item.audio_error || '')})</div>`;
  }
  let mapHtml = '';
  if (mapMeta && item.map_pixel && item.map_pixel.in_bounds) {
    const leftPct = (item.map_pixel.px / mapMeta.width * 100).toFixed(2);
    const topPct = (item.map_pixel.py / mapMeta.height * 100).toFixed(2);
    mapHtml = `<div class="map-wrap"><img src="/api/map/image" alt="地図"><div class="pin" style="left:${leftPct}%;top:${topPct}%;"></div></div>`;
  }
  const resumeHtml = isLatest ? `<button class="btn btn-resume" onclick="requestResume('${escapeHtml(item.encounter_id)}')">巡回再開を要求（安全確認後に再開）</button>` : '';
  return {isFall, headHtml, metaHtml, imgHtml, audioSrc, audioFallbackHtml, mapHtml, resumeHtml};
}
function ensureCard(item, isLatest) {
  const key = itemKey(item);
  const parts = buildCardParts(item, isLatest);
  let entry = cardStore.get(key);
  if (!entry) {
    const el = document.createElement('div');
    el.dataset.cardKey = key;
    const head = document.createElement('div');
    const meta = document.createElement('div');
    meta.className = 'meta';
    const imgSlot = document.createElement('div');
    const audioSlot = document.createElement('div');
    const mapSlot = document.createElement('div');
    const actionSlot = document.createElement('div');
    el.append(head, meta, imgSlot, audioSlot, mapSlot, actionSlot);
    entry = {el, head, meta, imgSlot, audioSlot, mapSlot, actionSlot, state: {}};
    cardStore.set(key, entry);
  }
  const st = entry.state;
  const cls = 'card' + (parts.isFall ? ' fall' : '');
  if (st.cls !== cls) { entry.el.className = cls; st.cls = cls; }
  if (st.headHtml !== parts.headHtml) { entry.head.innerHTML = parts.headHtml; st.headHtml = parts.headHtml; }
  if (st.metaHtml !== parts.metaHtml) { entry.meta.textContent = parts.metaHtml; st.metaHtml = parts.metaHtml; }
  if (st.imgHtml !== parts.imgHtml) { entry.imgSlot.innerHTML = parts.imgHtml; st.imgHtml = parts.imgHtml; }
  if (st.audioSrc !== parts.audioSrc || st.audioFallbackHtml !== parts.audioFallbackHtml) {
    if (parts.audioSrc) {
      let audio = entry.audioSlot.querySelector('audio');
      if (!audio) {
        entry.audioSlot.innerHTML = '';
        audio = document.createElement('audio');
        audio.controls = true;
        audio.addEventListener('ended', () => reconcileNotifications(lastItems));
        entry.audioSlot.appendChild(audio);
      }
      if (audio.getAttribute('src') !== parts.audioSrc) {
        audio.setAttribute('src', parts.audioSrc);
      }
    } else {
      entry.audioSlot.innerHTML = parts.audioFallbackHtml;
    }
    st.audioSrc = parts.audioSrc;
    st.audioFallbackHtml = parts.audioFallbackHtml;
  }
  if (st.mapHtml !== parts.mapHtml) { entry.mapSlot.innerHTML = parts.mapHtml; st.mapHtml = parts.mapHtml; }
  if (st.resumeHtml !== parts.resumeHtml) { entry.actionSlot.innerHTML = parts.resumeHtml; st.resumeHtml = parts.resumeHtml; }
  return entry.el;
}
function moveCardPreservingPausedTime(container, cardEl, beforeNode, pausedTimes) {
  const audio = cardEl.querySelector('audio');
  const snap = pausedTimes ? (pausedTimes.get(cardEl) || 0) : 0;
  const savedTime = snap || ((audio && audio.paused && audio.currentTime > 0) ? audio.currentTime : 0);
  container.insertBefore(cardEl, beforeNode || null);
  if (audio && savedTime > 0) {
    const restore = () => {
      try { audio.currentTime = savedTime; } catch (e) {}
    };
    if (audio.readyState >= 1) restore();
    else audio.addEventListener('loadedmetadata', restore, {once: true});
  }
}
function syncContainer(container, desiredEls, emptyText, pausedTimes) {
  const placeholder = container.querySelector(':scope > .empty-placeholder');
  if (!desiredEls.length) {
    for (const child of Array.from(container.children)) {
      if (child !== placeholder) container.removeChild(child);
    }
    if (!placeholder) {
      const div = document.createElement('div');
      div.className = 'meta empty-placeholder';
      div.textContent = emptyText;
      container.appendChild(div);
    } else if (placeholder.textContent !== emptyText) {
      placeholder.textContent = emptyText;
    }
    return;
  }
  if (placeholder) container.removeChild(placeholder);
  const desiredSet = new Set(desiredEls);
  for (const child of Array.from(container.children)) {
    if (!desiredSet.has(child)) {
      container.removeChild(child);
    }
  }
  // Insert/reorder without ever detaching a card that is already in place (or playing).
  for (let i = desiredEls.length - 1; i >= 0; i--) {
    const el = desiredEls[i];
    const nextEl = desiredEls[i + 1] || null;
    if (el.parentNode !== container || el.nextSibling !== nextEl) {
      if (isAudioPlaying(el) && el.parentNode === container) {
        continue;
      }
      moveCardPreservingPausedTime(container, el, nextEl, pausedTimes);
    }
  }
}
function reconcileNotifications(items) {
  lastItems = items || [];
  const latestEl = document.getElementById('latest');
  const historyEl = document.getElementById('history');
  const activeKeys = new Set();
  const latestCards = [];
  const historyCards = [];
  if (lastItems.length) {
    const firstKey = itemKey(lastItems[0]);
    activeKeys.add(firstKey);
    latestCards.push(ensureCard(lastItems[0], true));
    for (let i = 1; i < lastItems.length; i++) {
      const k = itemKey(lastItems[i]);
      activeKeys.add(k);
      const cardEl = ensureCard(lastItems[i], false);
      // Keep a playing card in #latest until playback ends so reparenting never pauses audio.
      if (cardEl.parentNode === latestEl && isAudioPlaying(cardEl)) {
        latestCards.push(cardEl);
      } else {
        historyCards.push(cardEl);
      }
    }
  }
  // Keep any playing card mounted even if aged out of list, until playback finishes.
  for (const [k, entry] of Array.from(cardStore.entries())) {
    if (!activeKeys.has(k)) {
      if (isAudioPlaying(entry.el)) {
        if (entry.el.parentNode === latestEl) latestCards.push(entry.el);
        else if (entry.el.parentNode === historyEl) historyCards.push(entry.el);
      } else {
        if (entry.el.parentNode) entry.el.parentNode.removeChild(entry.el);
        cardStore.delete(k);
      }
    }
  }
  const pausedTimes = new Map();
  for (const entry of cardStore.values()) {
    const a = entry.el.querySelector('audio');
    if (a && a.paused && !a.ended && a.currentTime > 0) {
      pausedTimes.set(entry.el, a.currentTime);
    }
  }
  syncContainer(latestEl, latestCards, '通知はまだありません', pausedTimes);
  syncContainer(historyEl, historyCards, '履歴なし', pausedTimes);
}
function pollAll() {
  if (!sessionActive) return Promise.resolve();
  const myGen = authGeneration;
  if (pollInFlightGen === myGen && pollInFlightPromise) return pollInFlightPromise;
  pollInFlightGen = myGen;
  const p = _runPoll(myGen).finally(() => {
    if (pollInFlightGen === myGen) {
      pollInFlightGen = -1;
      pollInFlightPromise = null;
    }
  });
  pollInFlightPromise = p;
  return p;
}
async function _runPoll(myGen) {
  const fetchOpts = {credentials: 'same-origin'};
  try {
    if (!mapMeta) {
      const mr = await fetch('/api/map', fetchOpts);
      if (myGen !== authGeneration) return;
      if (mr.status === 401) {
        handleUnauthorized(myGen);
        return;
      }
      if (mr.ok) {
        const md = await mr.json();
        if (myGen !== authGeneration) return;
        if (md.available) mapMeta = md;
      }
    }
    const pill = document.getElementById('robot-status');
    const sr = await fetch('/api/status', fetchOpts);
    if (myGen !== authGeneration) return;
    if (sr.status === 401) {
      handleUnauthorized(myGen);
      return;
    }
    if (sr.ok) {
      const st = await sr.json();
      if (myGen !== authGeneration) return;
      const label = st.display_status || `${st.phase} (${st.detail || ''})`;
      if (pill) {
        pill.textContent = `状態: ${label}`;
        pill.classList.toggle('stale', Boolean(st.stale || st.connection_state !== 'connected'));
      }
    } else if (pill) {
      pill.textContent = '状態: サーバー応答エラー';
      pill.classList.add('stale');
    }
    const nr = await fetch('/api/notifications', fetchOpts);
    if (myGen !== authGeneration) return;
    if (nr.status === 401) {
      handleUnauthorized(myGen);
      return;
    }
    if (!nr.ok) return;
    const data = await nr.json();
    if (myGen !== authGeneration) return;
    const list = data.notifications || [];
    reconcileNotifications(list);
    handleNewNotificationAlerts(list);
  } catch (e) {
    if (myGen !== authGeneration) return;
    const pill = document.getElementById('robot-status');
    if (pill) {
      pill.textContent = '状態: サーバー通信エラー';
      pill.classList.add('stale');
    }
  }
}
registerServiceWorker();
updateAlertStatusUI();
try {
  if (typeof document !== 'undefined' && typeof document.addEventListener === 'function') {
    const resumeOnGesture = () => {
      try {
        const ctx = ensureAudioContext();
        if (ctx && typeof ctx.resume === 'function' && ctx.state === 'suspended') {
          ctx.resume().then(() => updateAlertStatusUI()).catch(() => {});
        } else {
          updateAlertStatusUI();
        }
      } catch (e) {}
    };
    document.addEventListener('pointerdown', resumeOnGesture, {passive: true});
  }
} catch (e) {}
try {
  if (typeof window !== 'undefined' && window && typeof window.addEventListener === 'function') {
    window.addEventListener('hashchange', () => {
      tryInviteAutoLogin();
    });
  }
} catch (e) {}
setInterval(pollAll, 3000);
if (!tryInviteAutoLogin()) {
  pollAll();
}
</script>
</body>
</html>
"""


def _extract_header_token(headers):
    tok = headers.get('X-Care-Token') or headers.get('x-care-token')
    if tok:
        return str(tok).strip()
    auth = headers.get('Authorization') or headers.get('authorization') or ''
    if str(auth).lower().startswith('bearer '):
        return str(auth)[7:].strip()
    return ''


def _extract_token(headers, query_token=None):
    tok = _extract_header_token(headers)
    if tok:
        return tok
    if query_token:
        return str(query_token).strip()
    return ''


def _extract_cookie(cookie_header, name=SESSION_COOKIE_NAME):
    if not cookie_header or not isinstance(cookie_header, str):
        return ''
    for part in cookie_header.split(';'):
        if '=' not in part:
            continue
        k, v = part.split('=', 1)
        if k.strip() == name:
            return v.strip()
    return ''


def _is_https_request(headers, scheme='http'):
    if str(scheme or '').lower() == 'https':
        return True
    proto = headers.get('X-Forwarded-Proto') or headers.get('x-forwarded-proto') or ''
    first = str(proto).split(',', 1)[0].strip().lower()
    return first == 'https'


def _build_set_cookie(value, *, max_age, secure):
    parts = [
        f'{SESSION_COOKIE_NAME}={value}',
        'HttpOnly',
        'SameSite=Strict',
        'Path=/',
        f'Max-Age={int(max_age)}',
    ]
    if secure:
        parts.append('Secure')
    return '; '.join(parts)


def _check_csrf(headers, *, host='', require_csrf_header=True, require_json=True):
    """Verify same-origin CSRF protections for state-changing browser endpoints."""
    sfs = (headers.get('Sec-Fetch-Site') or headers.get('sec-fetch-site') or '').strip().lower()
    if sfs and sfs not in ('same-origin', 'none'):
        return 'forbidden cross-site request'
    origin = (headers.get('Origin') or headers.get('origin') or '').strip()
    if origin:
        parsed = urlparse(origin)
        if parsed.scheme not in ('http', 'https') or not parsed.netloc:
            return 'invalid origin'
        if host and parsed.netloc.lower() != str(host).strip().lower():
            return 'origin mismatch'
    if require_csrf_header:
        csrf_hdr = (headers.get('X-Care-CSRF') or headers.get('x-care-csrf') or '').strip()
        if csrf_hdr != '1':
            return 'missing csrf header'
    if require_json:
        ctype = (headers.get('Content-Type') or headers.get('content-type') or '').strip().lower()
        if not ctype.startswith('application/json'):
            return 'json content-type required'
    return None


def _parse_multipart_raw(content_type, body_bytes):
    """Parse multipart/form-data using stdlib email.parser (used by WSGI fallback)."""
    header = f'Content-Type: {content_type}\r\nMIME-Version: 1.0\r\n\r\n'.encode('utf-8')
    msg = BytesParser(policy=email_policy).parsebytes(header + body_bytes)
    fields = {}
    files = {}
    if not msg.is_multipart():
        raise ValueError('expected multipart/form-data')
    for part in msg.iter_parts():
        name = part.get_param('name', header='content-disposition')
        filename = part.get_filename()
        payload = part.get_payload(decode=True) or b''
        if filename:
            files[name] = (filename, payload)
        elif name:
            fields[name] = payload.decode('utf-8', errors='replace')
    return fields, files


def _parse_byte_range(range_header, total):
    """Parse a single HTTP byte Range header into inclusive (start, end), or None."""
    if not range_header or not range_header.startswith('bytes=') or total <= 0:
        return None
    spec = range_header[6:].split(',', 1)[0].strip()
    if '-' not in spec:
        return None
    s_raw, e_raw = spec.split('-', 1)
    try:
        if s_raw == '':
            suffix = int(e_raw)
            if suffix <= 0:
                return None
            start = max(0, total - suffix)
            end = total - 1
        else:
            start = int(s_raw)
            end = min(total - 1, int(e_raw)) if e_raw else total - 1
        if 0 <= start <= end < total:
            return start, end
    except ValueError:
        return None
    return None


def create_app(db_path, media_dir, *, auth_token=None, robot_auth_token=None,
               external_mode=False, session_ttl_s=DEFAULT_SESSION_TTL_S,
               map_yaml=None, retention_days=7, status_stale_s=30.0, auto_purge_on_start=True):
    """Create the native Python Flask staff notification web app."""
    from flask import Flask, Response, jsonify, request, send_file

    store = StaffNotificationStore(
        db_path, media_dir, auth_token=auth_token, robot_auth_token=robot_auth_token,
        external_mode=external_mode, session_ttl_s=session_ttl_s,
        map_yaml=map_yaml, retention_days=retention_days, status_stale_s=status_stale_s,
    )
    if auto_purge_on_start:
        store.purge_expired()
    app = Flask(__name__)
    app.config['STAFF_STORE'] = store
    app.config['MAX_CONTENT_LENGTH'] = MAX_IMAGE_BYTES + MAX_AUDIO_BYTES + 2 * 1024 * 1024

    def _staff_auth_kind():
        cookie_val = _extract_cookie(request.headers.get('Cookie', ''))
        if cookie_val and store.verify_session_cookie(cookie_val):
            return 'cookie'
        if store.external_mode:
            return None
        tok = _extract_token(request.headers, request.args.get('token'))
        if store.check_auth(tok):
            return 'token'
        return None

    def require_staff_auth():
        kind = _staff_auth_kind()
        if kind is None:
            return None, (jsonify(accepted=False, error='unauthorized'), 401)
        return kind, None

    def require_robot_auth():
        tok = _extract_header_token(request.headers)
        if not store.check_robot_auth(tok):
            return jsonify(accepted=False, error='unauthorized'), 401
        return None

    def _cookie_secure():
        return store.external_mode or _is_https_request(request.headers, request.scheme)

    @app.after_request
    def _add_api_no_store(resp):
        if request.path.startswith('/api/') and request.path != '/api/health':
            resp.headers['Cache-Control'] = 'no-store'
            resp.headers['Pragma'] = 'no-cache'
        return resp

    @app.route('/', methods=['GET'])
    def index():
        return Response(SMARTPHONE_HTML, mimetype='text/html; charset=utf-8')

    @app.route('/manifest.webmanifest', methods=['GET'])
    def manifest():
        return Response(PWA_MANIFEST_JSON, mimetype='application/manifest+json; charset=utf-8')

    @app.route('/sw.js', methods=['GET'])
    def service_worker():
        resp = Response(PWA_SW_JS, mimetype='application/javascript; charset=utf-8')
        resp.headers['Cache-Control'] = 'no-cache'
        return resp

    @app.route('/icon-192.png', methods=['GET'])
    def icon_192():
        return Response(_make_pwa_icon_png(192), mimetype='image/png')

    @app.route('/icon-512.png', methods=['GET'])
    def icon_512():
        return Response(_make_pwa_icon_png(512), mimetype='image/png')

    @app.route('/api/health', methods=['GET'])
    def health():
        return jsonify(ok=True, backend='flask', retention_days=store.retention_days,
                       journal_mode=store.journal_mode, status_stale_s=store.status_stale_s)

    @app.route('/api/session', methods=['POST'])
    def create_session():
        csrf_err = _check_csrf(request.headers, host=request.host, require_csrf_header=True, require_json=True)
        if csrf_err:
            return jsonify(authenticated=False, error=csrf_err), 403
        data = request.get_json(silent=True)
        tok = data.get('token', '') if isinstance(data, dict) else ''
        if not store.check_auth(tok):
            return jsonify(authenticated=False, error='unauthorized'), 401
        cookie_val, max_age = store.create_session_cookie()
        resp = jsonify(authenticated=True, ttl_s=max_age)
        resp.headers['Set-Cookie'] = _build_set_cookie(cookie_val, max_age=max_age, secure=_cookie_secure())
        return resp, 200

    @app.route('/api/logout', methods=['POST'])
    def logout_session():
        csrf_err = _check_csrf(request.headers, host=request.host, require_csrf_header=True, require_json=True)
        if csrf_err:
            return jsonify(authenticated=False, error=csrf_err), 403
        cookie_val = _extract_cookie(request.headers.get('Cookie', ''))
        if cookie_val:
            store.revoke_session_cookie(cookie_val)
        resp = jsonify(authenticated=False)
        resp.headers['Set-Cookie'] = _build_set_cookie('', max_age=0, secure=_cookie_secure())
        return resp, 200

    @app.route('/api/notifications', methods=['POST'])
    def post_notification():
        err = require_robot_auth()
        if err is not None:
            return err
        try:
            meta_raw = request.form.get('metadata')
            if not meta_raw:
                return jsonify(accepted=False, error='missing metadata field'), 400
            meta = json.loads(meta_raw)
            img_file = request.files.get('staff_image')
            aud_file = request.files.get('audio')
            res = store.register_notification(
                meta,
                image_bytes=(img_file.read() if img_file else None),
                image_name=(img_file.filename if img_file else None),
                audio_bytes=(aud_file.read() if aud_file else None),
                audio_name=(aud_file.filename if aud_file else None),
            )
            return jsonify(res), (200 if res.get('deduplicated') else 201)
        except KeyError as exc:
            return jsonify(accepted=False, error=_sanitize_error(exc.args[0] if exc.args else exc)), 404
        except Exception as exc:
            return jsonify(accepted=False, error=_sanitize_error(exc)), 400

    @app.route('/api/notifications', methods=['GET'])
    def list_notifications():
        _, err = require_staff_auth()
        if err is not None:
            return err
        after_id = request.args.get('after_id', '0')
        return jsonify(notifications=store.list_notifications(after_id=int(after_id)))

    @app.route('/api/media/<filename>', methods=['GET'])
    def get_media(filename):
        _, err = require_staff_auth()
        if err is not None:
            return err
        path = store.get_media_path(filename)
        if path is None:
            return jsonify(error='not_found_or_invalid_path'), 404
        total = path.stat().st_size
        rng = _parse_byte_range(request.headers.get('Range', ''), total)
        if rng is not None:
            start, end = rng
            with path.open('rb') as fh:
                fh.seek(start)
                chunk = fh.read(end - start + 1)
            ctype = 'audio/wav' if path.suffix == '.wav' else ('image/png' if path.suffix == '.png' else 'image/jpeg')
            resp = Response(chunk, status=206, mimetype=ctype)
            resp.headers['Accept-Ranges'] = 'bytes'
            resp.headers['Content-Range'] = f'bytes {start}-{end}/{total}'
            resp.headers['Content-Length'] = str(len(chunk))
            return resp
        resp = send_file(str(path))
        resp.headers['Accept-Ranges'] = 'bytes'
        return resp

    @app.route('/api/map', methods=['GET'])
    def get_map_meta():
        _, err = require_staff_auth()
        if err is not None:
            return err
        if not store.map_meta:
            return jsonify(available=False)
        return jsonify(
            available=True,
            width=store.map_meta['width'],
            height=store.map_meta['height'],
            resolution=store.map_meta['resolution'],
            origin=store.map_meta['origin'],
        )

    @app.route('/api/map/image', methods=['GET'])
    def get_map_image():
        _, err = require_staff_auth()
        if err is not None:
            return err
        if not store.map_meta:
            return jsonify(error='map_not_configured'), 404
        return send_file(store.map_meta['image_path'])

    @app.route('/api/status', methods=['GET', 'POST'])
    def robot_status():
        if request.method == 'POST':
            err = require_robot_auth()
            if err is not None:
                return err
            data = request.get_json(silent=True) or {}
            return jsonify(store.update_status(data.get('phase', 'unknown'), data.get('detail', '')))
        _, err = require_staff_auth()
        if err is not None:
            return err
        return jsonify(store.get_status())

    @app.route('/api/resume', methods=['POST'])
    def post_resume():
        auth_kind, err = require_staff_auth()
        if err is not None:
            return err
        need_csrf_hdr = (auth_kind == 'cookie') or store.external_mode
        csrf_err = _check_csrf(
            request.headers, host=request.host,
            require_csrf_header=need_csrf_hdr, require_json=True,
        )
        if csrf_err:
            return jsonify(accepted=False, error=csrf_err), 403
        data = request.get_json(silent=True)
        if not isinstance(data, dict) or not data.get('operator'):
            return jsonify(accepted=False, error='operator is required'), 400
        try:
            rec = store.create_resume_request(
                encounter_id=data.get('encounter_id'),
                operator=data.get('operator'),
                note=data.get('note', ''),
            )
            return jsonify(accepted=True, **rec), 201
        except KeyError as exc:
            return jsonify(accepted=False, error=_sanitize_error(exc.args[0] if exc.args else exc)), 404
        except Exception as exc:
            return jsonify(accepted=False, error=_sanitize_error(exc)), 400

    @app.route('/api/resume/pending', methods=['GET'])
    def get_pending_resumes():
        err = require_robot_auth()
        if err is not None:
            return err
        return jsonify(requests=store.list_resume_requests(status='requested'))

    @app.route('/api/resume/<int:req_id>/ack', methods=['POST'])
    def ack_resume(req_id):
        err = require_robot_auth()
        if err is not None:
            return err
        data = request.get_json(silent=True) or {}
        try:
            rec = store.ack_resume_request(req_id, status=data.get('status', 'consumed'), note=data.get('note', ''))
            return jsonify(accepted=True, **rec), 200
        except KeyError as exc:
            return jsonify(accepted=False, error=_sanitize_error(exc.args[0] if exc.args else exc)), 404
        except Exception as exc:
            return jsonify(accepted=False, error=_sanitize_error(exc)), 400

    return app


def create_wsgi_app(db_path, media_dir, *, auth_token=None, robot_auth_token=None,
                    external_mode=False, session_ttl_s=DEFAULT_SESSION_TTL_S,
                    map_yaml=None, retention_days=7, status_stale_s=30.0, auto_purge_on_start=True):
    """Return Flask WSGI app if Flask is installed, else a zero-dependency stdlib WSGI equivalent."""
    try:
        return create_app(db_path, media_dir, auth_token=auth_token, robot_auth_token=robot_auth_token,
                          external_mode=external_mode, session_ttl_s=session_ttl_s,
                          map_yaml=map_yaml, retention_days=retention_days,
                          status_stale_s=status_stale_s, auto_purge_on_start=auto_purge_on_start)
    except ImportError:
        pass

    from urllib.parse import parse_qs

    store = StaffNotificationStore(
        db_path, media_dir, auth_token=auth_token, robot_auth_token=robot_auth_token,
        external_mode=external_mode, session_ttl_s=session_ttl_s,
        map_yaml=map_yaml, retention_days=retention_days, status_stale_s=status_stale_s,
    )
    if auto_purge_on_start:
        store.purge_expired()

    def _json_resp(start_response, status_line, obj, *, no_store=True, extra_headers=None):
        body = json.dumps(obj, ensure_ascii=False).encode('utf-8')
        hdrs = [
            ('Content-Type', 'application/json; charset=utf-8'),
            ('Content-Length', str(len(body))),
        ]
        if no_store:
            hdrs.append(('Cache-Control', 'no-store'))
            hdrs.append(('Pragma', 'no-cache'))
        if extra_headers:
            hdrs.extend(extra_headers)
        start_response(status_line, hdrs)
        return [body]

    def app(environ, start_response):
        method = environ.get('REQUEST_METHOD', 'GET').upper()
        path = environ.get('PATH_INFO', '/')
        qs = parse_qs(environ.get('QUERY_STRING', ''))
        headers = {
            'X-Care-Token': environ.get('HTTP_X_CARE_TOKEN', ''),
            'Authorization': environ.get('HTTP_AUTHORIZATION', ''),
            'Cookie': environ.get('HTTP_COOKIE', ''),
            'Origin': environ.get('HTTP_ORIGIN', ''),
            'Sec-Fetch-Site': environ.get('HTTP_SEC_FETCH_SITE', ''),
            'X-Care-CSRF': environ.get('HTTP_X_CARE_CSRF', ''),
            'X-Forwarded-Proto': environ.get('HTTP_X_FORWARDED_PROTO', ''),
            'Content-Type': environ.get('CONTENT_TYPE', ''),
        }
        host_hdr = environ.get('HTTP_HOST', '')
        scheme = environ.get('wsgi.url_scheme', 'http')
        q_tok = (qs.get('token') or [''])[0]
        cookie_secure = store.external_mode or _is_https_request(headers, scheme)

        def _staff_auth_kind():
            cookie_val = _extract_cookie(headers.get('Cookie', ''))
            if cookie_val and store.verify_session_cookie(cookie_val):
                return 'cookie'
            if store.external_mode:
                return None
            tok = _extract_token(headers, q_tok)
            if store.check_auth(tok):
                return 'token'
            return None

        def _is_robot_authed():
            return store.check_robot_auth(_extract_header_token(headers))

        if path == '/' and method == 'GET':
            body = SMARTPHONE_HTML.encode('utf-8')
            start_response('200 OK', [('Content-Type', 'text/html; charset=utf-8'),
                                      ('Content-Length', str(len(body)))])
            return [body]
        if path == '/manifest.webmanifest' and method == 'GET':
            body = PWA_MANIFEST_JSON.encode('utf-8')
            start_response('200 OK', [('Content-Type', 'application/manifest+json; charset=utf-8'),
                                      ('Content-Length', str(len(body)))])
            return [body]
        if path == '/sw.js' and method == 'GET':
            body = PWA_SW_JS.encode('utf-8')
            start_response('200 OK', [('Content-Type', 'application/javascript; charset=utf-8'),
                                      ('Cache-Control', 'no-cache'),
                                      ('Content-Length', str(len(body)))])
            return [body]
        if path in ('/icon-192.png', '/icon-512.png') and method == 'GET':
            body = _make_pwa_icon_png(192 if path.endswith('192.png') else 512)
            start_response('200 OK', [('Content-Type', 'image/png'),
                                      ('Content-Length', str(len(body)))])
            return [body]
        if path == '/api/health' and method == 'GET':
            return _json_resp(start_response, '200 OK', dict(
                ok=True, backend='wsgi_stdlib', retention_days=store.retention_days,
                journal_mode=store.journal_mode, status_stale_s=store.status_stale_s,
            ), no_store=False)

        length = int(environ.get('CONTENT_LENGTH') or '0')
        raw_body = environ['wsgi.input'].read(length) if length > 0 else b''

        if path == '/api/session' and method == 'POST':
            csrf_err = _check_csrf(headers, host=host_hdr, require_csrf_header=True, require_json=True)
            if csrf_err:
                return _json_resp(start_response, '403 Forbidden', dict(authenticated=False, error=csrf_err))
            try:
                data = json.loads(raw_body.decode('utf-8') or '{}')
            except Exception:
                data = {}
            tok = data.get('token', '') if isinstance(data, dict) else ''
            if not store.check_auth(tok):
                return _json_resp(start_response, '401 Unauthorized', dict(authenticated=False, error='unauthorized'))
            cookie_val, max_age = store.create_session_cookie()
            return _json_resp(
                start_response, '200 OK', dict(authenticated=True, ttl_s=max_age),
                extra_headers=[('Set-Cookie', _build_set_cookie(cookie_val, max_age=max_age, secure=cookie_secure))],
            )

        if path == '/api/logout' and method == 'POST':
            csrf_err = _check_csrf(headers, host=host_hdr, require_csrf_header=True, require_json=True)
            if csrf_err:
                return _json_resp(start_response, '403 Forbidden', dict(authenticated=False, error=csrf_err))
            cookie_val = _extract_cookie(headers.get('Cookie', ''))
            if cookie_val:
                store.revoke_session_cookie(cookie_val)
            return _json_resp(
                start_response, '200 OK', dict(authenticated=False),
                extra_headers=[('Set-Cookie', _build_set_cookie('', max_age=0, secure=cookie_secure))],
            )

        is_robot_route = (
            (path == '/api/notifications' and method == 'POST')
            or (path == '/api/status' and method == 'POST')
            or (path == '/api/resume/pending' and method == 'GET')
            or (path.startswith('/api/resume/') and path.endswith('/ack') and method == 'POST')
        )
        staff_auth_kind = None
        if is_robot_route:
            if not _is_robot_authed():
                return _json_resp(start_response, '401 Unauthorized', dict(accepted=False, error='unauthorized'))
        else:
            staff_auth_kind = _staff_auth_kind()
            if staff_auth_kind is None:
                return _json_resp(start_response, '401 Unauthorized', dict(accepted=False, error='unauthorized'))

        if path == '/api/notifications' and method == 'POST':
            try:
                ctype = environ.get('CONTENT_TYPE', '')
                fields, files = _parse_multipart_raw(ctype, raw_body)
                if 'metadata' not in fields:
                    return _json_resp(start_response, '400 Bad Request', dict(accepted=False, error='missing metadata'))
                meta = json.loads(fields['metadata'])
                img = files.get('staff_image')
                aud = files.get('audio')
                res = store.register_notification(
                    meta,
                    image_bytes=(img[1] if img else None),
                    image_name=(img[0] if img else None),
                    audio_bytes=(aud[1] if aud else None),
                    audio_name=(aud[0] if aud else None),
                )
                return _json_resp(start_response, '200 OK' if res.get('deduplicated') else '201 Created', res)
            except Exception as exc:
                return _json_resp(start_response, '400 Bad Request', dict(accepted=False, error=_sanitize_error(exc)))

        if path == '/api/notifications' and method == 'GET':
            after_id = int((qs.get('after_id') or ['0'])[0])
            return _json_resp(start_response, '200 OK', dict(notifications=store.list_notifications(after_id=after_id)))

        if path.startswith('/api/media/') and method == 'GET':
            fn = path[len('/api/media/'):]
            mp = store.get_media_path(fn)
            if mp is None:
                return _json_resp(start_response, '404 Not Found', dict(error='not_found_or_invalid_path'))
            data = mp.read_bytes()
            total = len(data)
            ctype = 'audio/wav' if mp.suffix == '.wav' else ('image/png' if mp.suffix == '.png' else 'image/jpeg')
            rng = _parse_byte_range(environ.get('HTTP_RANGE', ''), total)
            if rng is not None:
                start, end = rng
                chunk = data[start:end + 1]
                start_response('206 Partial Content', [
                    ('Content-Type', ctype),
                    ('Accept-Ranges', 'bytes'),
                    ('Content-Range', f'bytes {start}-{end}/{total}'),
                    ('Content-Length', str(len(chunk))),
                    ('Cache-Control', 'no-store'),
                    ('Pragma', 'no-cache'),
                ])
                return [chunk]
            start_response('200 OK', [
                ('Content-Type', ctype),
                ('Accept-Ranges', 'bytes'),
                ('Content-Length', str(total)),
                ('Cache-Control', 'no-store'),
                ('Pragma', 'no-cache'),
            ])
            return [data]

        if path == '/api/map' and method == 'GET':
            if not store.map_meta:
                return _json_resp(start_response, '200 OK', dict(available=False))
            return _json_resp(start_response, '200 OK', dict(
                available=True, width=store.map_meta['width'], height=store.map_meta['height'],
                resolution=store.map_meta['resolution'], origin=store.map_meta['origin'],
            ))

        if path == '/api/map/image' and method == 'GET':
            if not store.map_meta:
                return _json_resp(start_response, '404 Not Found', dict(error='map_not_configured'))
            data = Path(store.map_meta['image_path']).read_bytes()
            start_response('200 OK', [
                ('Content-Type', 'application/octet-stream'),
                ('Content-Length', str(len(data))),
                ('Cache-Control', 'no-store'),
                ('Pragma', 'no-cache'),
            ])
            return [data]

        if path == '/api/status':
            if method == 'POST':
                data = json.loads(raw_body.decode('utf-8') or '{}')
                return _json_resp(start_response, '200 OK', store.update_status(data.get('phase', 'unknown'), data.get('detail', '')))
            return _json_resp(start_response, '200 OK', store.get_status())

        if path == '/api/resume' and method == 'POST':
            need_csrf_hdr = (staff_auth_kind == 'cookie') or store.external_mode
            csrf_err = _check_csrf(
                headers, host=host_hdr,
                require_csrf_header=need_csrf_hdr, require_json=True,
            )
            if csrf_err:
                return _json_resp(start_response, '403 Forbidden', dict(accepted=False, error=csrf_err))
            try:
                data = json.loads(raw_body.decode('utf-8') or '{}')
            except Exception:
                return _json_resp(start_response, '400 Bad Request', dict(accepted=False, error='invalid json'))
            if not isinstance(data, dict) or not data.get('operator'):
                return _json_resp(start_response, '400 Bad Request', dict(accepted=False, error='operator is required'))
            try:
                rec = store.create_resume_request(
                    encounter_id=data.get('encounter_id'), operator=data.get('operator'), note=data.get('note', ''),
                )
            except KeyError as exc:
                return _json_resp(start_response, '404 Not Found', dict(accepted=False, error=_sanitize_error(exc.args[0] if exc.args else exc)))
            except Exception as exc:
                return _json_resp(start_response, '400 Bad Request', dict(accepted=False, error=_sanitize_error(exc)))
            return _json_resp(start_response, '201 Created', dict(accepted=True, **rec))

        if path == '/api/resume/pending' and method == 'GET':
            return _json_resp(start_response, '200 OK', dict(requests=store.list_resume_requests(status='requested')))

        if path.startswith('/api/resume/') and path.endswith('/ack') and method == 'POST':
            parts = path.strip('/').split('/')
            if len(parts) == 4 and parts[2].isdigit():
                try:
                    data = json.loads(raw_body.decode('utf-8') or '{}')
                    rec = store.ack_resume_request(int(parts[2]), status=data.get('status', 'consumed'), note=data.get('note', ''))
                    return _json_resp(start_response, '200 OK', dict(accepted=True, **rec))
                except KeyError as exc:
                    return _json_resp(start_response, '404 Not Found', dict(accepted=False, error=_sanitize_error(exc.args[0] if exc.args else exc)))
                except Exception as exc:
                    return _json_resp(start_response, '400 Bad Request', dict(accepted=False, error=_sanitize_error(exc)))

        return _json_resp(start_response, '404 Not Found', dict(error='not_found'))

    app.staff_store = store
    return app


_KNOWN_HTTP_METHODS = frozenset({'GET', 'POST', 'HEAD', 'OPTIONS', 'PUT', 'DELETE', 'PATCH'})
_KNOWN_ACCESS_LOG_PATHS = frozenset({
    '/',
    '/manifest.webmanifest',
    '/sw.js',
    '/icon-192.png',
    '/icon-512.png',
    '/api/health',
    '/api/session',
    '/api/logout',
    '/api/notifications',
    '/api/map',
    '/api/map/image',
    '/api/status',
    '/api/resume',
    '/api/resume/pending',
})
_RESUME_ACK_PATH_RE = re.compile(r'^/api/resume/\d+/ack$')


def _sanitize_access_log_path(raw_path):
    """Drop query/fragment completely and allowlist only known safe paths."""
    path = str(raw_path or '').split('?', 1)[0].split('#', 1)[0]
    if path in _KNOWN_ACCESS_LOG_PATHS:
        return path
    if path.startswith('/api/media/'):
        return '/api/media/<redacted>'
    if _RESUME_ACK_PATH_RE.fullmatch(path):
        return '/api/resume/<id>/ack'
    return '<other>'


def _sanitize_log_token(val, default='-'):
    raw = val.value if hasattr(val, 'value') else val
    text = str(raw) if raw is not None else ''
    return text if text.isdigit() else default


class SanitizedWSGIRequestHandler(WSGIRequestHandler):
    """WSGI request handler that logs only timestamp, method, allowlisted path, and status without secrets."""

    def _write_log_line(self, text):
        stream = getattr(self, 'log_stream', None)
        if stream is None:
            stream = sys.stderr
        if stream is not None:
            ts = self.log_date_time_string()
            stream.write(f'[{ts}] {text}\n')
            flush = getattr(stream, 'flush', None)
            if callable(flush):
                flush()

    def log_request(self, code='-', size='-'):
        cmd = getattr(self, 'command', None)
        method = cmd if cmd in _KNOWN_HTTP_METHODS else 'INVALID'
        safe_path = _sanitize_access_log_path(getattr(self, 'path', ''))
        safe_code = _sanitize_log_token(code)
        safe_size = _sanitize_log_token(size)
        self._write_log_line(f'"{method} {safe_path}" {safe_code} {safe_size}')

    def log_error(self, format, *args):
        safe_code = _sanitize_log_token(args[0]) if args else '-'
        self._write_log_line(f'http_error code={safe_code}')

    def log_message(self, format, *args):
        self._write_log_line('http_event')


class ThreadingWSGIServer(ThreadingMixIn, WSGIServer):
    daemon_threads = True
    allow_reuse_address = True


def create_threaded_wsgi_server(app, *, host='127.0.0.1', port=8080, handler_class=SanitizedWSGIRequestHandler):
    """Create a multi-threaded stdlib WSGI server suitable for local/LAN experiments without Flask dev server."""
    srv = ThreadingWSGIServer((host, int(port)), handler_class)
    srv.set_app(app)
    return srv


def _get_store_from_app(app):
    if hasattr(app, 'config') and isinstance(app.config, dict) and 'STAFF_STORE' in app.config:
        return app.config['STAFF_STORE']
    return getattr(app, 'staff_store', None)


def serve_wsgi(app, *, host='127.0.0.1', port=8080, threads=8, server_backend='auto',
               purge_interval_s=3600.0):
    """Serve the staff notification WSGI app via Waitress (preferred), threaded WSGI, or Flask dev server."""
    store = _get_store_from_app(app)
    if store is not None and purge_interval_s and float(purge_interval_s) > 0:
        store.start_purge_scheduler(interval_s=float(purge_interval_s))
    try:
        if server_backend == 'flask_dev':
            if not hasattr(app, 'run'):
                raise RuntimeError('flask_dev backend requires Flask app')
            app.run(host=host, port=int(port), threaded=True)
            return 'flask_dev'
        if server_backend in ('auto', 'waitress'):
            try:
                import waitress  # type: ignore
                waitress.serve(app, host=host, port=int(port), threads=max(2, int(threads)))
                return 'waitress'
            except ImportError:
                if server_backend == 'waitress':
                    raise RuntimeError(
                        'waitress is not installed; install into a dedicated venv (pip install waitress) '
                        'or run with --server wsgi_threaded'
                    )
        srv = create_threaded_wsgi_server(app, host=host, port=int(port))

        def _handle_sig(_signum, _frame):
            threading.Thread(target=srv.shutdown, daemon=True).start()

        prev_int = signal.getsignal(signal.SIGINT)
        prev_term = signal.getsignal(signal.SIGTERM)
        if threading.current_thread() is threading.main_thread():
            signal.signal(signal.SIGINT, _handle_sig)
            signal.signal(signal.SIGTERM, _handle_sig)
        try:
            srv.serve_forever()
        finally:
            srv.server_close()
            if threading.current_thread() is threading.main_thread():
                signal.signal(signal.SIGINT, prev_int)
                signal.signal(signal.SIGTERM, prev_term)
        return 'wsgi_threaded'
    finally:
        if store is not None:
            store.stop_purge_scheduler()


def main():
    parser = argparse.ArgumentParser(description='ココ介護 職員向け通知Webサーバー (WSGI + SQLite WAL)')
    parser.add_argument('--host', default='127.0.0.1', help='Bind host (default 127.0.0.1; set LAN IP for smartphone)')
    parser.add_argument('--port', type=int, default=8080, help='Listen port')
    parser.add_argument('--db', type=Path, default=Path.home() / '.local/share/care-corridor/staff_notify.db')
    parser.add_argument('--media-dir', type=Path, default=Path.home() / '.local/share/care-corridor/staff_media')
    parser.add_argument('--map-yaml', type=Path, default=None, help='Optional ROS map YAML for map coordinate overlay')
    parser.add_argument('--retention-days', type=int, default=7, help='Retention period in days (default 7)')
    parser.add_argument('--status-stale-s', type=float, default=30.0, help='Seconds before robot status is marked stale')
    parser.add_argument('--purge-interval-s', type=float, default=3600.0, help='Periodic purge interval in seconds (0=off)')
    parser.add_argument('--threads', type=int, default=8, help='WSGI worker threads (for waitress)')
    parser.add_argument('--server', choices=('auto', 'waitress', 'wsgi_threaded', 'flask_dev'), default='auto',
                        help='Server backend (auto=waitress if installed else threaded WSGI; flask_dev=local demo)')
    parser.add_argument('--external-mode', action='store_true',
                        help='Strict external exposure mode (requires distinct >=32-char CARE_NOTIFY_TOKEN & CARE_ROBOT_TOKEN, Secure Cookie, disables ?token=)')
    parser.add_argument('--session-ttl-s', type=int, default=DEFAULT_SESSION_TTL_S,
                        help=f'Staff session cookie TTL in seconds (default {DEFAULT_SESSION_TTL_S} = 7 days)')
    args = parser.parse_args()
    external_mode = bool(args.external_mode) or (
        os.environ.get('CARE_EXTERNAL_MODE', '').strip().lower() in ('1', 'true', 'yes')
    )
    token = os.environ.get('CARE_NOTIFY_TOKEN', '').strip()
    robot_token = os.environ.get('CARE_ROBOT_TOKEN', '').strip() or None
    if not token:
        raise SystemExit('ERROR: Set CARE_NOTIFY_TOKEN environment variable before starting server.')
    try:
        if args.server == 'flask_dev':
            app = create_app(
                args.db, args.media_dir, auth_token=token, robot_auth_token=robot_token,
                external_mode=external_mode, session_ttl_s=args.session_ttl_s,
                map_yaml=args.map_yaml, retention_days=args.retention_days,
                status_stale_s=args.status_stale_s,
            )
        else:
            app = create_wsgi_app(
                args.db, args.media_dir, auth_token=token, robot_auth_token=robot_token,
                external_mode=external_mode, session_ttl_s=args.session_ttl_s,
                map_yaml=args.map_yaml, retention_days=args.retention_days,
                status_stale_s=args.status_stale_s,
            )
    except ValueError as exc:
        raise SystemExit(f'ERROR: {exc}')
    serve_wsgi(
        app, host=args.host, port=args.port, threads=args.threads,
        server_backend=args.server, purge_interval_s=args.purge_interval_s,
    )


if __name__ == '__main__':
    main()
