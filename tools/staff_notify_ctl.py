#!/usr/bin/env python3
"""Lifecycle controller for ココ介護 staff notification server + userspace Tailscale Funnel.

- Runs entirely in user space (no sudo, no apt, no systemd, no OS network/DNS/route changes).
- Separates credentials: staff_server receives CARE_NOTIFY_TOKEN + CARE_ROBOT_TOKEN;
  the thesis app / robot child receives ONLY CARE_ROBOT_TOKEN + CARE_NOTIFY_URL + CARE_EXTERNAL_MODE=1
  (CARE_NOTIFY_TOKEN is explicitly stripped from the app environment).
- Tracks owned PIDs with /proc/<pid>/stat starttime + cmdline to prevent killing foreign or
  PID-reused processes, and preserves stack_pids.json on stop failure for safe recovery.
- Never modifies or deletes SQLite DB, media files, Tailscale state, or driving safety gates.
"""
import argparse
from dataclasses import dataclass
import fcntl
import hmac
import http.client
import json
import os
from pathlib import Path
import signal
import socket
import stat
import subprocess
import sys
import time
from urllib.parse import quote, urlparse

REPO_ROOT = Path(__file__).resolve().parents[1]
DEFAULT_HOST = '127.0.0.1'
DEFAULT_PORT = 8080
MIN_TOKEN_LEN = 32


class StackError(RuntimeError):
    """Explicit user-facing lifecycle error (never contains raw auth tokens)."""


@dataclass
class StackConfig:
    host: str = DEFAULT_HOST
    port: int = DEFAULT_PORT
    data_dir: Path = None
    token_file: Path = None
    tailscale_dir: Path = None
    db_path: Path = None
    media_dir: Path = None
    run_dir: Path = None
    log_dir: Path = None
    repo_root: Path = None
    python_exe: str = None
    health_timeout_s: float = 15.0
    tailscale_timeout_s: float = 20.0
    stop_timeout_s: float = 5.0
    funnel_https_port: int = 443

    def __post_init__(self):
        home = Path.home()
        if self.data_dir is None:
            self.data_dir = home / '.local/share/care-corridor'
        self.data_dir = Path(self.data_dir)
        if self.token_file is None:
            self.token_file = home / '.config/care-corridor/notify_tokens.env'
        self.token_file = Path(self.token_file)
        if self.tailscale_dir is None:
            self.tailscale_dir = self.data_dir / 'tailscale'
        self.tailscale_dir = Path(self.tailscale_dir)
        if self.db_path is None:
            self.db_path = self.data_dir / 'staff_notify.db'
        self.db_path = Path(self.db_path)
        if self.media_dir is None:
            self.media_dir = self.data_dir / 'staff_media'
        self.media_dir = Path(self.media_dir)
        if self.run_dir is None:
            self.run_dir = self.data_dir / 'run'
        self.run_dir = Path(self.run_dir)
        if self.log_dir is None:
            self.log_dir = self.data_dir / 'logs'
        self.log_dir = Path(self.log_dir)
        if self.repo_root is None:
            self.repo_root = REPO_ROOT
        self.repo_root = Path(self.repo_root)
        if not self.python_exe:
            self.python_exe = sys.executable

    @property
    def lock_file(self):
        return self.run_dir / 'stack.lock'

    @property
    def ledger_file(self):
        return self.run_dir / 'stack_pids.json'

    @property
    def tailscaled_bin(self):
        return self.tailscale_dir / 'bin/tailscaled'

    @property
    def tailscale_bin(self):
        return self.tailscale_dir / 'bin/tailscale'

    @property
    def tailscale_state_dir(self):
        return self.tailscale_dir / 'state'

    @property
    def tailscale_sock(self):
        return self.tailscale_dir / 'run/tailscaled.sock'

    @property
    def notify_url(self):
        return f'http://{self.host}:{int(self.port)}/api/notifications'

    @property
    def funnel_target(self):
        return f'http://{self.host}:{int(self.port)}'


def _parse_env_file(path):
    """Parse KEY=VALUE lines from a 0600-protected file without exposing values in errors."""
    p = Path(path)
    if not p.exists():
        raise StackError(f'認証設定ファイルが見つかりません: {p}')
    st = p.lstat()
    if stat.S_ISLNK(st.st_mode) or not stat.S_ISREG(st.st_mode):
        raise StackError(f'認証設定ファイルが通常ファイルではありません: {p}')
    if st.st_mode & 0o077:
        raise StackError(
            f'認証設定ファイルの権限が広すぎます（chmod 600 が必要です）: {p}'
        )
    out = {}
    for raw in p.read_text(encoding='utf-8').splitlines():
        line = raw.strip()
        if not line or line.startswith('#'):
            continue
        if line.startswith('export '):
            line = line[7:].strip()
        if '=' not in line:
            continue
        k, v = line.split('=', 1)
        k = k.strip()
        v = v.strip()
        if len(v) >= 2 and ((v[0] == v[-1] == '"') or (v[0] == v[-1] == "'")):
            v = v[1:-1]
        if k in ('CARE_NOTIFY_TOKEN', 'CARE_ROBOT_TOKEN'):
            out[k] = v.strip()
    return out


def load_and_validate_tokens(cfg, *, environ=None):
    """Load CARE_NOTIFY_TOKEN and CARE_ROBOT_TOKEN and enforce external-mode contract."""
    env = os.environ if environ is None else environ
    staff_tok = str(env.get('CARE_NOTIFY_TOKEN', '')).strip()
    robot_tok = str(env.get('CARE_ROBOT_TOKEN', '')).strip()
    if not staff_tok or not robot_tok:
        file_vals = _parse_env_file(cfg.token_file)
        if not staff_tok:
            staff_tok = file_vals.get('CARE_NOTIFY_TOKEN', '')
        if not robot_tok:
            robot_tok = file_vals.get('CARE_ROBOT_TOKEN', '')
    if not staff_tok or len(staff_tok) < MIN_TOKEN_LEN:
        raise StackError(
            f'CARE_NOTIFY_TOKEN が未設定または {MIN_TOKEN_LEN} 文字未満のため公開を中止しました。'
        )
    if not robot_tok or len(robot_tok) < MIN_TOKEN_LEN:
        raise StackError(
            f'CARE_ROBOT_TOKEN が未設定または {MIN_TOKEN_LEN} 文字未満のため公開を中止しました。'
        )
    if hmac.compare_digest(staff_tok, robot_tok):
        raise StackError(
            'CARE_NOTIFY_TOKEN と CARE_ROBOT_TOKEN が同一のため公開を中止しました（別々の値を設定してください）。'
        )
    return staff_tok, robot_tok


def read_proc_identity(pid):
    """Return {'pid': int, 'starttime': int, 'cmdline': list[str]} from /proc, or None if not running."""
    try:
        pid = int(pid)
        if pid <= 0:
            return None
        stat_txt = Path(f'/proc/{pid}/stat').read_text(encoding='utf-8', errors='replace')
        rparen = stat_txt.rfind(')')
        if rparen < 0:
            return None
        fields = stat_txt[rparen + 2:].split()
        # Field 22 in /proc/<pid>/stat is starttime -> index 19 after ') '
        if len(fields) <= 19:
            return None
        starttime = int(fields[19])
        raw_cmd = Path(f'/proc/{pid}/cmdline').read_bytes()
        cmdline = [c.decode('utf-8', errors='replace') for c in raw_cmd.split(b'\x00') if c]
        return {'pid': pid, 'starttime': starttime, 'cmdline': cmdline}
    except (OSError, ValueError):
        return None


def is_owned_process(entry):
    """Verify PID is alive and matches recorded starttime and expected command-line tokens."""
    if not isinstance(entry, dict) or not entry.get('started_by_us'):
        return False
    pid = entry.get('pid')
    rec_start = entry.get('starttime')
    if not pid or rec_start is None:
        return False
    cur = read_proc_identity(pid)
    if cur is None:
        return False
    if cur['starttime'] != int(rec_start):
        return False
    expected = entry.get('cmdline_tokens') or []
    joined = ' '.join(cur['cmdline'])
    return all(tok in joined for tok in expected)


def _write_ledger(cfg, ledger):
    cfg.run_dir.mkdir(mode=0o700, parents=True, exist_ok=True)
    tmp = cfg.run_dir / '.stack_pids.json.tmp'
    data = json.dumps(ledger, ensure_ascii=False, indent=2) + '\n'
    fd = os.open(str(tmp), os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
    try:
        os.write(fd, data.encode('utf-8'))
    finally:
        os.close(fd)
    os.replace(tmp, cfg.ledger_file)


def _read_ledger(cfg):
    if not cfg.ledger_file.exists():
        return None
    try:
        return json.loads(cfg.ledger_file.read_text(encoding='utf-8'))
    except Exception as exc:
        raise StackError(f'管理台帳の読み込みに失敗しました（手動確認が必要です）: {cfg.ledger_file} ({exc})')


def _remove_ledger(cfg):
    try:
        cfg.ledger_file.unlink()
    except FileNotFoundError:
        pass


def _is_port_available(host, port):
    s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    try:
        s.bind((host, int(port)))
        return True
    except OSError:
        return False
    finally:
        s.close()


def _http_request(host, port, method, path, *, headers=None, body=None, timeout=2.0):
    conn = http.client.HTTPConnection(host, int(port), timeout=timeout)
    try:
        conn.request(method, path, body=body, headers=headers or {})
        resp = conn.getresponse()
        return resp.status, resp.read()
    finally:
        conn.close()


def _wait_for_health_and_self_check(cfg, proc, staff_tok, robot_tok):
    deadline = time.monotonic() + float(cfg.health_timeout_s)
    healthy = False
    while time.monotonic() < deadline:
        if proc.poll() is not None:
            raise StackError(
                f'通知サーバーが起動直後に終了しました（終了コード: {proc.returncode}）。ログ: {cfg.log_dir / "staff_server.log"}'
            )
        try:
            st, body = _http_request(cfg.host, cfg.port, 'GET', '/api/health', timeout=1.0)
            if st == 200 and b'"ok"' in body:
                healthy = True
                break
        except OSError:
            pass
        time.sleep(0.15)
    if not healthy:
        raise StackError(
            f'通知サーバーのヘルスチェックがタイムアウトしました（{cfg.host}:{cfg.port}）。ログ: {cfg.log_dir / "staff_server.log"}'
        )

    # Pre-exposure authentication contract self-check (v18.1.1 Cookie-only external mode)
    checks = [
        ('未認証GET /api/notifications', 'GET', '/api/notifications', {}, None),
        ('ロボットトークンGET /api/notifications', 'GET', '/api/notifications', {'X-Care-Token': robot_tok}, None),
        ('職員トークン直接ヘッダーGET /api/notifications', 'GET', '/api/notifications', {'X-Care-Token': staff_tok}, None),
        ('職員トークンPOST /api/status', 'POST', '/api/status',
         {'X-Care-Token': staff_tok, 'Content-Type': 'application/json'}, b'{"phase":"check"}'),
    ]
    for label, method, path, hdrs, body in checks:
        try:
            st, _ = _http_request(cfg.host, cfg.port, method, path, headers=hdrs, body=body, timeout=2.0)
        except OSError as exc:
            raise StackError(f'公開前認証セルフチェック通信失敗（{label}）: {exc}')
        if st != 401:
            raise StackError(
                f'公開前認証契約チェック不合格（{label}: 期待401 / 実際{st}）。外部公開を中止しました。'
            )


def _run_tailscale_cmd(cfg, args, *, timeout=10.0):
    cmd = [str(cfg.tailscale_bin), f'--socket={cfg.tailscale_sock}', *args]
    return subprocess.run(cmd, capture_output=True, text=True, timeout=timeout)


def _parse_funnel_targets(status_json_text):
    """Extract active Funnel/Serve proxy targets from `tailscale funnel status --json`."""
    txt = (status_json_text or '').strip()
    if not txt or txt == '{}':
        return set(), False
    try:
        data = json.loads(txt)
    except Exception:
        return set(), True
    if not isinstance(data, dict):
        return set(), False
    targets = set()
    has_any = False
    allow_funnel = data.get('AllowFunnel') or {}
    if isinstance(allow_funnel, dict) and any(bool(v) for v in allow_funnel.values()):
        has_any = True
    web = data.get('Web') or {}
    if isinstance(web, dict):
        for _hostport, web_cfg in web.items():
            handlers = (web_cfg or {}).get('Handlers') if isinstance(web_cfg, dict) else None
            if isinstance(handlers, dict) and handlers:
                has_any = True
                for _path, h in handlers.items():
                    if isinstance(h, dict) and h.get('Proxy'):
                        targets.add(str(h['Proxy']).rstrip('/'))
    tcp = data.get('TCP') or {}
    if isinstance(tcp, dict) and tcp:
        has_any = True
    return targets, has_any


def _find_matching_tailscaled_proc(cfg):
    """Verify an existing tailscaled listening on cfg.tailscale_sock uses userspace-networking & isolated state."""
    bin_str = str(cfg.tailscaled_bin)
    sock_str = str(cfg.tailscale_sock)
    state_str = str(cfg.tailscale_state_dir)
    for entry in Path('/proc').iterdir():
        if not entry.name.isdigit():
            continue
        ident = read_proc_identity(int(entry.name))
        if not ident or not ident['cmdline']:
            continue
        joined = ' '.join(ident['cmdline'])
        if (
            (bin_str in joined or 'tailscaled' in ident['cmdline'][0])
            and sock_str in joined
            and '--tun=userspace-networking' in joined
            and state_str in joined
        ):
            return ident
    return None


def _verify_tailscale_prefs(cfg):
    """Confirm --accept-dns=false (CorpDNS=false) and --accept-routes=false (RouteAll=false)."""
    res = _run_tailscale_cmd(cfg, ['debug', 'prefs'], timeout=5.0)
    if res.returncode != 0:
        raise StackError(
            'Tailscale設定（--accept-dns=false / --accept-routes=false）を確認できませんでした。無断変更せず中止します。'
        )
    try:
        prefs = json.loads(res.stdout)
    except Exception:
        raise StackError('Tailscale設定JSONの解析に失敗しました。無断変更せず中止します。')
    if prefs.get('CorpDNS') is not False or prefs.get('RouteAll') is not False:
        raise StackError(
            '既存Tailscaleが --accept-dns=false / --accept-routes=false 条件を満たさないため中止しました。'
        )


def _terminate_owned_process(entry, *, first_sig, timeout_s):
    """Safely terminate an owned process only if PID + starttime + cmdline still match."""
    if not entry or not entry.get('started_by_us'):
        return True, None
    pid = entry.get('pid')
    if not pid:
        return True, None
    cur = read_proc_identity(pid)
    if cur is None:
        return True, None
    if not is_owned_process(entry):
        return True, f'PID {pid} は別プロセスへ再利用または不一致のため停止対象から除外しました。'
    sigs = [first_sig, signal.SIGTERM] if first_sig != signal.SIGTERM else [signal.SIGTERM]
    for sig in sigs:
        if not is_owned_process(entry):
            return True, None
        try:
            os.kill(int(pid), sig)
        except ProcessLookupError:
            return True, None
        except OSError as exc:
            return False, f'PID {pid} へのシグナル送信に失敗しました: {exc}'
        deadline = time.monotonic() + float(timeout_s)
        while time.monotonic() < deadline:
            if not is_owned_process(entry):
                return True, None
            time.sleep(0.1)
    if is_owned_process(entry):
        return False, f'PID {pid} が終了待機時間（{timeout_s}s）内に停止しませんでした。'
    return True, None


def _stop_owned_resources(cfg, ledger):
    """Stop ONLY resources owned by this controller in reverse order; keep ledger entries on failure."""
    errors = []
    notes = []
    remaining = json.loads(json.dumps(ledger))

    # 1. Funnel (only if started by us AND active target matches our recorded target)
    funnel = remaining.get('funnel') or {}
    if funnel.get('started_by_us'):
        expected_target = str(funnel.get('target', '')).rstrip('/')
        https_port = int(funnel.get('https_port', cfg.funnel_https_port))
        if not cfg.tailscale_bin.exists():
            errors.append(f'Funnel停止失敗: tailscaleバイナリが見つかりません ({cfg.tailscale_bin})')
        else:
            st_res = _run_tailscale_cmd(cfg, ['funnel', 'status', '--json'], timeout=5.0)
            if st_res.returncode != 0:
                errors.append(f'Funnel状態確認に失敗したため台帳を保持します: {st_res.stderr.strip()}')
            else:
                targets, has_any = _parse_funnel_targets(st_res.stdout)
                if not has_any:
                    remaining['funnel']['started_by_us'] = False
                elif targets == {expected_target}:
                    off_res = _run_tailscale_cmd(cfg, ['funnel', f'--https={https_port}', 'off'], timeout=8.0)
                    if off_res.returncode != 0:
                        errors.append(f'Funnel停止コマンド失敗: {off_res.stderr.strip()}')
                    else:
                        chk = _run_tailscale_cmd(cfg, ['funnel', 'status', '--json'], timeout=5.0)
                        t2, any2 = _parse_funnel_targets(chk.stdout if chk.returncode == 0 else '{}')
                        if any2 and expected_target in t2:
                            errors.append('Funnel停止後も公開設定が残存しています。')
                        else:
                            remaining['funnel']['started_by_us'] = False
                else:
                    errors.append(
                        f'Funnel設定が起動時（{expected_target}）から変更されているため他者設定保護のため停止しませんでした（現在: {sorted(targets)}）。'
                    )

    # 2. staff_server (SIGINT -> SIGTERM)
    srv = remaining.get('staff_server') or {}
    if srv.get('started_by_us'):
        ok, msg = _terminate_owned_process(srv, first_sig=signal.SIGINT, timeout_s=cfg.stop_timeout_s)
        if ok:
            remaining['staff_server']['started_by_us'] = False
            if msg:
                notes.append(msg)
        else:
            errors.append(f'通知サーバー停止失敗: {msg}')

    # 3. tailscaled (only if started by us)
    ts = remaining.get('tailscaled') or {}
    if ts.get('started_by_us'):
        ok, msg = _terminate_owned_process(ts, first_sig=signal.SIGTERM, timeout_s=cfg.stop_timeout_s)
        if ok:
            remaining['tailscaled']['started_by_us'] = False
            if msg:
                notes.append(msg)
        else:
            errors.append(f'tailscaled停止失敗: {msg}')

    if errors:
        remaining['last_stop_errors'] = errors
        _write_ledger(cfg, remaining)
        return False, errors, notes
    _remove_ledger(cfg)
    return True, [], notes


def _acquire_lock(cfg):
    cfg.run_dir.mkdir(mode=0o700, parents=True, exist_ok=True)
    fh = cfg.lock_file.open('a+')
    try:
        fcntl.flock(fh.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        fh.close()
        raise StackError('別の起動/終了処理が実行中です（二重起動を防止しました）。')
    return fh


def start_stack(cfg, *, environ=None):
    """Start staff_server + userspace tailscaled + Funnel with fail-fast validation and rollback."""
    lock_fh = _acquire_lock(cfg)
    try:
        # Check existing ledger (double-start prevention & post-SIGKILL recovery)
        prev = _read_ledger(cfg)
        if prev is not None:
            if is_owned_process(prev.get('staff_server')):
                raise StackError(
                    f'通知サーバーはすでに起動中です（PID={prev["staff_server"]["pid"]}, port={prev.get("port")}）。'
                )
            ok, errs, _notes = _stop_owned_resources(cfg, prev)
            if not ok:
                raise StackError(
                    '前回の残存リソースを安全に復旧できませんでした: ' + ' / '.join(errs)
                )

        # Pre-flight validation (before starting any process)
        staff_tok, robot_tok = load_and_validate_tokens(cfg, environ=environ)
        for label, bpath in [('tailscaled', cfg.tailscaled_bin), ('tailscale', cfg.tailscale_bin)]:
            if not bpath.is_file() or not os.access(str(bpath), os.X_OK):
                raise StackError(f'{label} バイナリが見つからないか実行権限がありません: {bpath}')
        if not _is_port_available(cfg.host, cfg.port):
            raise StackError(
                f'ローカルポート {cfg.host}:{cfg.port} は別プロセスが使用中のため起動を中止しました。'
            )

        cfg.log_dir.mkdir(mode=0o700, parents=True, exist_ok=True)
        cfg.media_dir.mkdir(mode=0o700, parents=True, exist_ok=True)
        cfg.db_path.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
        cfg.tailscale_state_dir.mkdir(mode=0o700, parents=True, exist_ok=True)
        cfg.tailscale_sock.parent.mkdir(mode=0o700, parents=True, exist_ok=True)

        ledger = {
            'host': cfg.host,
            'port': int(cfg.port),
            'notify_url': cfg.notify_url,
            'staff_server': {'started_by_us': False},
            'tailscaled': {'started_by_us': False},
            'funnel': {'started_by_us': False, 'target': cfg.funnel_target, 'https_port': int(cfg.funnel_https_port)},
            'started_at_s': time.time(),
        }

        try:
            # 1. Start staff_server in external_mode
            srv_env = dict(os.environ if environ is None else environ)
            srv_env['CARE_NOTIFY_TOKEN'] = staff_tok
            srv_env['CARE_ROBOT_TOKEN'] = robot_tok
            srv_env['CARE_EXTERNAL_MODE'] = '1'
            prev_pp = srv_env.get('PYTHONPATH', '')
            srv_env['PYTHONPATH'] = f'{cfg.repo_root}{os.pathsep}{prev_pp}' if prev_pp else str(cfg.repo_root)
            srv_cmd = [
                cfg.python_exe, '-m', 'corridor.staff_server',
                '--host', cfg.host,
                '--port', str(int(cfg.port)),
                '--db', str(cfg.db_path),
                '--media-dir', str(cfg.media_dir),
                '--external-mode',
                '--server', 'auto',
            ]
            srv_log_fh = (cfg.log_dir / 'staff_server.log').open('a', encoding='utf-8')
            try:
                srv_proc = subprocess.Popen(
                    srv_cmd, env=srv_env, stdout=srv_log_fh, stderr=subprocess.STDOUT,
                    stdin=subprocess.DEVNULL, start_new_session=True, close_fds=True,
                )
            finally:
                srv_log_fh.close()

            srv_ident = read_proc_identity(srv_proc.pid) or {'starttime': 0}
            ledger['staff_server'] = {
                'started_by_us': True,
                'pid': srv_proc.pid,
                'starttime': srv_ident['starttime'],
                'cmdline_tokens': ['corridor.staff_server', str(int(cfg.port))],
            }
            _write_ledger(cfg, ledger)

            # 2. Health check + pre-exposure auth contract self-check
            _wait_for_health_and_self_check(cfg, srv_proc, staff_tok, robot_tok)

            # 3. Prepare userspace tailscaled
            st_probe = _run_tailscale_cmd(cfg, ['status', '--json'], timeout=3.0)
            if st_probe.returncode == 0:
                existing_ts = _find_matching_tailscaled_proc(cfg)
                if existing_ts is None:
                    raise StackError(
                        '既存のtailscaledが専用ソケット・userspace-networking・専用state条件を満たさないため中止しました。'
                    )
                _verify_tailscale_prefs(cfg)
                ledger['tailscaled'] = {'started_by_us': False, 'reused_pid': existing_ts['pid']}
                _write_ledger(cfg, ledger)
            else:
                ts_cmd = [
                    str(cfg.tailscaled_bin),
                    '--tun=userspace-networking',
                    f'--statedir={cfg.tailscale_state_dir}',
                    f'--socket={cfg.tailscale_sock}',
                ]
                ts_log_fh = (cfg.log_dir / 'tailscaled.log').open('a', encoding='utf-8')
                try:
                    ts_proc = subprocess.Popen(
                        ts_cmd, stdout=ts_log_fh, stderr=subprocess.STDOUT,
                        stdin=subprocess.DEVNULL, start_new_session=True, close_fds=True,
                    )
                finally:
                    ts_log_fh.close()
                ts_ident = read_proc_identity(ts_proc.pid) or {'starttime': 0}
                ledger['tailscaled'] = {
                    'started_by_us': True,
                    'pid': ts_proc.pid,
                    'starttime': ts_ident['starttime'],
                    'cmdline_tokens': ['tailscaled', str(cfg.tailscale_sock)],
                }
                _write_ledger(cfg, ledger)

                # Wait until tailscaled reports BackendState == Running
                ts_deadline = time.monotonic() + float(cfg.tailscale_timeout_s)
                running = False
                last_state = 'unknown'
                while time.monotonic() < ts_deadline:
                    if ts_proc.poll() is not None:
                        raise StackError(
                            f'tailscaledが起動直後に終了しました（終了コード: {ts_proc.returncode}）。ログ: {cfg.log_dir / "tailscaled.log"}'
                        )
                    r = _run_tailscale_cmd(cfg, ['status', '--json'], timeout=3.0)
                    if r.returncode == 0:
                        try:
                            st_data = json.loads(r.stdout)
                            last_state = str(st_data.get('BackendState', 'unknown'))
                            if last_state == 'Running':
                                running = True
                                break
                            if last_state == 'NeedsLogin':
                                raise StackError(
                                    'Tailscaleが未ログイン（NeedsLogin）のため公開を中止しました。事前にログインを完了してください。'
                                )
                        except StackError:
                            raise
                        except Exception:
                            pass
                    time.sleep(0.2)
                if not running:
                    raise StackError(
                        f'tailscaledの起動待機がタイムアウトしました（最終状態: {last_state}）。ログ: {cfg.log_dir / "tailscaled.log"}'
                    )
                _verify_tailscale_prefs(cfg)

            # 4. Pre-check Funnel (refuse overwrite if any Funnel/Serve rule already exists)
            f_pre = _run_tailscale_cmd(cfg, ['funnel', 'status', '--json'], timeout=5.0)
            if f_pre.returncode != 0:
                raise StackError(f'Funnel事前状態の確認に失敗しました: {f_pre.stderr.strip()}')
            pre_targets, pre_any = _parse_funnel_targets(f_pre.stdout)
            if pre_any:
                raise StackError(
                    f'既存のFunnel設定（{sorted(pre_targets) or "既存ルール"}）が存在するため上書きせず中止しました。'
                )

            # 5. Enable Funnel for cfg.port
            f_on = _run_tailscale_cmd(
                cfg, ['funnel', '--bg', f'--https={int(cfg.funnel_https_port)}', cfg.funnel_target], timeout=10.0
            )
            if f_on.returncode != 0:
                raise StackError(f'Funnel起動に失敗しました: {f_on.stderr.strip()}')
            ledger['funnel'] = {
                'started_by_us': True,
                'target': cfg.funnel_target,
                'https_port': int(cfg.funnel_https_port),
            }
            _write_ledger(cfg, ledger)

            # 6. Verify Funnel active target matches cfg.funnel_target
            f_post = _run_tailscale_cmd(cfg, ['funnel', 'status', '--json'], timeout=5.0)
            post_targets, post_any = _parse_funnel_targets(f_post.stdout if f_post.returncode == 0 else '{}')
            if not post_any or cfg.funnel_target.rstrip('/') not in post_targets:
                raise StackError(
                    f'Funnel公開後の状態確認で対象ポート（{cfg.funnel_target}）が確認できませんでした。'
                )

            return {
                'ok': True,
                'port': int(cfg.port),
                'notify_url': cfg.notify_url,
                'funnel_target': cfg.funnel_target,
                'robot_token': robot_tok,
                'log_dir': str(cfg.log_dir),
            }
        except Exception as exc:
            rb_ok, rb_errs, _rb_notes = _stop_owned_resources(cfg, ledger)
            if not rb_ok:
                raise StackError(
                    f'{exc}（ロールバック一部失敗・台帳保持済み: {" / ".join(rb_errs)}）'
                ) from exc
            raise
    finally:
        fcntl.flock(lock_fh.fileno(), fcntl.LOCK_UN)
        lock_fh.close()


def stop_stack(cfg):
    """Stop owned resources safely, preserving ledger on any failure and never deleting user data."""
    lock_fh = _acquire_lock(cfg)
    try:
        ledger = _read_ledger(cfg)
        if ledger is None:
            return {'ok': True, 'already_stopped': True, 'errors': [], 'notes': []}
        ok, errs, notes = _stop_owned_resources(cfg, ledger)
        return {'ok': ok, 'already_stopped': False, 'errors': errs, 'notes': notes}
    finally:
        fcntl.flock(lock_fh.fileno(), fcntl.LOCK_UN)
        lock_fh.close()


def status_stack(cfg):
    """Inspect current ledger and live status without mutating anything."""
    ledger = _read_ledger(cfg)
    if ledger is None:
        return {'running': False, 'ledger_present': False}
    srv_alive = is_owned_process(ledger.get('staff_server'))
    ts_entry = ledger.get('tailscaled') or {}
    ts_alive = is_owned_process(ts_entry) if ts_entry.get('started_by_us') else False
    return {
        'running': srv_alive,
        'ledger_present': True,
        'port': ledger.get('port'),
        'notify_url': ledger.get('notify_url'),
        'staff_server_alive': srv_alive,
        'tailscaled_owned_alive': ts_alive,
        'funnel_owned': bool((ledger.get('funnel') or {}).get('started_by_us')),
        'last_stop_errors': ledger.get('last_stop_errors', []),
    }


def _notify_gui_error(title, message):
    """Best-effort graphical error dialog when invoked with Terminal=false."""
    if not (os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY')):
        return
    try:
        import tkinter as tk
        from tkinter import messagebox
        root = tk.Tk()
        root.withdraw()
        messagebox.showerror(title, message, parent=root)
        root.destroy()
    except Exception:
        pass


def build_robot_child_env(base_env, *, notify_url, robot_token):
    """Construct child environment for the thesis app: robot token + URL ONLY, staff token stripped."""
    env = dict(base_env)
    env.pop('CARE_NOTIFY_TOKEN', None)
    env['CARE_ROBOT_TOKEN'] = robot_token
    env['CARE_EXTERNAL_MODE'] = '1'
    env['CARE_NOTIFY_URL'] = notify_url
    return env


def run_app_with_stack(cfg, app_cmd, *, environ=None):
    """Start notification stack, run thesis GUI app with isolated robot env, and stop stack on exit."""
    if not app_cmd:
        raise StackError('起動対象のアプリコマンドが指定されていません。')
    try:
        started = start_stack(cfg, environ=environ)
    except StackError as exc:
        msg = f'{exc}\nログ確認先: {cfg.log_dir}'
        print(f'ERROR: {msg}', file=sys.stderr, flush=True)
        _notify_gui_error('ココ介護 通知システム起動エラー', msg)
        return 2

    child_env = build_robot_child_env(
        os.environ if environ is None else environ,
        notify_url=started['notify_url'],
        robot_token=started['robot_token'],
    )
    child = None
    prev_handlers = {}

    def _forward_sig(signum, _frame):
        if child is not None and child.poll() is None:
            try:
                child.send_signal(signal.SIGINT)
            except OSError:
                pass

    try:
        for sig in (signal.SIGINT, signal.SIGTERM):
            prev_handlers[sig] = signal.signal(sig, _forward_sig)
        child = subprocess.Popen(app_cmd, env=child_env)
        return int(child.wait())
    finally:
        for sig, prev_h in prev_handlers.items():
            signal.signal(sig, prev_h)
        stop_res = stop_stack(cfg)
        if not stop_res['ok']:
            msg = '通知関連プロセスの停止に失敗した項目があります（管理台帳を保持済み）:\n' + '\n'.join(stop_res['errors'])
            print(f'ERROR: {msg}', file=sys.stderr, flush=True)
            _notify_gui_error('ココ介護 通知システム終了エラー', msg)


def _extract_funnel_https_base_url(status_json_text):
    """Extract public HTTPS base URL (https://<host>[:port]) from `tailscale funnel status --json`."""
    txt = (status_json_text or '').strip()
    if not txt or txt == '{}':
        return None
    try:
        data = json.loads(txt)
    except Exception:
        return None
    if not isinstance(data, dict):
        return None
    candidates = []
    allow_funnel = data.get('AllowFunnel') or {}
    if isinstance(allow_funnel, dict):
        for hp, enabled in allow_funnel.items():
            if enabled and isinstance(hp, str) and hp.strip():
                candidates.append(hp.strip())
    if not candidates:
        web = data.get('Web') or {}
        if isinstance(web, dict):
            for hp in web.keys():
                if isinstance(hp, str) and hp.strip():
                    candidates.append(hp.strip())
    for hp in candidates:
        if hp.endswith(':443'):
            host_part = hp[:-4]
        else:
            host_part = hp
        if host_part:
            return f'https://{host_part}'
    return None


def _normalize_invite_base_url(base_url):
    """Validate and normalize an explicit HTTPS base URL for staff invite links."""
    raw = str(base_url or '').strip()
    parsed = urlparse(raw)
    if parsed.scheme != 'https' or not parsed.netloc:
        raise StackError('招待URLのベースURLには有効な https:// URL を指定してください。')
    if parsed.username or parsed.password:
        raise StackError('ベースURLに認証情報を含めることはできません。')
    if parsed.query or parsed.fragment:
        raise StackError('ベースURLにクエリ文字列やフラグメントを含めないでください。')
    path = (parsed.path or '').rstrip('/')
    return f'https://{parsed.netloc}{path}'


def build_staff_invite_url(cfg, *, base_url=None, environ=None):
    """Build a secret staff invite URL (#invite=<CARE_NOTIFY_TOKEN>) without ever using CARE_ROBOT_TOKEN."""
    staff_tok, robot_tok = load_and_validate_tokens(cfg, environ=environ)
    if hmac.compare_digest(staff_tok, robot_tok):
        raise StackError('CARE_NOTIFY_TOKEN と CARE_ROBOT_TOKEN が同一のため招待URLを生成できません。')
    if base_url is not None and str(base_url).strip():
        clean_base = _normalize_invite_base_url(base_url)
    else:
        if not cfg.tailscale_bin.exists():
            raise StackError('Tailscaleバイナリが見つかりません。--base-url https://<ホスト名> を指定してください。')
        try:
            res = _run_tailscale_cmd(cfg, ['funnel', 'status', '--json'], timeout=5.0)
        except Exception as exc:
            raise StackError(f'Funnel状態の取得に失敗しました（--base-url で明示指定可能）: {exc}')
        if res.returncode != 0:
            raise StackError('公開中のFunnel URLを取得できませんでした。Funnel起動後に再実行するか --base-url https://<ホスト名> を指定してください。')
        clean_base = _extract_funnel_https_base_url(res.stdout)
        if not clean_base:
            raise StackError('有効なFunnel公開URLが見つかりませんでした。--base-url https://<ホスト名> を指定してください。')
    return f'{clean_base}/#invite={quote(staff_tok, safe="")}'


def main(argv=None):
    parser = argparse.ArgumentParser(description='ココ介護 通知サーバー・Tailscale・Funnel 起動終了管理')
    parser.add_argument('--host', default=DEFAULT_HOST)
    parser.add_argument('--port', type=int, default=DEFAULT_PORT)
    parser.add_argument('--data-dir', type=Path, default=None)
    parser.add_argument('--token-file', type=Path, default=None)
    parser.add_argument('--tailscale-dir', type=Path, default=None)
    sub = parser.add_subparsers(dest='cmd', required=True)
    sub.add_parser('start', help='通知サーバー・Tailscale・Funnelを起動')
    sub.add_parser('stop', help='自分が起動した通知サーバー・Funnel・Tailscaleを停止')
    sub.add_parser('status', help='現在の起動状態・管理台帳を表示')
    p_run = sub.add_parser('run-app', help='通知スタックを起動し卒研アプリを実行、終了時に自動停止')
    p_run.add_argument('app_cmd', nargs=argparse.REMAINDER)
    p_inv = sub.add_parser('invite-url', help='職員用トークンから秘密の招待URLを生成して表示（ログ非保存）')
    p_inv.add_argument('--base-url', default=None, help='公開HTTPSベースURL（省略時は稼働中のFunnel設定から取得）')

    args = parser.parse_args(argv)
    cfg = StackConfig(
        host=args.host,
        port=args.port,
        data_dir=args.data_dir,
        token_file=args.token_file,
        tailscale_dir=args.tailscale_dir,
    )
    try:
        if args.cmd == 'start':
            res = start_stack(cfg)
            print(json.dumps({k: v for k, v in res.items() if k != 'robot_token'}, ensure_ascii=False))
            return 0
        if args.cmd == 'stop':
            res = stop_stack(cfg)
            print(json.dumps(res, ensure_ascii=False))
            return 0 if res['ok'] else 1
        if args.cmd == 'status':
            print(json.dumps(status_stack(cfg), ensure_ascii=False))
            return 0
        if args.cmd == 'run-app':
            cmd = list(args.app_cmd)
            if cmd and cmd[0] == '--':
                cmd = cmd[1:]
            return run_app_with_stack(cfg, cmd)
        if args.cmd == 'invite-url':
            url = build_staff_invite_url(cfg, base_url=args.base_url)
            print(url)
            print('注意: 秘密の招待URLです。職員以外へ共有せず、漏えい時はトークンを再生成してください。', file=sys.stderr)
            return 0
    except StackError as exc:
        print(f'ERROR: {exc}', file=sys.stderr, flush=True)
        return 2
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
