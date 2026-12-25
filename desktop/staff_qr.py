#!/usr/bin/env python3
"""Local zero-dependency QR code generator and invite-URL fetcher for ココ介護 GUI.

- Generates ISO/IEC 18004 Byte-mode QR matrices (ECC Level M, Versions 1-14) in pure Python stdlib
  with zero external libraries, zero network calls, and zero temporary files on disk.
- Obtains the official staff invite URL exclusively via tools/staff_notify_ctl.py (v19.2)
  after confirming the notification stack is running; never duplicates URL construction
  and never uses CARE_ROBOT_TOKEN.
"""
import json
from pathlib import Path
import subprocess
import sys

REPO_ROOT = Path(__file__).resolve().parents[1]
DEFAULT_CTL_PATH = REPO_ROOT / 'tools' / 'staff_notify_ctl.py'


class StaffQRError(RuntimeError):
    """User-facing error when staff QR code cannot be prepared (never contains raw tokens)."""


# ISO/IEC 18004 Table 9 — ECC Level M parameters for Versions 1..14:
# (total_codewords, ec_per_block, g1_blocks, g1_data, g2_blocks, g2_data)
_ECC_M_TABLE = {
    1:  (26,   10, 1, 16, 0, 0),
    2:  (44,   16, 1, 28, 0, 0),
    3:  (70,   26, 1, 44, 0, 0),
    4:  (100,  18, 2, 32, 0, 0),
    5:  (134,  24, 2, 43, 0, 0),
    6:  (172,  16, 4, 27, 0, 0),
    7:  (196,  18, 4, 31, 0, 0),
    8:  (242,  22, 2, 38, 2, 39),
    9:  (292,  22, 3, 36, 2, 37),
    10: (346,  26, 4, 43, 1, 44),
    11: (404,  30, 1, 50, 4, 51),
    12: (466,  22, 6, 36, 2, 37),
    13: (532,  22, 8, 37, 1, 38),
    14: (581,  24, 4, 40, 5, 41),
}

# ISO/IEC 18004 Annex E — Alignment pattern center coordinates for Versions 1..14
_ALIGN_POS = {
    1:  [],
    2:  [6, 18],
    3:  [6, 22],
    4:  [6, 26],
    5:  [6, 30],
    6:  [6, 34],
    7:  [6, 22, 38],
    8:  [6, 24, 42],
    9:  [6, 26, 46],
    10: [6, 28, 50],
    11: [6, 30, 54],
    12: [6, 32, 58],
    13: [6, 34, 62],
    14: [6, 26, 46, 66],
}


def _gf_mul(x, y):
    res = 0
    for _ in range(8):
        if y & 1:
            res ^= x
        hi = x & 0x80
        x = (x << 1) & 0xFF
        if hi:
            x ^= 0x1D
        y >>= 1
    return res


def _rs_generator(degree):
    poly = [1]
    root = 1
    for _ in range(degree):
        nxt = [0] * (len(poly) + 1)
        for i, c in enumerate(poly):
            nxt[i] ^= c
            nxt[i + 1] ^= _gf_mul(c, root)
        poly = nxt
        root = _gf_mul(root, 2)
    return poly


def _rs_remainder(data, ec_len):
    gen = _rs_generator(ec_len)
    rem = [0] * ec_len
    for b in data:
        factor = b ^ rem[0]
        rem = rem[1:] + [0]
        if factor:
            for i in range(ec_len):
                rem[i] ^= _gf_mul(gen[i + 1], factor)
    return rem


def _select_version(byte_len):
    for ver in range(1, 15):
        _tot, _ec, g1_b, g1_d, g2_b, g2_d = _ECC_M_TABLE[ver]
        data_cap = g1_b * g1_d + g2_b * g2_d
        cc_bits = 8 if ver <= 9 else 16
        # 4-bit mode + cc_bits + 8*byte_len must fit in 8*data_cap bits
        if 4 + cc_bits + 8 * byte_len <= 8 * data_cap:
            return ver
    raise StaffQRError('招待URLが長すぎるためQRコードを生成できません。')


def _build_codewords(payload_bytes, ver):
    _tot, ec_len, g1_b, g1_d, g2_b, g2_d = _ECC_M_TABLE[ver]
    data_cap = g1_b * g1_d + g2_b * g2_d
    bits = []

    def _append_bits(val, length):
        for i in range(length - 1, -1, -1):
            bits.append((val >> i) & 1)

    _append_bits(0b0100, 4)  # Byte mode
    _append_bits(len(payload_bytes), 8 if ver <= 9 else 16)
    for b in payload_bytes:
        _append_bits(b, 8)

    cap_bits = data_cap * 8
    term = min(4, cap_bits - len(bits))
    _append_bits(0, term)
    while len(bits) % 8 != 0:
        bits.append(0)

    data_cw = []
    for i in range(0, len(bits), 8):
        v = 0
        for j in range(8):
            v = (v << 1) | bits[i + j]
        data_cw.append(v)

    pad_bytes = (0xEC, 0x11)
    p_idx = 0
    while len(data_cw) < data_cap:
        data_cw.append(pad_bytes[p_idx & 1])
        p_idx += 1

    # Split into blocks and compute Reed-Solomon ECC per block
    blocks = []
    eccs = []
    pos = 0
    for count, length in ((g1_b, g1_d), (g2_b, g2_d)):
        for _ in range(count):
            blk = data_cw[pos:pos + length]
            pos += length
            blocks.append(blk)
            eccs.append(_rs_remainder(blk, ec_len))

    # Interleave data codewords, then ECC codewords
    out = []
    max_d = max(len(b) for b in blocks)
    for i in range(max_d):
        for blk in blocks:
            if i < len(blk):
                out.append(blk[i])
    for i in range(ec_len):
        for ec in eccs:
            out.append(ec[i])
    return out


def _format_bits(mask_id):
    # ECC Level M = 00
    data = (0b00 << 3) | (mask_id & 0b111)
    rem = data << 10
    for i in range(14, 9, -1):
        if (rem >> i) & 1:
            rem ^= 0x537 << (i - 10)
    return ((data << 10) | rem) ^ 0x5412


def _version_bits(ver):
    rem = ver << 12
    for i in range(17, 11, -1):
        if (rem >> i) & 1:
            rem ^= 0x1F25 << (i - 12)
    return (ver << 12) | rem


def _make_base_matrix(ver):
    size = ver * 4 + 17
    mat = [[False] * size for _ in range(size)]
    is_fn = [[False] * size for _ in range(size)]

    def _set(r, c, dark):
        if 0 <= r < size and 0 <= c < size:
            mat[r][c] = bool(dark)
            is_fn[r][c] = True

    # Finder patterns + separators
    for fr, fc in ((0, 0), (0, size - 7), (size - 7, 0)):
        for dr in range(-1, 8):
            for dc in range(-1, 8):
                r, c = fr + dr, fc + dc
                if 0 <= r < size and 0 <= c < size:
                    in_outer = (0 <= dr <= 6 and 0 <= dc <= 6)
                    if not in_outer:
                        _set(r, c, False)
                    else:
                        dark = (
                            dr in (0, 6) or dc in (0, 6)
                            or (2 <= dr <= 4 and 2 <= dc <= 4)
                        )
                        _set(r, c, dark)

    # Timing patterns
    for i in range(8, size - 8):
        dark = (i % 2 == 0)
        _set(6, i, dark)
        _set(i, 6, dark)

    # Alignment patterns (skip only the 3 corners overlapping finder patterns)
    coords = _ALIGN_POS[ver]
    last_c = coords[-1] if coords else -1
    for r0 in coords:
        for c0 in coords:
            if (r0 == 6 and c0 == 6) or (r0 == 6 and c0 == last_c) or (r0 == last_c and c0 == 6):
                continue
            for dr in range(-2, 3):
                for dc in range(-2, 3):
                    dark = max(abs(dr), abs(dc)) != 1
                    _set(r0 + dr, c0 + dc, dark)

    # Reserve format info areas + dark module
    for i in range(9):
        if i != 6:
            is_fn[8][i] = True
            is_fn[i][8] = True
    for i in range(8):
        is_fn[8][size - 1 - i] = True
        is_fn[size - 1 - i][8] = True
    _set(size - 8, 8, True)

    # Version information (Versions >= 7)
    if ver >= 7:
        vbits = _version_bits(ver)
        for i in range(18):
            bit = bool((vbits >> i) & 1)
            r = i // 3
            c = size - 11 + (i % 3)
            _set(r, c, bit)
            _set(c, r, bit)

    return mat, is_fn


def _place_codewords(mat, is_fn, codewords):
    size = len(mat)
    bits = []
    for cw in codewords:
        for i in range(7, -1, -1):
            bits.append(bool((cw >> i) & 1))
    b_idx = 0
    upward = True
    col = size - 1
    while col > 0:
        if col == 6:
            col -= 1
        rows = range(size - 1, -1, -1) if upward else range(size)
        for r in rows:
            for dc in (0, -1):
                c = col + dc
                if not is_fn[r][c]:
                    mat[r][c] = bits[b_idx] if b_idx < len(bits) else False
                    b_idx += 1
        col -= 2
        upward = not upward


def _apply_format(mat, mask_id):
    size = len(mat)
    fbits = _format_bits(mask_id)
    for i in range(6):
        mat[8][i] = bool((fbits >> (14 - i)) & 1)
    mat[8][7] = bool((fbits >> 8) & 1)
    mat[8][8] = bool((fbits >> 7) & 1)
    mat[7][8] = bool((fbits >> 6) & 1)
    for i in range(6):
        mat[5 - i][8] = bool((fbits >> (5 - i)) & 1)
    for i in range(8):
        mat[8][size - 1 - i] = bool((fbits >> i) & 1)
    for i in range(7):
        mat[size - 1 - i][8] = bool((fbits >> (14 - i)) & 1)


def _mask_cond(mask_id, r, c):
    if mask_id == 0:
        return (r + c) % 2 == 0
    if mask_id == 1:
        return r % 2 == 0
    if mask_id == 2:
        return c % 3 == 0
    if mask_id == 3:
        return (r + c) % 3 == 0
    if mask_id == 4:
        return (r // 2 + c // 3) % 2 == 0
    if mask_id == 5:
        return (r * c) % 2 + (r * c) % 3 == 0
    if mask_id == 6:
        return ((r * c) % 2 + (r * c) % 3) % 2 == 0
    return ((r + c) % 2 + (r * c) % 3) % 2 == 0


def _penalty_score(mat):
    size = len(mat)
    score = 0
    # Rule 1: runs of >= 5 same color in rows and columns
    for r in range(size):
        run_c = mat[r][0]
        run_n = 1
        for c in range(1, size):
            if mat[r][c] == run_c:
                run_n += 1
            else:
                if run_n >= 5:
                    score += 3 + (run_n - 5)
                run_c = mat[r][c]
                run_n = 1
        if run_n >= 5:
            score += 3 + (run_n - 5)
    for c in range(size):
        run_c = mat[0][c]
        run_n = 1
        for r in range(1, size):
            if mat[r][c] == run_c:
                run_n += 1
            else:
                if run_n >= 5:
                    score += 3 + (run_n - 5)
                run_c = mat[r][c]
                run_n = 1
        if run_n >= 5:
            score += 3 + (run_n - 5)
    # Rule 2: 2x2 blocks of same color
    for r in range(size - 1):
        row0 = mat[r]
        row1 = mat[r + 1]
        for c in range(size - 1):
            v = row0[c]
            if v == row0[c + 1] == row1[c] == row1[c + 1]:
                score += 3
    # Rule 3: finder-like patterns in rows/cols
    pat1 = (True, False, True, True, True, False, True, False, False, False, False)
    pat2 = (False, False, False, False, True, False, True, True, True, False, True)
    for r in range(size):
        row = mat[r]
        for c in range(size - 10):
            seg = tuple(row[c:c + 11])
            if seg == pat1 or seg == pat2:
                score += 40
    for c in range(size):
        for r in range(size - 10):
            seg = tuple(mat[r + k][c] for k in range(11))
            if seg == pat1 or seg == pat2:
                score += 40
    # Rule 4: dark module balance
    dark = sum(1 for row in mat for v in row if v)
    total = size * size
    k = abs(dark * 20 - total * 10) // total
    score += k * 10
    return score


def encode_qr_matrix(text):
    """Encode UTF-8 text into a square 2D boolean QR matrix (True = dark module, ECC Level M)."""
    if not isinstance(text, str) or not text:
        raise StaffQRError('QRコード化する文字列が空です。')
    payload = text.encode('utf-8')
    ver = _select_version(len(payload))
    codewords = _build_codewords(payload, ver)
    base_mat, is_fn = _make_base_matrix(ver)
    _place_codewords(base_mat, is_fn, codewords)

    size = len(base_mat)
    best_mat = None
    best_score = None
    for mask_id in range(8):
        cand = [row[:] for row in base_mat]
        for r in range(size):
            for c in range(size):
                if not is_fn[r][c] and _mask_cond(mask_id, r, c):
                    cand[r][c] = not cand[r][c]
        _apply_format(cand, mask_id)
        sc = _penalty_score(cand)
        if best_score is None or sc < best_score:
            best_score = sc
            best_mat = cand
    return best_mat


def fetch_staff_invite_url(*, ctl_path=None, extra_args=None, timeout_s=6.0):
    """Fetch official staff invite URL via tools/staff_notify_ctl.py after verifying stack is running."""
    ctl = Path(ctl_path) if ctl_path is not None else DEFAULT_CTL_PATH
    if not ctl.exists():
        raise StaffQRError('通知管理スクリプト（tools/staff_notify_ctl.py）が見つかりません。')
    prefix = [sys.executable, str(ctl), *(list(extra_args) if extra_args else [])]

    try:
        st_res = subprocess.run(prefix + ['status'], capture_output=True, text=True, timeout=timeout_s)
    except subprocess.TimeoutExpired:
        raise StaffQRError('通知スタックの状態確認がタイムアウトしました。')
    except OSError as exc:
        raise StaffQRError(f'通知スタックの状態確認を実行できませんでした: {exc}')

    if st_res.returncode != 0:
        raise StaffQRError('通知スタックの状態を取得できませんでした。')
    try:
        st_data = json.loads((st_res.stdout or '').strip() or '{}')
    except ValueError:
        raise StaffQRError('通知スタックの状態情報が不正です。')
    if not st_data.get('running'):
        raise StaffQRError(
            '通知スタックが起動していません。\nココ介護アイコンから起動した状態で再度お試しください。'
        )

    try:
        inv_res = subprocess.run(prefix + ['invite-url'], capture_output=True, text=True, timeout=timeout_s)
    except subprocess.TimeoutExpired:
        raise StaffQRError('招待URLの取得がタイムアウトしました。Funnelの状態を確認してください。')
    except OSError as exc:
        raise StaffQRError(f'招待URLの取得を実行できませんでした: {exc}')

    if inv_res.returncode != 0:
        err_lines = [ln.strip() for ln in (inv_res.stderr or '').splitlines() if ln.strip()]
        detail = err_lines[-1] if err_lines else '招待URLを取得できませんでした。'
        if detail.startswith('ERROR:'):
            detail = detail[6:].strip()
        raise StaffQRError(
            f'招待URLを取得できませんでした（通知サーバー・Funnel・トークン設定を確認してください）。\n{detail}'
        )

    lines = [ln.strip() for ln in (inv_res.stdout or '').splitlines() if ln.strip()]
    url = lines[0] if lines else ''
    if not url.startswith('https://') or '#invite=' not in url:
        raise StaffQRError('取得した招待URLの形式が不正です。')
    return url


def prepare_staff_qr_payload(*, ctl_path=None, extra_args=None, timeout_s=6.0):
    """Fetch official invite URL and build its QR matrix strictly in memory (no disk writes)."""
    url = fetch_staff_invite_url(ctl_path=ctl_path, extra_args=extra_args, timeout_s=timeout_s)
    matrix = encode_qr_matrix(url)
    return url, matrix
