"""Japanese supervisor overlay, independent of capture and movement control."""

from pathlib import Path
from textwrap import wrap

from care_patrol.thesis_protocol import FRAME_AGE, fresh, SAMPLES
import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont


WINDOW_SIZE = (1280, 960)
TARGET_CYCLES = 3
FONT_PATHS = (
    Path('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'),
    Path('/usr/share/fonts/truetype/droid/DroidSansFallbackFull.ttf'),
)
PHASES = {
    'waiting': '起動準備中：カメラ・推論・模擬Nav2を確認',
    'preflight': '実車の接続を確認中',
    'running': '巡回中：人物を監視',
    'stopping': '停止確認中：Goalの終了と静止を確認',
    'held': '停止確認済み',
    'vision_wait': '停止保持中：新しい推論結果の回復を待機',
    'resuming': '再開処理中：新しいGoalの受理を待機',
    'fault': '異常：巡回再開を禁止',
}
MESSAGES = {
    'independent_stop_unverified': '独立した停止経路が未確認です',
    'waiting': '巡回の起動準備中',
    'running': '巡回中。対応中の停止イベントがありません',
    'stopping': '停止確認がまだ完了していません',
    'vision_wait': '推論の回復を待っています。回復後に不在を再確認します',
    'resuming': '新しいGoalの受理を待っています',
    'fault': '異常が発生したため再開できません',
    'status_wait': 'Followerの新しい状態通知を待っています',
    'no_event': '再開できる人物対応イベントがありません',
    'manual_hold': '手動停止が継続しています',
    'stale_inference': '新しい推論結果がありません',
    'person_visible': '人物が映っています',
    'absence': '新鮮な人物不在観測が3回に達していません',
    'saving': '検出時の画像とJSONを保存中です',
    'not_held': '受付時に停止確認済みの状態ではありませんでした',
    'event_changed': '受付時に人物対応イベントが変わりました',
    'window_changed': '不在観測または停止条件が変わりました。再確認してください',
    'sequence_changed': '推論結果の照合ができませんでした。再確認してください',
    'arrival_ack_pending': '人物対応セッションの受付を確認中',
    'stop_unconfirmed': '停止保持または静止Odometryを確認できません',
    'stop_owner': '停止ロックの発行元を確認できません',
    'dispatch_failed': '新しいGoalを送信できませんでした',
    'ack_wait': 'Cキー送信済み：Followerの受付結果を待っています',
    'ack_timeout': 'Followerの受付結果が届きません。現在の状態を確認してください',
    'accepted': 'Cキー受付済み：再開処理を開始しました',
    'operator ended the camera trial': '監督者の終了操作を受け付け、停止を維持',
    'Nav2 cancellation or standstill unconfirmed': 'Goalの終了または車体の静止が未確認です',
    'vision recovery deadline expired': '推論結果が回復期限内に届きませんでした',
    'fresh inference progress lost outside confirmed person hold': '新鮮な推論結果が途絶しました',
    'resume goal response timed out': '新しいGoalの受理が期限内に確認できませんでした',
    'resume goal acceptance or release evidence unconfirmed': '新しいGoalの受理または解除条件が未確認です',
    'Follower status timed out': 'Followerの状態通知が途絶しました',
    'camera frame progress timed out': 'カメラの映像取得が途絶しました',
    'camera/video read failed or input ended': '映像の読み取り失敗、または入力映像が終了しました',
    'stop publisher ownership changed': '停止ロックの発行元が変わりました',
    'stop hold released or observation continuity lost': '停止保持が解除されたか、観測が途絶しました',
    'stop/odometry evidence expired before this sample': '停止または位置・速度の観測が期限切れです',
    'motion or loss of consecutive stationary odometry': '車体の移動を検出、または静止観測が途絶しました',
    'person observed while a resume goal was pending': '再開処理中に人物を検出しました',
    'goal was rejected by Nav2': 'Nav2が走行Goalを拒否しました',
    'camera generation changed': 'Cameraが再起動しました',
}


def describe(reason):
    if reason.startswith('camera stopped: '):
        detail = reason.removeprefix('camera stopped: ')
        return 'Camera停止  ' + MESSAGES.get(detail, detail)
    return MESSAGES.get(reason, reason)


class FollowerDisplay:
    def __init__(self, path=None):
        path = path or next((p for p in FONT_PATHS if p.is_file()), None)
        if path is None:
            raise OSError('日本語フォントを用意し、--font で指定してください')
        self.font = ImageFont.truetype(str(path), 15)
        self.heading = ImageFont.truetype(str(path), 18)

    def draw(self, image, captured, camera, now):
        status, latest = camera.status, camera.feed.analyzed.get()
        state = 'fault' if camera.failure else status.get('phase', 'waiting')
        stops, resumes = status.get('stops_confirmed', 0), status.get('resumes_confirmed', 0)
        absent = min(SAMPLES, status.get('absent', 0))
        elapsed = status.get('held_since')
        held = '—' if elapsed is None else f'{max(0, now - elapsed):.1f} 秒'
        people = latest[2][1].count if latest and fresh(latest[2][0][1], FRAME_AGE, now) else '—'
        waypoint = status.get('waypoint', status.get('index', '—'))
        blocker = camera.completion_blocker(latest, now)
        can_resume = 'Cキーで再開可能' if not blocker else '再開不可  ' + describe(blocker)
        fault = camera.failure or (status.get('reason') if state == 'fault' else '')
        if getattr(camera, 'real_audit', False):
            heading = '実車接続監査・走行無効  |  ' + PHASES.get(state, 'データ受信待ち')
        elif getattr(camera, 'supervised', False):
            heading = '監督下実車試験  |  ' + PHASES.get(state, PHASES['waiting'])
        else:
            heading = '隔離模擬試験  |  ' + PHASES.get(state, PHASES['waiting'])
        achieved = stops >= TARGET_CYCLES and resumes >= TARGET_CYCLES
        banner = '試験成功：停止・再開 各3回を確認' if achieved else '目標：停止・再開 各3回'
        if getattr(camera, 'real_audit', False):
            banner = '確認のみ。Goal・速度・停止解除は送信しません'
        video_age = '映像なし' if captured is None else f'映像 {max(0, now - captured)*1000:.0f} ms'
        lines = [
            f'検出 {people} 人   不在 {absent}/{SAMPLES}   現在のWaypoint {waypoint}',
            f'停止確認 {stops} 回   巡回再開 {resumes} 回   停止確認から {held}',
            can_resume,
            camera.feedback or 'C：対応完了   Q / Esc：終了',
        ]
        if fault:
            lines.extend(wrap('異常理由  ' + describe(fault), width=38, max_lines=2,
                              placeholder='…'))
        height = 46 + 20 * len(lines)
        panel = Image.new('RGB', (640, height), (17, 27, 36))
        painter = ImageDraw.Draw(panel)
        painter.text((12, 4), heading, fill=(235, 242, 255), font=self.heading)
        painter.text((12, 26), banner, fill=(125, 237, 172) if achieved else (170, 190, 211),
                     font=self.font)
        painter.text((490, 26), video_age, fill=(170, 190, 211), font=self.font)
        for i, line in enumerate(lines):
            color = (255, 173, 150) if fault and i >= 4 else (229, 239, 250)
            painter.text((12, 45 + 20 * i), line, fill=color, font=self.font)
        view = image.copy() if image is not None else np.zeros((480, 640, 3), np.uint8)
        view[-height:] = cv2.cvtColor(np.asarray(panel), cv2.COLOR_RGB2BGR)
        return view
