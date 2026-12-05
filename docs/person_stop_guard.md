# person_stop_guard 実行・安全条件

## 実装済みの流れ

`person_stop_guard` は、保存動画または単独所有を明示したC920をOpenCVで読み、YOLO11nへ `classes=[0]` を指定してpersonだけを検出する。設定されたconfidence以上の検出が指定フレーム数だけ連続すると検出をラッチし、既存 `/koko_waypoint_follower/set_paused` へ `SetBool(data=True)` を1回だけ非同期送信する。

サービスの `success=true` は要求受付として扱い、停止完了とは扱わない。成功応答を受けた時点でVOLATILE QoSの `/stop` とOdometry subscriptionを作成し、それ以前にキューへ入った古いサンプルを停止確認へ使わない。trackerも受付前の観測を無視し、受付時に観測状態をリセットする。受付後の現在の `/stop=true` と、Odometryの並進・回転速度がしきい値以下になった連続3サンプルの両方を観測して初めて `stop_confirmed` になる。`/stop=false`、移動、観測鮮度切れでは蓄積を無効化する。Odometryの受信間隔またはheader timestamp間隔が`max_odometry_age_sec`を超えた場合も連続回数を0へ戻す。重複・逆順headerは新しいsampleとして数えず、受信鮮度も更新しない。

実機運用では非zeroかつ単調増加するheader stampを必須とする。zero stampは既定で拒否する。`allow_zero_odometry_stamp=true`はheaderを生成しない隔離mockとの互換試験だけに使用し、実機設定へ持ち込まない。

既存Followerは`create_publisher(Bool, '/stop', 10)`を使い、manual pauseのzero-settle後は
0.1秒timerごとに`/stop=true`を再送する。guardは同じRELIABLE/VOLATILE/KEEP_LAST 10で
購読し、`stop_observation_timeout_sec=0.5`（5発連続未受信）で現在の保持確認を失効させる。
Boolにheaderがないため送信時刻は判定できず、受信時刻と同一publisher内のRELIABLE順序を使う。
`false`後に`true`を受けても、新しい静止Odometryが揃うまで再確認しない。

どの状態でも `SetBool(data=False)` は送らず、自動再開しない。応答timeout時も重複停止を避けるため再送しない。

停止確認後は職員判定接続点へ移る。`person_check_mode=disabled`では声かけを禁止する。
開発試験専用の`confirmed_test`を明示した場合だけ、ローカルWAVを1回再生し、playerの
正常終了後に録音を開始する。声かけ・録音中も停止保持と静止を監視し、`false`、移動、
`/stop`またはOdometry途絶でsubprocessを終了して`safety_aborted`へ移る。録音結果は
WAV構造、PCM、sample rate、channel数、sample width、duration、data bytesを設定値と照合する。
header宣言frame数に加え、`readframes()`で実際に得たPCM bytesが宣言量と完全一致することを確認する。
録音中は`.wav.part`とし、検証成功後だけ`.wav`へrenameする。
録音成功と人物の実返答は別である。

`/care_patrol/person_stop_guard/ready`はRELIABLE/TRANSIENT_LOCALのBoolである。
`true`はカメラの初回frame取得、YOLO初回推論成功、pause service discovery、監視timer稼働が
すべて成立したことを示す。異常、人物検出後、入力終了などmonitoring以外ではfalseへ戻る。
ただし外部Followerを強制停止するinterlockではない。既存Followerのserviceはconstructorで
生成され、走行goalは`start()`で初めて送られる。実装済み卒研専用LauncherはFollower nodeを
executorへ登録してserviceをdiscover可能にし、現在のready世代を二度確認し、guard lock内で
最終確認した後だけ`start()`を1回呼ぶ。詳細は[thesis_launcher.md](thesis_launcher.md)を参照する。
既存executableはconstructor直後に`start()`するため、卒研起動には使用しない。

## Python環境

ROS 2 Jazzyに加えてUltralyticsが必要である。

```bash
python3 -m venv --system-site-packages .venv
source .venv/bin/activate
python -m pip install -r src/care_patrol/requirements.txt
source /opt/ros/jazzy/setup.bash
source install/setup.bash
```

既存Camera V7のvenvを検証に利用できるが、本番運用では卒研ワークスペース専用venvを用意する。現在のcolcon entry pointは `/usr/bin/python3` で生成されるため、Ultralyticsをvenvに導入した場合は以下の例のように、そのvenvの `python -m care_patrol.person_stop_guard` で起動する。`ros2 run` はentry pointのPython環境にもUltralyticsが導入済みの場合だけ使用する。

## 保存動画での起動例

実機serviceへ誤送信しない環境で、service名を模擬serviceへ変更して実行する。

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
python -m care_patrol.person_stop_guard --ros-args \
  --params-file src/care_patrol/config/person_stop_guard.yaml \
  -p input_mode:=video \
  -p video_path:=/absolute/path/to/test.mp4 \
  -p yolo_model:=/absolute/path/to/yolo11n.pt \
  -p pause_service:=/care_patrol_test/set_paused
```

## C920単独所有での起動条件

`allow_direct_camera` の既定値は `false` であり、そのままではカメラをopenしない。以下をすべて確認した初期検証時だけ `true` にする。

1. Camera V7と他のC920利用プロセスが停止している。
2. `/dev/v4l/by-id/...` など、C920を一意に示すデバイスを指定している。
3. 模擬pause serviceを使用し、実機Robot/Waypointへ接続していない。
4. カメラ画像利用について施設・被験者の許可条件を満たしている。

```bash
python -m care_patrol.person_stop_guard --ros-args \
  --params-file src/care_patrol/config/person_stop_guard.yaml \
  -p input_mode:=camera \
  -p camera_device:=/dev/v4l/by-id/LOGITECH_C920_DEVICE \
  -p allow_direct_camera:=true \
  -p yolo_model:=/absolute/path/to/yolo11n.pt \
  -p pause_service:=/care_patrol_test/set_paused
```

ノードはadvisory lockを取得し、起動中のCamera V7プロセスを検出した場合はdirect openを拒否する。監視中にCamera V7が起動した場合もC920を解放して `fault` へ移る。ただし現在のCamera V7は同じlock規約を実装していないため、両プロセスが同時にC920を利用する構成は未対応である。同時運用には、C920を1プロセスだけがopenし、共有フレームを双方へ配るbroker方式が必要になる。

## 主な状態

| 状態 | 意味 |
|---|---|
| `monitoring` | 映像を監視中 |
| `waiting_for_service` | 人物条件成立済み、service discovery待ち |
| `request_sent` | `data=True` を送信済み、応答待ち |
| `request_accepted_unconfirmed` | 受付成功。ただし停止観測が不足 |
| `stop_confirmed` | `/stop=true` と静止Odometryを確認済み |
| `safety_violation` | 音声処理中に停止保持、静止、観測鮮度を喪失 |
| `request_outcome_unknown` | 応答timeout/例外。安全のため再送しない |
| `fault` | カメラまたは推論を継続不能 |

interaction状態は `waiting_for_stop` → `person_check_required`、または明示的な試験時だけ
`prompt_playing` → `recording` → `completed` となる。再生・録音異常はそれぞれ
`playback_failed`、`recording_failed`で止まり、自動retry・自動再開を行わない。停止安全条件を
失った場合は`safety_aborted`で止まる。

## 音声と録音

- `prompt_text`: 変更予定文言をログ/設定に保持（初期値「どうされたんですか？」）
- `prompt_audio_path`: 空ならpackage同梱WAV
- `audio_player_command`: 初期値 `/usr/bin/cvlc`
- `playback_volume_percent`: 0〜200
- `playback_timeout_margin_sec`: WAV実durationに加える余裕（初期値3秒）
- `recording_command`: 初期値 `/usr/bin/arecord`
- `recording_device`: camera deviceとは独立したALSA device
- `recording_duration_sec`: 初期値10秒
- `recording_timeout_margin_sec`: ceilした録音時間に加える余裕（初期値2秒）
- `recording_output_directory`: 初期値 `~/care_patrol_recordings`

watchdogはmonotonic clockで計測し、通常pollはnon-blockingである。timeout cleanupのwaitは
terminate後0.2秒、kill後0.2秒に上限を持ち、ROS callbackを無期限に塞がない。

出力名はlocal timestampとUUIDを含み、既存fileを上書きしない。C920では
`arecord -L`と`arecord -l`で実際のdevice名を確認し、`plughw:CARD=C920,DEV=0`を
盲目的に採用しない。

## 実機停止試験前の確認

- 実機の `/stop` が既存Followerの停止保持を表すこと
- 実機の `/odom` が走行中に更新され、停止時のノイズが設定しきい値内に入ること
- pause service名とnode namespaceが一致すること
- 非常停止担当者、退避空間、低速設定、車輪浮上試験または安全架台が用意されていること
- 保存動画＋模擬service試験を同じモデル・confidenceで再度PASSしていること

実機統合のREAD-ONLY確認、4段階の試験手順、合格条件、安全条件は
[real_robot_validation.md](real_robot_validation.md) に記載する。
