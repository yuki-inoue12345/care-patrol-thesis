# 開発PC試験結果 2026-12-03

## 試験条件

- 開発PCのみ。実機NUC、実Nav2、本番pause serviceへ未接続
- ROS discovery: `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`
- 隔離Domain: 214〜216
- ROS log: `/tmp/care_patrol_ros_logs`
- 保存動画: `/home/inoue-yuki/camera_project/videos/2men_change.mp4`
- YOLO: ローカル `yolo11n.pt`、Ultralytics 8.4.47
- 停止: 卒研testの模擬 `SetBool` service、模擬 `/stop`、模擬Odometry
- 音声機器: 開発PCにsound card/C920なし。状態機械はfake player/recorderで検証

## 結果

| 試験 | 結果 |
|---|---|
| standard pytest | 25 passed、6 skipped、5.62秒 |
| colcon test | 31 tests、0 errors、0 failures、6 skipped、5.65秒 |
| flake8 | 問題なし |
| colcon build | 1 package成功、音声WAVのinstallを確認 |
| 実YOLO保存動画＋模擬停止 | PASS、person 2名、max confidence 0.888、pause要求1回 |
| 人物なし保存動画 | pause、prompt、recordがすべて0回 |
| service拒否/不在/timeout | 正常シーケンスへ進まないことを確認 |
| stop確認前のprompt/record | どちらも0回を確認 |
| stop確認後のprompt/record | 各1回、順序と重複なしをfakeで確認 |
| playback異常 | recordingを開始せず `playback_failed` |
| microphone開始異常 | `recording_failed` |
| 古いtimestampのOdometry | 静止サンプルに数えず、stop未確認を維持 |
| WAV検証 | duration、data bytes、formatの正常/短すぎる異常を確認 |
| 終了時resource解放 | player/recorderのclose呼出しを確認 |
| 自動再開 | `data=false`なし、追加要求なし |

6 skippedは環境変数で明示有効化する従来の実Follower統合3件とFollower main lifecycle
3件であり、今回の成功件数には含めていない。

## 実測

実YOLO保存動画＋模擬停止の単独testは `1 passed in 4.69s`。process全体はwall
5.84秒、user 7.61秒、system 1.00秒、最大RSS 657,164 KiBだった。この値はpytest、
PyTorch/YOLO model load、ROS test harnessを含み、常時運転時の定常負荷ではない。

音声録音backendはALSA `null`で1秒、16 kHz、16-bit、monoを実行し、32,000 data bytes、
duration 1.0秒のWAV検証に成功した。`null`は実時間で待たず無音を生成するため、実マイクの
品質・タイミング試験ではない。存在しない `plughw:CARD=C920,DEV=0`では終了status 1と
`No such device`を捕捉した。

同梱prompt WAVはPCM 16-bit、24 kHz、mono、1.557333秒、74,796 bytes。内容の聴覚確認は
未実施である。

## 未確認

- C920実映像、C920マイク、実スピーカー、実際の10秒録音
- 人物が実際に返答したか、音量、S/N、ハウリング
- 実Follower＋新しいinteractionを同時に有効化した統合試験
- 実Nav2 cancel、物理停止、停止距離、実機CPU/メモリ
- 職員判定、実機起動orchestratorによるreadiness待ち
