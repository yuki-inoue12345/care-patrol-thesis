# 卒研専用Launcher 起動・運用手順

## 目的と境界

`care_patrol.thesis_launcher`はGUIを持たない起動管理processである。既存
`WaypointFollower`をconstructorまで生成してpause serviceを公開し、`PersonStopGuard`の現在状態を
確認できるまで`Follower.start()`を呼ばない。既存Follower、既存Launcher、Nav2、Robot sourceは
変更しない。

Launcherは速度指令をpublishせず、pauseと終了処理には既存Followerのserviceおよび
`release_stop()`を使う。これは物理非常停止、安全PLC、駆動電源遮断の代替ではない。

## 起動順序

1. 実Followerを生成する。constructor内でpause serviceが作られるがgoalは未送信である。
2. Guardを生成し、camera frame、初回YOLO推論、pause service discovery、監視timerを確認する。
3. Nav2 Action Serverの到達性を確認する。
4. 同一readiness世代を連続2回観測する。
5. guardの排他lock内で世代、`ready=true`、`MONITORING`、監視の鮮度、フレーム処理中でないことをもう一度照合する。
6. 合格時だけ`Follower.start()`を1回呼ぶ。
7. 走行後はguardの状態を監視する。人物検出による`ready=false`は正常な停止flowとして扱う。
8. 人物flow以外でcamera、YOLO、guard監視を失った場合は既存pause serviceへ`data=True`を1回送る。

準備中に人物を検出した場合、またはready成立後からcommit前に異常へ変化した場合は
`START_BLOCKED`となり、goalを送らない。TRANSIENT_LOCALのreadiness topic履歴だけでは起動せず、
同一process内の現在snapshotと世代を使うため、古い`true`は起動根拠にならない。
Nav2到達確認後の`start()`が`start_commit_timeout_sec`（既定2秒）以内に戻らない場合は、guard lockを
長時間占有しないよう既存Followerへshutdown requestを設定し、起動失敗としてcleanupする。

## 開発PCでの起動例

Robotや本番DDSへ接続しない隔離試験では、実Follower overlayと模擬Nav2を用意したうえで
`ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`および専用domainを使う。Launcher単体はNav2を模擬しない。

```bash
cd /home/inoue-yuki/care_patrol_ws
source /opt/ros/jazzy/setup.bash
source install/robot_integration/setup.bash
source install/setup.bash
source .venv/bin/activate

export ROS_DOMAIN_ID=167
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export ROS_LOG_DIR=/home/inoue-yuki/care_patrol_ws/log/thesis_launcher

python -m care_patrol.thesis_launcher --ros-args \
  --params-file /absolute/path/to/follower_and_guard_params.yaml
```

共有params fileではnode名を分ける。

```yaml
koko_waypoint_follower:
  ros__parameters:
    waypoint_file: /absolute/path/to/waypoints.yaml
    navigation_mode: to_pose

person_stop_guard:
  ros__parameters:
    input_mode: camera
    camera_device: /dev/v4l/by-id/C920_DEVICE
    allow_direct_camera: true
    yolo_model: /absolute/path/to/yolo11n.pt
    pause_service: /koko_waypoint_follower/set_paused
    odometry_topic: /odom/filtered
    allow_zero_odometry_stamp: false
```

実機用の確定値を入れるまで、この例を本番起動設定として使用しない。

## 状態と異常対応

| 状態 | 動作 |
|---|---|
| `WAITING_FOR_READY` | Follower未start。guardまたはNav2が未準備 |
| `READY_CANDIDATE` | 同一世代の再確認待ち。goal 0件 |
| `RUNNING` | startを1回commit済み |
| `PERSON_HANDLING` | 人物検出後の既存停止flow。ready=falseを異常扱いしない |
| `START_BLOCKED` | 起動前に人物flowまたは異常へ遷移。走行しない |
| `RUNTIME_PAUSE_REQUESTED` | guard監視喪失後、既存pause要求を1回送信 |
| `RUNTIME_PAUSE_ACCEPTED` | service受付済み。物理停止確認ではない |
| `STOP_HOLD_OBSERVED` | `/stop=true`を観測。物理停止証明ではない |
| `FAULT` | pause拒否、結果不明、service不在等。自動retry・resumeなし |

停止要求が拒否された場合は再送しない。走行開始後の異常では`FAULT`を固定し、自動で`release_stop()`を
呼ぶ終了経路へ移らない。操作者は独立した物理非常停止で安全を確保し、その後に明示的に終了する。
既存interfaceだけではpause service自体の故障、DDS断、process crash、駆動系故障に対して停止を保証できない。

### 監視ハング・停止要求の期限（2026-12-05追加修正）

- カメラreadとYOLO推論を状態lockの外で実行する。初回成功前は`monitoring_startup_timeout_sec`
  （暫定10秒）、以後は`monitoring_timeout_sec`（暫定2秒）で進捗途絶を判定する。
  5 Hzの設定周期0.2秒、過去の推論平均約75〜135 msに対する余裕を持たせた初期値であり、
  実機計測で再評価する。タイムアウトは物理停止距離の保証ではない。
- Launcherが期限超過を検知したらguardをFAULTに固定する。遅れて返るフレームを破棄し、
  人物pauseとLauncher pauseを重複させない。起動commit中に推論を開始しない従来の排他条件も維持する。
- runtime pauseの応答期限はguardの`service_response_timeout_sec`（5秒）、受理後の保持観測期限は
  `stop_confirmation_timeout_sec`（10秒）。受理後にvolatile購読を作る。`/stop=true`の鮮度は
  `stop_observation_timeout_sec`（0.5秒）で判定する。false受信・途絶・期限超過はFAULTに固定し、
  遅延応答で復帰させない。Boolにはheaderや発行元の認証がないため、物理停止の証拠ではない。
- 人物停止後は音声処理完了後も停止保持・静止観測を監視する。喪失時はSAFETY_VIOLATIONとし、再開しない。
- Pythonの他threadが実行可能であることが前提。GIL保持型のnative hang、process全体の停止、executor飢餓、
  DDSやpause経路の障害、camera close等のnative処理の完全停止には独立した物理的安全手段が必要。
  フレーム処理が戻らない場合、終了時のcamera並行解放を避けるためcleanup失敗を報告するが、
  process終了自体の保証はない。

## 終了

物理的な安全確保後のSIGINT/SIGTERM時は新しい独自停止処理を追加せず、既存Followerの`release_stop()`を使ってgoal cancel、
safety zero、stop hold、結果drain、resource解放を行う。cleanupの戻り値がfalse、または例外時は終了code
2とする。Follower cleanupが成功しても物理停止の証明ではなく、process終了時にsoftware stop lockを
解放する場合がある。実機でprocessを終了する前に、独立した物理停止へ安全を引き継ぐこと。
