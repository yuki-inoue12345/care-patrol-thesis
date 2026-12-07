# 卒研専用Followerの隔離試験

卒研専用の `care_patrol_follower` はRenyaの `WaypointFollower` を継承する。ROSの移動・停止・地図・TFの接続先は試験用名前空間へ切り離す。自動停止解除の実装はこの隔離構成専用で、現段階では実機運用への接続機能を持たない。別のROSドメインとLOCALHOST discoveryを使用し、既存Launcher2やFollowerを試験ドメインに起動しない。

## 採用元

Renyaのローカルコミット `fb8b8089ba43a2e4eb6a32638a5b6e856466d167` に含まれる `src/robotbase_waypoint/robotbase_waypoint/waypoint_follow.py` を使用する。SHA-256は `259989ea5765f88379dbe3780549ebcfdc1be5d9329704601cf58fad6f0466a8`。実行時にも同じハッシュを照合する。`robotbase_waypoint`の補助モジュールと `robotbase_bringup` のBehavior Treeを同じコミットからビルドする。

比較した中チャレ側は `374dcdbc273349fe449dd56fa2e3ca680b3479fa` の `robot_ws/src/robotbase_waypoint/robotbase_waypoint/waypoint_follow.py`。SHA-256は `b1c61d495d904dcc6a1368128218a13d8dc9a3b21893da00cb38cf784123cf54`。Renya側を採用した根拠はLauncher2の実際の起動経路、両Nav2 actionの対応、地図切替とエレベーターの停止競合を明示している点。中チャレ側固有のAR向けreference stateは依存しない。卒研試験用のルートは静的地図の通常Waypointに限定し、`person_area`、地図切替、エレベーターありのルートは起動時に拒否する。既存FollowerのWaypointsと `person_area` の仕様は元のパッケージに残る。

## 構成

```mermaid
flowchart LR
  Source["C920 / 保存映像"] --> Camera["卒研Camera<br/>YOLO・表示・証拠保存"]
  Camera -->|"連続観測・Cキー・故障"| Follower["卒研専用Follower<br/>RenyaのWaypoint・Goal管理"]
  Follower -->|"停止確認・イベント状態"| Camera
  Follower -->|"Nav2 Action / Cancel"| Mock["模擬Nav2"]
  Follower -->|"試験専用の停止ロック"| Mock
  Mock -->|"模擬Odometry・Action応答"| Follower
  Follower -->|"状態heartbeat"| Mock
  Operator["監督者"] -->|"Cキー"| Camera
  Operator -->|"手動停止理由"| Follower
```

### 流用部分と卒研側の判断

- Renyaの `_set_paused(True)` と `_continue_manual_pause()` が現在のindexを保持し、古いGoalの状態遷移を無効化する。ゼロ出力、停止保持、所有Goalのキャンセルは既存コードが担う。卒研側は既存 `GoalRecord` の `resolved` とキャンセル応答のUUID照合結果を使う。
- `_goal_feedback()`、`_goal_result()`、`_advance()`、`_complete_or_loop()` を継承する。検出による停止と再開には `_advance()` を呼ばず、新しいGoalは `_send_current_goal()` で現行indexから送る。再開の際は新しいGoalの受理まで停止を保持するため、Renyaの `_set_paused(False)` は使わない。
- 人物探索からは `_activate_person_search()`、`_finish_person_search()` の通知境界と、`_cancel_finished()`、`_cancel_result_finished()` の受付・終端の分離を採用する。既存Bool探索インターフェースの呼び出しは行わない。Waypoint到着と停止要求が競合して既存pauseが受理できない場合は `_invalidate_cancel_transition()` と `_ensure_cancel_requested()` を使い、異常停止へ移行する。
- 卒研の `StopConfirmationTracker` を再利用する。Follower受理後の停止通知と、新鮮で異なる静止Odometry 3件を照合する。停止通知は送信時刻と受信済み系列で検証する。静止基準は卒研既存値の 0.03 m/s、0.05 rad/s。停止通知は0.5秒、Odometryは1秒まで。いずれも試験内の設定で、実車での停止距離や安全性を表す値ではない。
- 起動世代とCamera世代を固定し、連続する3件の人物観測でイベントを発火する。イベントIDはCamera世代と推論結果番号を結合する。停止後の不在3件と新しいCキーに紐づく完了だけを受理する。外部の手動停止理由がある間は解除できない。手動停止理由の解除だけで走行を開始する経路は用意しない。
- 古い画像、結果番号欠落、長い間隔は連続数を無効化する。結果が1秒届かない場合、人物イベントの停止保持が確認できているときだけ3秒の回復待ちに入る。この3秒はv4の模擬案から継承した試験値。回復の新鮮な3件を受け付けた後、別の不在3件と新しいCキーを必要とする。撮影から0.5秒の鮮度上限は変えない。カメラ故障、停止観測途絶、移動、巡回中・再開処理中の有効結果途絶は異常として停止を保持する。
- 終了時はRenyaの `release_stop()` で所有Goalのキャンセルを排出する。既存コードの解除を遮断するため、上流ログは解除未確認を表示し得る。専用Followerの `owned goals drained; private stop lock retained` は、所有Goalの排出結果と停止ロック維持を示す。

## ROSインターフェース

全て次の表では `$TRIAL_NS` 以下。JSONの制御用topicは `std_msgs/String`、Reliable・Volatile・深さ10。両プロセスは同一マシンのmonotonic時刻を検証する。別ホストでの時刻同期を仮定した設計ではない。

| 接続先 | 型と契約 |
|---|---|
| `person/input` | 共通フィールドは `kind`、`generation`、`camera`、`sent`。観測は `sequence`、`capture`、`present`、`event`。完了は現在の `event`、`window`、`sequence` を返す。故障は `reason`。 |
| `person/status` | `generation`、`event`、`phase`、`window`、`sequence`、`absent`、`index`、`manual_hold`、`reason`、`sent`。約10Hzで更新。 |
| `care_patrol_follower/set_paused` | `SetBool`。監督者の手動停止理由を設定または消去する。人物イベントの解除権限を付与しない。 |
| `stop`、`unused_zero` | Renyaの停止 `Bool` とゼロ `Twist`。どちらもReliable・Volatile・深さ10。模擬Nav2は前者だけを使う。 |
| `odom` | 模擬 `nav_msgs/Odometry`。購読はSensor Data QoS。模擬Nav2は50msごとに送信する。 |
| `navigate_to_pose`、`navigate_through_poses` | Renyaが使用するNav2 action。試験は一度にどちらか1つ。 |
| `tf`、`tf_static`、`route_markers` | Renyaが参照・表示する試験用TFとWaypointマーカー。 |

## 次回のNUC隔離試験

以下は承認後にNUCで行う手順。開発PCでも同じ隔離方法を使う。ドメインは他の用途と重複していないものを選ぶ。

1. 適用確認済みパッチを基準 `c3c247c3d7b570c524953afaf6eb9b6dd88a79c3` の別のコピーに適用する。固定版Renyaの `robotbase_waypoint` と `robotbase_bringup`、卒研の `care_patrol` を独立したinstallにビルドする。暫定v4の作業コピーには適用しない。
2. 3端末の各々でROS Jazzyと隔離installをsourceする。最初の端末で試験ごとに1回だけ `TRIAL_NS=/care_patrol_trial_$(python3 -c 'from uuid import uuid4; print(uuid4().hex[:12])')` を発行し、他の端末へ同じ値を設定する。

```bash
export ROS_DOMAIN_ID=173 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_STATIC_PEERS ROS_DISCOVERY_SERVER
export TRIAL_NS=/care_patrol_trial_012345abcdef  # 毎回生成した名前に置換
# 端末1
python3 tools/care_patrol_mock_nav2.py --namespace "$TRIAL_NS" --mode to_pose
# 端末2
ros2 run care_patrol care_patrol_follower \
    --namespace "$TRIAL_NS" --waypoints src/care_patrol/config/isolated_follower_waypoints.yaml \
    --mode to_pose --loop
# 端末3
python3 tools/care_patrol_follower_camera.py --namespace "$TRIAL_NS" \
    --camera /dev/v4l/by-id/C920_DEVICE --model /absolute/path/yolo11n.pt \
    --output /absolute/path/isolated_evidence
```

3. 開始前に同じ試験ドメインのROSグラフを確認する。対象のNav2 actionを持つのは `care_patrol_mock_nav2` のみ。C920は共有Cameraや既存アプリと同時に開かない。人が映るまでに、初回推論成功・連続した新鮮な不在観測後に初回Goalが送られることを確認する。
4. 人物検出後に停止要求と停止確認の区別を確認する。不在になってからCキーを押し、同じ未通過WaypointへのGoal受理と停止解除を確認する。新しいイベントでも繰り返し、画像・JSONを個別に確認する。`--mode through_poses` に両端末を変更した試験も行う。
5. Camera故障、通信途絶、手動停止、操作終了は通常系と別に記録する。Camera終了後はFollowerの停止保持を確認してから、Follower、最後に模擬Nav2を停止する。停止解除は模擬Nav2の専用トピックに限る。

共通 `/stop` はRenyaのBLEゲートウェイや移動ツールからも発行される。現在のPython受信メタデータとROSグラフでは、実車で同時発行元がある場合に解除権限を証明できない。模擬Nav2のheartbeat監視はFollower停止時の**模擬**ラッチとGoal中止を検証するためのもの。実車の独立監視、ドライバの停止挙動、物理非常停止、停止距離は別途確認が必要。

## 操作用プレビュー

Cameraの初期映像表示領域は1280×960。タイトルバーなどの外枠はOSが付加する。取得画像は640×480、推論目標5Hz、表示更新は最大5fps。日本語表示はPillowとNoto Sans CJKなどの日本語フォントを使用する。標準のフォントが見つからない環境では `--font /path/to/font.ttc` を渡す。ヘッドレス時はフォントファイル不要。

- 初回起動時はカメラ、推論と模擬Nav2を待つ。画面の検出人数が「—」の場合は新鮮な推論結果がなく、0人とは区別する。
- 停止確認後の人物不在回数は0/3〜3/3で表示する。「Cキーで再開可能」が出たらCを押す。停止経過は最初の停止確認からの時間で、認識回復中も継続する。
- Cの表示は送信、Followerの受付または拒否、Goal受理後の巡回再開を区別する。受付不可の場合、停止未確認、人物が映っている、手動停止中、証拠保存待ち、観測の更新などの理由が表示される。受付結果が不明な場合に自動再送は行わない。
- 停止確認・再開の回数はFollowerの状態遷移が更新する。Cを連打しても回数は増えない。各3回で画面に試験成功を表示する。
- Q、Esc、ウィンドウの閉じる操作またはCamera端末のCtrl+Cで試験を終了する。各試験ディレクトリの `trial_summary.json` と標準出力で停止・再開回数、目標到達、操作終了の受付有無、異常理由を確認する。
- Cameraの終了通知を現行Followerが受け取った場合は `trigger=operator_exit` と記録する。その後Followerを停止し、最後に模擬Nav2を停止する。上流Renyaの `Shutdown unconfirmed` は、保持中に解除を発行しない場合も出る。専用Followerの `all owned goals drained; private stop lock retained` と未解消Goal・I/O異常の行を併せて確認する。

状態通知にはFollower世代に対応した `stops_confirmed`、`resumes_confirmed`、`held_since`、`waypoint`、`completion_blocker` を加えた。完了通知に任意の試行ID `attempt` を付けると、状態通知の `completion_ack` に同じIDと結果が返る。既存の停止確定、新鮮な不在3観測、イベント、完了窓、正確な推論番号、Goal受理の判定を維持する。

> 2026-12-06追記: 現在の候補設計は [person_area_adapter_review.md](person_area_adapter_review.md) を参照。この文書は旧pauseベースの隔離試験の記録。
