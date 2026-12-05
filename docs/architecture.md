# 介護施設向け巡回システム構成

## 目的と現在の範囲

2026年12月3日現在の実装目標は、既存Waypoint自律走行中にC920映像からYOLOで人物を
検出し、既存pause serviceで停止状態を確認した後、固定音声で声をかけ、返答音声を
WAV保存する単一イベントを完成させることである。

`person_stop_guard` と停止後interactionは卒研専用パッケージ内へ実装済みである。
保存動画＋実YOLO＋模擬停止service、模擬再生・録音までを開発PCで確認し、実機走行、
本番Waypointへの停止要求、実音声機器は未実施である。

## 現在の構成

```text
Logitech C920
    │  OpenCV/V4L2（1プロセス・1 capture owner）
    ▼
care_patrol/person_stop_guard（卒研専用ノード・実装済み）
    ├─ latest frame
    ├─ YOLO person class (class id 0)
    ├─ 連続検出による確定判定
    └─ std_srvs/srv/SetBool: data=True
              │
              ▼
/koko_waypoint_follower/set_paused（既存）
              │
              ▼
既存Waypoint Follower → Nav2 goal cancel / 安全停止 / manual pause維持
              │
              ▼
       /stop=true ＋ 静止Odometry
              │
              ▼
職員判定接続点（disabled / 開発用confirmed_test）
              │
              ▼
ローカル固定WAV → cvlc完了監視 → ALSA録音 → WAV検証・保存
```

新規ノードは停止要求のservice clientに限定する。画像topicや速度指令をpublishせず、既存Waypoint Followerの停止経路を利用する。

## 責務の境界

| 構成要素 | 責務 | 変更方針 |
|---|---|---|
| 既存Waypoint Follower | Waypoint走行、Nav2 goal管理、pause時のcancelと停止維持 | 変更しない |
| `person_stop_guard` | C920/動画取得、YOLO人物判定、debounce、pause要求、停止確認ラッチ、readiness公開 | 実装済み。実機確認は未実施 |
| `audio_interaction` | 職員判定接続点、固定WAV再生完了監視、返答録音、WAV検証 | 実装済み。実音声機器は未確認 |
| `thesis_launcher` | Follower生成、guard準備gate、start一回化、走行後guard異常時pause | 実装済み。実機は未確認 |
| Camera V7資産 | YOLO person限定検出、カメラopen、所有権設計の参照 | 必要最小限だけ移植。直接importしない |
| Nav2・センサー設定 | 走行・自己位置・センサー処理 | 変更しない |

## 停止シーケンス

1. 既存Waypoint Followerが通常走行する。
2. `person_stop_guard` がC920を単独でopenし、フレームをYOLOへ渡す。
3. person classを設定回数連続で検出したときだけ、人物検出を確定する。
4. `/koko_waypoint_follower/set_paused` のservice利用可能性を非同期に確認する。
5. `SetBool.Request(data=True)` を非同期送信する。
6. `success=true` を受けたら「受付済み・停止未確認」とし、同一イベントでの要求連打を止める。
7. 成功応答後にVOLATILE QoSで `/stop` とOdometryの監視を開始する。受付前の観測は破棄する。
8. 受付後の現在の `/stop=true` と静止Odometryの連続観測後だけ「停止確認済み」とする。
   `/stop=false`、移動、受信鮮度切れでは静止蓄積を破棄する。Odometry受信またはheader時刻の
   間隔切れでも連続回数を破棄し、重複・逆順headerはsampleとして数えない。
9. 検出が消えても停止を解除せず、`data=False` は送らない。
10. `person_check_mode=disabled`なら声かけを禁止して待機する。
11. 開発試験で`confirmed_test`を明示した場合だけ固定音声を1回再生する。
12. playerの終了status 0を確認後、設定時間だけマイク録音する。
13. 音声中も停止保持とOdometryを監視し、喪失時は音声処理を中断する。
14. `.wav.part`のPCM形式、sample rate、channel、sample width、duration、header宣言量と
    実読込PCM bytesを検証し、成功時だけ`.wav`へrenameする。停止状態は維持する。

将来のGemma職員判定は10と11の間に追加する。判定のない本番実行を成功扱いしない。

## 状態と異常時方針

| 状態 | 意味 | 遷移条件 |
|---|---|---|
| `MONITORING` | C920/保存動画監視中 | 連続人物検出で `WAITING_FOR_SERVICE` |
| `WAITING_FOR_SERVICE` | 人物検出をラッチし、pause service discovery待ち | service利用可能で `REQUEST_SENT`、timeoutで失敗 |
| `REQUEST_SENT` | pause service応答待ち | 成功で `REQUEST_ACCEPTED_UNCONFIRMED`。timeout時は結果不明として再送しない |
| `REQUEST_ACCEPTED_UNCONFIRMED` | 要求受付済み、停止観測不足 | `/stop` と静止Odometryの確認で `STOP_CONFIRMED` |
| `STOP_CONFIRMED` | 停止保持と静止を観測済み | 自動遷移なし。再開要求は送らない |
| `SAFETY_VIOLATION` | 音声中に停止保持、静止、観測鮮度を喪失 | 音声を終了し、自動再開しない |
| `FAULT` | カメラ、YOLO、service等の継続不能 | エラーを明示し、走行再開要求は送らない |

停止状態とは別にinteraction状態を持つ。

| interaction状態 | 意味 |
|---|---|
| `waiting_for_stop` | 停止確認前。音声処理は禁止 |
| `person_check_required` | 職員判定未実装のため安全側で停止 |
| `prompt_playing` | test条件で固定音声を1回再生中 |
| `recording` | 再生完了後、返答を録音中 |
| `completed` | WAV検証・保存完了。返答の存在は未判定 |
| `playback_failed` / `recording_failed` | 異常終了。正常完了扱いにしない |
| `safety_aborted` | 停止安全条件喪失により再生・録音を中断 |

serviceが見つからない、応答が失敗する、またはtimeoutした場合は「停止成功」と記録しない。重複要求を避けるため同じ検出イベントでは再送しない。実機安全確認時には人物検出とは独立した非常停止手段を用意する。

## 安全な起動構成

readiness topicは状態通知であり、既存Followerを停止させるinterlockではない。既存Followerは
constructorでpause serviceを生成し、`start()`で初回goalを送る。この順序は開発PCの実Follower
試験で確認済みで、service生成だけの状態からguardがreadyになれるため循環待ちは発生しない。

実装済み卒研専用Launcherは次の順序を強制する。

1. Follower nodeを生成しexecutorでspinするが、`start()`は呼ばない。
2. guardを起動し、現在のready世代とNav2 Action到達性を待つ。
3. 同一世代を二度確認し、guard lock内の最終確認後だけFollowerの`start()`を1回呼ぶ。
4. 起動前の人物検出、ready変化、異常・終端時は走行を開始しない。
5. 走行後の人物flowは正常停止処理へ任せ、それ以外のguard喪失は既存pause serviceへ1回要求する。

現行のFollower executableはnode生成直後に`start()`を呼ぶため、この条件を満たさない。既存
Follower/既存Launcherは変更していない。卒研用途では専用Launcherを使用するが、これも物理非常停止
相当ではなく、実機検証前の構成を安全な本番運用とは扱わない。

## 次の検証段階

次はC920映像＋C920マイク＋スピーカーを停止車体/模擬serviceで確認し、その後に
READ-ONLYのROS interface確認、安全設備上での停止機構単体試験、YOLO停止、声かけ、
録音の順に段階実施する。走行再開、Gemma判定本体、人物同定、UI、複雑なtrackingは
対象外である。実行条件は [person_stop_guard.md](person_stop_guard.md)、実機試験手順は
[real_robot_validation.md](real_robot_validation.md) に記載する。

## ワークスペース

```text
care_patrol_ws/
├── docs/
├── src/
│   └── care_patrol/
│       ├── care_patrol/
│       ├── resource/
│       ├── package.xml
│       ├── setup.cfg
│       └── setup.py
├── build/      # colcon生成物
├── install/    # colcon生成物
└── log/        # colcon生成物
```

基本手順は次のとおり。

```bash
cd ~/care_patrol_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select care_patrol
source install/setup.bash
```
