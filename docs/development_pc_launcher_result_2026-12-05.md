# 2026-12-05 開発PC隔離再検証結果

## 試験範囲

開発PC内だけで実行した。ROS discoveryは`LOCALHOST`、専用domainを使用し、実機NUC、本番ROS service、
既存Robot、中之島環境へ接続していない。実Follower sourceは変更せず、模擬Nav2、保存動画、mock音声、
mock cameraを使用した。

## 結果

| 区分 | 結果 |
|---|---|
| 通常unit/mock統合 | 59 passed |
| 実Follower＋模擬Nav2＋保存動画/実YOLO | 6 passed |
| 実Follower main SIGINT/SIGTERM lifecycle | 3 passed |
| 分離実行合計 | 68 passed、0 failed、0 skipped |
| colcon test（実統合gate無効） | 68 tests、59 passed、9 skipped、0 error/failure |
| colcon build | 1 package成功、`person_stop_guard`と`thesis_launcher`をinstall |
| flake8 / compileall / XML / YAML / diff check | PASS |

前回の51件はすべて再実行してPASSした。今回17件を追加した。

- Odometry gap、重複・逆順header、古いheader鮮度: 3件
- headerを保ったPCM途中切断とpartial非昇格: 2件
- zero stampの実機既定拒否/mock明示許可: 1件
- Launcher純粋状態機械: 9件
- 実Follower＋模擬Nav2 Launcher統合: 1件
- Launcher実process SIGTERM cleanup: 1件

## Launcher実Follower統合

10月25日版実Followerを変更せず、模擬`NavigateToPose`、timestamp付き模擬Odometryと組み合わせた。

- guard初回推論前: Follower goal 0件、start count 0
- guard readyとNav2到達後: `Follower.start()` 1回、goal 1件
- start後にguard faultを注入: 既存`set_paused(true)` 1回
- Nav2 cancel: 1回
- Follower manual pause: true
- `/stop=true`: Launcherで観測
- 追加goal、自動resume、独自速度指令: なし
- Launcher SIGTERM: Nav2 cancel、`/stop=true`、cancel result、`/stop=false` release、終了code 0

人物検出停止の既存実Follower統合、cancel拒否時の停止未確認、blank動画要求なしも再度PASSした。

## 再現試験

Odometryは静止2件後に2秒途絶させ、新しい静止1件を入れてもcountが1で停止未確認となった。
header timestampの重複・逆順はcountに入らず、古いheaderを繰り返しても受信鮮度を延長しなかった。

WAVは16 kHz、mono、16-bit、10秒の正常headerを保持したまま244 bytesへ切断した。header宣言は
320,000 PCM bytes、実読込は200 bytesであり、`truncated or inconsistent`として拒否した。
同じ切断を録音partialに適用しても正式`.wav`は生成されなかった。

## 物理試験との区別

今回実施していないもの：C920実映像、C920 microphone、実speaker、実機NUC、実Nav2、車輪、motor、
停止距離、実ネットワーク、物理非常停止、施設環境、録音内容の聴覚確認。模擬試験PASSを物理停止、
本番安全性、非常停止同等性の証明として扱わない。
