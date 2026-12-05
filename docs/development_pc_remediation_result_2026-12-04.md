# 修正後 開発PC試験結果 2026-12-04

## 試験区分

### 模擬・開発PC試験

- pure Python state machine / fake subprocess
- 保存動画、fake detector、mock pause service、mock `/stop`、mock Odometry
- 変更禁止の実Follower＋mock Nav2
- 実YOLO＋保存動画
- ALSA `null`（物理マイクではない）

### 物理実機試験

未実施。C920映像、C920マイク、スピーカー、NUC、実Nav2、実車体、停止距離、
本番ROS serviceは使用していない。

## 結果

| 区分 | 結果 |
|---|---:|
| standard pytest | 44 passed |
| 実Follower統合 | 4 passed |
| Follower main lifecycle | 3 passed |
| 分離実行合計 | 51 passed、0 failed、0 skipped |
| colcon test（integration無効） | 51 collected、44 passed、7 skipped、0 failures |
| configured flake8 | PASS |
| compileall | PASS |
| package.xml xmllint | PASS |
| git diff --check | PASS |
| colcon build | 1 package PASS |

44件の内訳はaudio 15、stop tracker/camera 14、保存動画＋mock ROS 15である。
実Follower 4件は従来3件に、Follower `start()`前readiness試験1件を追加したもの。Follower main
3件はSIGINT確認済みcancel、SIGTERM確認済みcancel、SIGTERM未確認cancelである。

前回成功した31件はすべて再実行対象に含まれ、引き続きPASSした。追加20件を含めて51件となった。

## 追加異常系

| 条件 | 期待結果 | 結果 |
|---|---|---:|
| `/stop=true → false → 静止Odometry` | 未確認、sample 0 | PASS |
| false後にtrueを再受信 | 古い静止sampleを再利用しない | PASS |
| prompt中stop喪失 | subprocess close、safety violation | PASS |
| recording中stop喪失 | subprocess close、safety violation | PASS |
| prompt中に移動 | safety violation | PASS |
| 停止確認後Odometry途絶 | safety violation | PASS |
| playback hang | terminate/kill/wait、failed | PASS |
| recording hang | terminate/kill/wait、`.part`維持 | PASS |
| terminate例外 | kill/waitとrecorder closeを継続 | PASS |
| camera read失敗 | ready=false、terminal | PASS |
| 初回YOLO失敗 | ready=false、fault | PASS |
| pause service不在 | ready=false、service unavailable | PASS |
| 入力終了・拒否後 | ready=false | PASS |
| WAV形式不一致 | final `.wav`を作らない | PASS |
| 録音途中timeout | `.wav.part`のみ、正常結果なし | PASS |
| 正常部分WAV | 検証後にfinalへrename | PASS |

## 実Follower契約とreadiness

参照した開発PCoverlayのFollowerではpause serviceをconstructorで生成し、走行goalは`start()`で
初めて送る。`/stop` publisherはRELIABLE/VOLATILE/KEEP_LAST 10で、manual pause中は0.1秒timer
ごとにtrueを再送する。

Follower nodeをexecutorへ登録し、`start()`を呼ばない状態でguardの初回frame、YOLO、service
discoveryを満たしてready=trueになることを確認した。goalは0件のままだった。

## 実YOLO保存動画＋実Follower＋mock Nav2

- 4 passed in 8.14s（readiness pre-start試験を含む）
- person count 2、max confidence 0.8877987
- frames processed 3
- request → stop confirmed 0.731秒
- cancel拒否では`REQUEST_ACCEPTED_UNCONFIRMED`
- blank video 20 framesではpause request 0

数値はpytest、ROS harness、model loadを含む開発PC値であり、NUC定常負荷ではない。

## ALSA null

実`/usr/bin/arecord`をALSA `null`へ接続し、1秒、16 kHz、mono、16-bit、32,000 data bytes、
PCM/NONEを検証した。process return code 0、final `.wav`あり、`.wav.part`なしを確認した。
`null`は物理C920マイクではなく、実時間の音質・S/N・device抜去試験ではない。

## 未実施

- C920映像、C920マイク、実スピーカー、実10秒録音、音量、S/N、ハウリング
- NUC上のmodel load、CPU/GPU、メモリ、温度、長時間運転
- 実Nav2、実車体、物理停止、停止距離、本番service
- 卒研専用Launcher本体、GUI、Gemma職員判定
