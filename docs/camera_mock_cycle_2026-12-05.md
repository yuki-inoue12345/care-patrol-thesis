# カメラ表示・人物停止・模擬巡回再開の開発PC監査

## 1. 開始時の環境とGit状態

- 開発PCは `inoue-yuki-NUC11PAHi5`、実行ユーザーは `inoue-yuki`。
- セッション開始ディレクトリは `/home/inoue-yuki/care_patrol_ws/local_repositories/care-patrol-thesis`。
  HEADとローカルの `origin/main` は `699c6784a955785cfab3a03efa0d5b4a796f15a7`。
- 指定worktree `/home/inoue-yuki/care_patrol_ws/local_repositories/care-patrol-camera-dev` は
  detached HEAD `f25c187d2e4b818d6d9fb2804ef42b8ecb1b5cc6`。
  ローカルの `origin/feature/camera-preview-performance-20261205` と一致。
  `git status --short`、`git diff`、`git diff --stat`、staged差分はいずれも空だった。
  対象の既存試験スクリプト3本はコミット済み。
- 指定worktreeとDownloadsはこのセッションで読み取り専用。対象コミットの `git archive` を
  `/tmp/care-patrol-camera-dev.hTxmJ4/work` に展開し、そこで編集・試験した。差分をアーカイブに同梱した。
- Python 3.12.3、ROS 2 Jazzy、colcon、システムOpenCV 4.6.0。実YOLO試験は既存Python環境の
  site-packagesとローカルweightsを参照した。X11表示を利用できた。開発環境から `/dev/video*` と
  `/dev/snd` は見えなかった。

## 2–5. 監査、根本原因、変更ファイル

既存guardは人物3連続で停止を1回要求し、受付後にVOLATILE購読を開始する。停車根拠は新しい
`/stop=true` と静止Odometry。状態が監視から離れるとカメラを閉じる。既存PreviewWriterは
I/Oを独立させ、停止イベントを1件だけラッチする。音声処理は停止確認後に限られ、既存Launcherは
guardのreadiness世代と監視watchdogを利用する。YAMLの既存停止条件は維持した。

従来の統合試験に実行時の型不一致があった。推論キャッシュの値は
`(frame_sequence, captured_at, DetectionObservation)` だが、表示側は `*result[2]` として
展開していた。描画は `(sequence, stamp, observation, consecutive)` を想定していたため、
構文確認だけでは見つからなかった。従来の表示は時刻差の条件で別フレームにも枠を貼れる。
新しい統合試験は型を保ったまま元フレームと一緒に渡し、同じフレームに描画する。

| ファイル | 変更 |
|---|---|
| `tools/care_patrol_guard_live_trial.py` | C920単独取得、最新画像と実YOLO、上限5fpsの単一画面、独立したイベント保存と測定 |
| `tools/care_patrol_mock_cycle.py` | 模擬Followerと連続停止・再開の状態管理。既存の検出ゲートと停止確認トラッカーを利用 |
| `tools/test_guard_live_trial.py` | 新規の隔離ROS統合・障害注入・画面・保存・終了試験 |
| 本文書 | 手順、監査、制約、測定値 |
| `CHECKPOINT.md` | 再開地点と成果物 |

既存guard、Launcher、Follower、Nav2、地図、Waypointのソースには差分がない。
独立比較用の `care_patrol_live_preview_trial.py` と `care_patrol_single_view_trial.py` も維持し、
後者から最新値メールボックスと計測関数を再利用した。

読み取り確認したFollowerの `_set_paused` は、`false` を受けると未解決Nav2 goalや
zero-settleを確認し、停止ロックを解除して現在のWaypoint indexに `_send_current_goal()` する。
停止中の `true` は所有者に関係なく `Already paused` で成功するため、停止を解除する権限の
証拠にならない。新試験はランダムな専用ROS名を生成し、同一プロセスの模擬Followerだけを渡す。
模擬サーバーはイベントIDと一回限りの許可を照合し、既存の停止や終了要求があれば解除を拒否する。
これはSetBoolへの認証追加ではない。共有ROSネットワークへの展開は対象外。

## 6–9. 状態、停止・再開条件と操作

| 遷移 | 条件 |
|---|---|
| 監視 → 停止要求 | 異なる新鮮なフレーム3件で人物。確定後、画像保存より先に要求を発行 |
| 停止要求 → 受付・未確認 | 現在の要求の成功応答。拒否・例外・期限切れで異常をラッチ |
| 受付 → 停止確認・対応待ち | 受付後の `stop=true` と静止Odometry 3件。上限は並進0.03 m/s、回転0.05 rad/s |
| 対応待ち → 再開要求 | `--enable-mock-resume`、イベントに対する明示的な `C`、新鮮な不在3観測、停止根拠と所有権が現在有効、保存成功、音声が進行中でないこと |
| 再開要求 → 受付・未確認 | 現在の要求に対する成功応答 |
| 受付 → 模擬再開確認 → 監視 | 応答より後の新鮮な `stop=false` と模擬移動Odometry。検出ゲートを初期化 |

停止保持鮮度0.5秒、Odometryの受信・header鮮度1秒を使用する。試験ではDDS source timestampを
使ってBoolの古い観測を除外し、Odometryはheaderによる順序検査も行う。service応答は既定2秒、
確認待ちは3秒を期限にする。遅延・通信エラー、停止保持喪失、カメラ・推論途絶は異常化し、
自動再送を行わない。模擬サーバーがすでに処理した要求の結果を失う場合があるため、
異常後に停止継続や再開の成功を推測しない。

不在3件は5Hzで約0.4秒にわたる別フレームの観測に相当する。入力・推論結果の撮影後鮮度は
0.5秒、観測間隔の上限は0.6秒。2周期程度の変動を吸収しつつ、途絶を不在として扱わないための
試験値である。人が残っている場合や観測不足で `C` を押すとその入力を消費して拒否し、
条件成立時に改めて押す必要がある。再開後に人物検出を無効にする時間帯は設けない。

単一の1280×960ウィンドウで現在映像、状態、信頼度、人物領域の高さ・面積比、連続数を表示する。
鮮度内かつ巻き戻らない推論元画像には枠を重ね、それ以外は最新の映像を枠なしで表示する。
撮影途絶時は停止画像で代用せず、状態と映像停止を示す。停止しても撮影と人物観測は継続する。
`Q`、Esc、ウィンドウを閉じる操作はいずれも終了。`C` は監督者の対応完了・安全確認操作で、
押しっぱなしと同イベントの連打をまとめる。録画は行わない。

イベントの画像・JSONは指定した出力先の `events/<session-id>/<event-id>/` へ保存する。
JSONは撮影・各要求・応答・確認などの時刻（同一プロセスのmonotonic秒）、検出結果、矩形、
最終状態、理由を含む。未観測項目はnull。画像I/Oは別スレッドで、保存失敗を成功扱いしない。

## 10–12、14、19. 試験とビルド

| 試験 | 実測結果 |
|---|---|
| 通常回帰 `python3 -m pytest -q src/care_patrol/test` | 86 PASS、11 gated skip。既存guard、音声、録音、画像保存、所有権、watchdog |
| 新規 `python3 -m pytest -q -s tools/test_guard_live_trial.py` | 30 PASS。独立sampleの停止2サイクルで `[True, False, True, False]`、別の画像・JSONを確認 |
| 既存guard＋実YOLO・保存動画・模擬停止service | 証拠画像と矩形の追加確認1 PASS |
| `CARE_PATROL_REAL_WAYPOINT_INTEGRATION=1 … python3 -m pytest -q src/care_patrol/test/test_real_waypoint_integration.py` | 単独の最終実行8 PASS。初回7 PASS・1 FAIL、他試験と並行した再実行6 PASS・2 FAILも記録 |
| `CARE_PATROL_FOLLOWER_MAIN_SHUTDOWN=1 … python3 -m pytest -q src/care_patrol/test/test_follower_main_shutdown.py` | 3 PASS |
| `colcon build` / `colcon test` / `colcon test-result --verbose` | 1 package build成功。97件、0 errors、0 failures、11 gated skips |
| `flake8 --config src/care_patrol/setup.cfg`、`compileall`、`xmllint`、`git apply --check` | 検査ログ参照 |

通常回帰とcolconのskipは実Follower＋模擬Nav2の8件と、実Followerの終了処理3件。
既存の実Follower試験は10月25日版の実装と模擬Nav2を利用した。実装SHA256は
`bdec94385f670b493640397cec2135fbf2bf8e0bb9d46e2f5074f47292ca1a29`。実車への接続はない。
SIGTERMのLauncher子プロセス試験は単独再試験でも開始前に失敗した。ログでは初回YOLO後の
ready直後に監視期限切れが発生し、goal 0だった。2スレッドでの一括再試験では別の
障害注入ケースで、Nav2側でgoalを受けた後にFollower側のhandleが入る前に既存assertへ到達した。
既存コード・試験条件は維持した。最後にbuildや性能計測と重ねず、2スレッドの設定で一括実行し
8件が通過した。並行実行時の失敗を解消済みとは扱わず、ログを同梱した。
通常86件・新規30件・実Follower系11件の計127件を分離実行で通過。実YOLO画像保存確認1件は
通常回帰に含まれる試験の入力を変更した再実行であり、127件には重複計上していない。

新規試験では、人物残留、不在不足、古いイベントの指示、連打、音声動作中、所有権違い、
一回停止設定、フレーム再利用と古い結果、映像途絶・エラー、推論途絶・エラー、
停止/再開サービスの拒否・timeout・遅延応答、停止/再開未確認、停止保持喪失、
Odometry途絶・旧timestamp、終了と要求の競合、画像保存失敗、同一イベント名での上書き拒否、
capture例外後の解放、遅延推論結果の破棄を確認した。GUI描画は別途実ウィンドウで測定した。
試験画像は合成フレームを使った。カメラロック競合は既存回帰を再実行した。

## 13. 性能計測

開発PCでは固定色の640×480・30fps合成AVIを使い、実YOLO11n、PyTorch 2スレッド、
OpenCV 1スレッド、入力640、目標5Hzを維持して、表示上限1および5fpsの実ウィンドウを
各19秒ずつ実行した。数値は `review/logs/gui-final-1hz.txt` と `gui-final-5hz.txt`。
表示遅延は撮影後から描画・imshow呼び出し後まで。表示FPSは増加した別フレームのみ数える。
同じ撮影フレームの新鮮な結果が付いた割合を計測した。1枚目のYOLO時間と、2枚目以降の
平均・p95・最大を分けた。CPUはプロセス全体のCPU時間/経過時間、RSSはピークKiB。
停止・再開の遅延は2サイクル統合ログの `CYCLE_MS` に記録した。

| 開発PC・合成AVIの計測 | 表示上限1fps | 表示上限5fps |
|---|---:|---:|
| 入力fps | 30.00 | 30.00 |
| 実測表示fps | 0.99 | 4.86 |
| 定常YOLO推論fps | 4.99 | 5.02 |
| 初回推論 ms | 328.89 | 391.42 |
| 定常推論 平均 / p95 / 最大 ms | 96.55 / 124.20 / 145.71 | 99.32 / 133.80 / 147.78 |
| 推論開始時の入力鮮度 平均 / p95 ms | 12.98 / 32.89 | 17.66 / 32.65 |
| 表示API付近までの遅延 平均 / p95 ms | 179.97 / 313.49 | 149.47 / 284.12 |
| 新鮮で同一フレームへの結果付与率 | 100.00% | 72.53% |
| CPUのコア換算 / RSSピークKiB | 3.68 / 673792 | 3.75 / 676624 |

この1回ずつの比較では、表示5fpsでも推論は約5Hzを維持した。CPU・メモリの長時間傾向は未計測。
模擬2サイクルでの要求→応答は停止19.92/20.18ms、再開20.14/19.88ms、
要求→確認は停止139.94/139.84ms、再開37.98/57.79ms。これらには試験用の20ms制御tickが含まれる。

ユーザー提供の実機NUC静止比較値は以下のとおり。C920 30fps、YOLO11n目標5Hz、
640×480入力、PyTorch 2、OpenCV 1スレッド。今回は実機ログを再取得していない。

| 表示上限 | 30fps | 10fps | 5fps |
|---|---:|---:|---:|
| 実測表示fps | 29.85 | 9.38 | 4.87 |
| YOLO推論fps | 2.63 | 2.83 | 4.90 |
| 平均推論ms | 348.03 | 329.75 | 133.99 |
| 推論p95 ms | 896.67 | 715.24 | 196.26 |
| 新鮮な推論結果の表示割合 | 33.4% | 35.7% | 94.1% |
| CPUコア換算 | 4.77 | 4.76 | 3.96 |
| 平均表示API付近までの遅延ms | 6.23 | 18.20 | 18.39 |

静止状態での少数回比較であり、走行中の性能や一般的な最適値の実証は範囲外。
API付近までの遅延はモニターへの表示完了時間を含まない。新鮮さの割合は検出精度や
枠が描画された比率と異なる。今回の厳密なフレーム一致率とは定義も異なる。
実機ログの所在は `~/inoueyuki_ws/care_patrol_overlay/runtime/display_benchmark_WjIgE0`。
2026年12月9日のゼミ用にはこの条件と制限を併記する。

## 15–18. 残存課題、Git差分、次の段階

実C920の映像と所有権競合、実車走行中の性能、長時間負荷、物理停止・物理再開、音声機器は
今回未検証。ネイティブcaptureやYOLOが戻らない場合は異常を表示し、終了時は待機を打ち切る。
captureは所有スレッドが閉じる。プロセス強制終了時のデバイス復旧は実機で確認が必要。
同一人物識別、Gemma、音声・録音、通知の新規連携は対象外。

Git差分・変更ファイルは `review/` の `git-diff-stat.txt`、`git-status-short.txt`、
`trial.patch` と `changed-files/` を参照。指定worktreeと本番mainの実際のstatusは空。
パッチは指定worktreeの `f25c187d` を基準に生成した。

次のNUC試験案は、まず監査後に承認された環境でC920と表示、既存ロック、5fps・推論周期を
隔離mockで確認し、続けて停止後のライブ映像、3回の不在、二つのイベントを確認する。
既存の実車停止検証は物理非常停止を用意して既存手順で別に行う。実車再開は停止所有権、
停止原因の合成、手動介入、通信途絶、非常停止との関係を別途検証・承認する段階まで保留する。

### 起動・再現コマンド

```bash
source /opt/ros/jazzy/setup.bash
export PYTHONPATH="$PWD/src/care_patrol:${PYTHONPATH:-}"
export ROS_DOMAIN_ID=171 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_STATIC_PEERS
export ROS_LOG_DIR=/tmp/care-patrol-local-ros-logs
python3 -m pytest -q -s tools/test_guard_live_trial.py
python3 tools/care_patrol_guard_live_trial.py --camera /dev/v4l/by-id/C920_DEVICE \
  --model /absolute/path/to/yolo11n.pt --output /tmp/care_trial_unique \
  --enable-mock-resume
```

モデル実行はUltralytics導入済みのPythonを使用する。保存動画による描画計測は `--camera` の
代わりに `--video` を指定する。X11が無い場合は `--headless` で描画処理までを確認できる。
既存Followerの再試験では別のLOCALHOST domainと既存overlayを使う。
