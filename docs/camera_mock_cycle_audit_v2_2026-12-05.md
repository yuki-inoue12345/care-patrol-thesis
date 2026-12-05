# カメラ・模擬巡回再開 再監査

対象は `care-patrol-camera-review-20261205.tar.gz`（SHA-256
`e55d9a1377a26709511fe6f78a82c940613da0517f2925985eaf163070bab852`）。
アーカイブ内のチェックサムを照合し、今回の開始時点で展開元の変更5ファイルと
`/tmp/care-patrol-camera-dev.hTxmJ4/work` がすべて一致した。試験worktreeの基準は
`f25c187d2e4b818d6d9fb2804ef42b8ecb1b5cc6`。

## 修正と再現試験

| 指摘 | 原因と修正 |
|---|---|
| 再開中の異常 | 以前はFAULTへ遷移するだけで、実行された停止解除を戻せなかった。模擬サーバー自身の処理結果と、クライアントから見た応答・確認を分離した。異常時は未処理許可を破棄し、同イベントの解除が実行済みなら復帰の停止要求を一回だけ発行する。 |
| 途中の推論上書き | 以前はカメラの連続しないフレーム番号しか判定できなかった。最新値メールボックスの発行通番を推論結果番号として使い、欠落・逆順・古い結果・入力途絶で不在と人物検出の連続回数を破棄する。カメラ間引きは推論通番に影響しない。 |
| 期限と鮮度 | 以前は制御tickがサービス時刻に間に合う前提で、受信時刻が観測を延命できた。サービス実行側でも期限、イベントID、一回限りの許可、終了要求、最新結果と停止根拠を再確認する。停止通知はDDS source timestamp、Odometryはheaderの受信時点の遅れをmonotonic時刻へ差し引いて保存する。 |
| 成功判定 | 以前は通常終了だけを判定した。`--require-cycles 2` では停止確認・再開確認の正確な件数、要求順、別IDの完了JSONと非空の証拠画像、異常がないことを検証する。 |

再開の扱いは以下の通り。JSONの `resume_outcome` と `mock_resume_execution` は別項目である。

| 再開段階 | 動作 |
|---|---|
| 未処理 | 許可破棄。後から届く解除要求は拒否される。 |
| 拒否 | 拒否を記録し、その要求は終了。 |
| 模擬解除を実行済み、確認待ち | 人物再出現、入力・推論の異常、終了、通信異常などで解除後なら専用mockへ `True` を一回発行。 |
| 応答不明 | 成功にも失敗にも推定せず、`False` の再送はしない。mock内部で同イベントの解除済みと判明した場合に限って一回の復帰停止を実行する。 |
| 模擬再開確認済み | 受付後の解除通知と、さらに新しい移動Odometryを確認した段階でサイクルを完了する。次の人物は通常の3連続検出で別イベントとして扱う。 |

復帰停止は要求・受付・確認を `recovery_*` に別々に保存し、受付だけでは確認済みにしない。
受付後の新しい停止通知と静止Odometry 3件で確認する。失敗時は未確認の異常で終了し、
復帰停止の再送は行わない。終了時は再開処理中の復帰操作にだけ期限付きの処理時間を確保する。
復帰した場合も元の異常があったため、統合試験は失敗のままとする。

## 試験手順

以下は開発PCの隔離実行。実Followerは既存回帰だけで使用し、模擬巡回試験の再開要求先は
同一プロセス内で生成するmockである。

```bash
source /opt/ros/jazzy/setup.bash
export PYTHONPATH="$PWD/src/care_patrol:$PWD/tools:${PYTHONPATH:-}"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export ROS_LOG_DIR=/tmp/care_patrol_trial_ros_logs
unset ROS_STATIC_PEERS
ROS_DOMAIN_ID=171 python3 -m pytest -q -s tools/test_guard_live_trial.py
ROS_DOMAIN_ID=173 python3 -m pytest -q src/care_patrol/test
```

新規試験は次を含む。

- 未処理・実行済み・受理応答済みの各時点での人物再出現、カメラ・推論異常、終了、通信異常。
- 復帰停止の拒否、応答不明、受理済みだが観測未確認。模擬再開や復帰要求を重複させない。
- 制御tickより先に実行される期限切れcallback、異なるイベントID、未評価の新推論結果。
- 不在→人物あり→不在→不在で人物ありを上書き、人物連続側の逆パターン、
  逆順・古い推論、正常なカメラ間引き、遅延・重複停止観測。
- 実際のcapture・predictスレッド、ROS executor、模擬サービス、EventJournalを同時に稼働。
  入力と検出器は合成、キーとHighGUI呼び出しは試験用に置換し、GUI描画と制御本体は通した。
  完了2サイクル、1サイクルでの終了、不検出での性能・統合判定の違い、証拠画像欠落を検証した。

## 変更ファイル・成果物

- `tools/care_patrol_mock_cycle.py` ― 再開・復帰の境界、要求期限、証拠鮮度、推論通番。
- `tools/care_patrol_guard_live_trial.py` ― 厳格な合格条件、終了時の待機、合格結果JSON。
- `tools/test_guard_live_trial.py` ― 追加の異常注入とスレッドを通した統合。
- 本報告と `CHECKPOINT.md` ― 監査・再現・再開位置。

アーカイブの `review/since-v1.patch` は前回版からの差分、`review/cumulative.patch` は
基準コミットからの完全パッチ。変更ソースと実行ログを同梱する。

## 回帰・計測結果

| 2026-12-05 開発PC | PASS | FAIL | SKIP |
|---|---:|---:|---:|
| 模擬統合・異常系（前回30件を含む） | 62 | 0 | 0 |
| 通常パッケージ回帰 | 86 | 0 | 11 |
| 実Follower＋模擬Nav2を有効化した回帰 | 7 | 1 | 0 |
| 既存実Followerの終了処理 | 3 | 0 | 0 |
| 既存guardの保存動画・実YOLO・証拠保存の単独再実行 | 1 | 0 | 0 |
| colcon test（通常回帰の再実行） | 86 | 0 | 11 |

通常回帰でskipされた11件は、実Follower系の行で別実行した。独立件数では159件中、
158 PASS、1 FAIL。既存guardの単独再実行とcolcon testは重複計上していない。
既存Launcher子プロセスのSIGTERM試験は、今回も期限内のNav2 goalが0件で通過しなかった。
前回の記録でも同じ試験がgoal送信前に失敗している。既存の `src/care_patrol` 全体を基準コミットと
照合し、Launcher本体・テスト条件を含め差分がないことを確認した。
さらに未変更の `f25c187d` を新規展開した対照の単独実行も1 FAIL（20.98秒、goal 0件）。
対照実行は独立件数に含めず、今回の変更以外でも再現した証拠として保存した。
colcon build、flake8、compileall、XML、パッチ検査はログを参照。

合成AVIと実YOLO11nの15秒の性能モードでは、入力30.00fps、表示4.86fps、定常推論4.89fps
（平均104.22ms、p95 146.25ms）だった。撮影・YOLO・表示の設定値は前回どおり。
合成入力と試験用検出器を使用したスレッド統合の測定値とは区別する。

## 残存リスクと次のNUC隔離模擬試験

同一プロセスのmock内部でのみ停止解除の実行を照合できる。既存FollowerのSetBool応答では
停止所有権や実行結果不明時の状態を確定できない。GUIを閉じるかCtrl-Cで終了した場合の
処理は期限付き。プロセス強制終了やexecutor停止では復帰を確認できない。C920実映像と
実車の応答は未検証。推論結果の欠落時は連続条件をやり直すので、負荷が高いと模擬停止・
再開の成立が遅れることがある。

次のNUC試験は承認済みの隔離実行環境で、C920の所有権とby-idを確認し、本番のROSから分離した
domain 171・LOCALHOSTで実施する。`--enable-mock-resume --require-cycles 2` を有効にし、
映像から人物がいなくなったことを監督者が確認してから `C` を押す。2回分の完了JSONと
画像、4件の要求順序、終了コードを照合する。次に1サイクルで終了と人物不在のまま期限切れを
試し、厳格モードの失敗を確認する。復帰異常系は開発PCの注入試験と模擬Followerのみを使用する。

```bash
export ROS_DOMAIN_ID=171 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_STATIC_PEERS
python3 tools/care_patrol_guard_live_trial.py --camera /dev/v4l/by-id/C920_DEVICE \
  --model /absolute/path/to/yolo11n.pt --output /tmp/care_patrol_c920_mock_unique \
  --seconds 90 --enable-mock-resume --require-cycles 2
```
