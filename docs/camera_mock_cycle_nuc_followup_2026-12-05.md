# C920隔離模擬試験の停止観測失効と表示再監査

基準は `faf12678c79bbb3d4aa8dbf279770ba90259c796`。指定worktreeはdetachedで差分なし、
このセッションでは読み取り専用だった。修正と開発PC試験は同コミットを展開した
`/tmp/care-patrol-v3.6uiJoM/work` で実施した。本番mainは `699c6784`。

## 観測された事象と原因の確度

報告されたNUC試験ではC920 640×480、YOLO11n、表示上限5fps、PyTorch 2スレッドで1回停止を
確認した後、`stop evidence expired before this stop sample` を記録。要求は `[true]`、
再開0回、保存1件だった。提供された結果は85.75秒間、入力29.98fps、表示4.85fps、
定常推論4.73fps、推論p95 279.36ms・最大568.70ms、同一画像への推論結果付与25.91%。
NUCは未接続で、生のタイミング履歴は入手していない。

`faf1267` の `observe_stop` は新着の有効な通知を取り込む前に、従前の `tracker.confirmed`
を評価して異常終了する。`confirmed` は停止保持だけでなく、静止数とOdometry鮮度を含む。
同じ異常文言に到達できるのは停止/Odometryの鮮度切れ、もしくは静止数の不足など。
`safety_issue` は現在観測できている停止保持、移動、鮮度を区別するが、静止数の不足は含まない。
したがって実機のエラー文から、失効した入力や物理的な停止解除を特定できない。
開発PCの未変更 `faf1267` では、模擬停止確認後はexecutorを550ms回さず、その後新しい
停止通知を処理させると、mockは停止中のまま同じ文言でFAULTになった。
NUCでの発生原因は未確定。

コード上の別の経路は、最新の停止通知より前に生成された静止Odometryが後から届く場合。
共有trackerはOdometryの観測時刻で停止通知の鮮度を検査するため、「Odometryから見て未来の
停止通知」になり、静止数を0へ戻し得る。開発PCの順序注入試験で再現条件を確認した。

| 調査項目 | 確認内容 |
|---|---|
| executor・timer | 模擬送信、停止・Odometry購読、20ms制御tickは同じSingleThreadedExecutor上。callbackが停滞すれば、送信・受信の両方が遅れる。620msの停滞を試験で注入した。 |
| CPU・I/O | YOLO、撮影、GUI、証拠保存は別スレッド。処理資源は共有するため競合し得る。開発PC高負荷では推論鮮度不足を再現したが、NUCの停止観測失効と同じ原因という証拠はない。 |
| 時刻 | 停止はDDS source timestamp、Odometryはheader。模擬送信のheaderをシステム時計のepochに揃え、receiverでは年齢を計算してmonotonic観測時刻へ保守的に投影した。 |
| 滞留・順序 | 同種の逆順・重複、期限切れ、未来時刻、確認開始前の証拠は除外。後着の古い静止Odometryで、新しい停止通知を用いた静止数を破壊しない。NUCでの遅延、順序異常、時刻のずれの有無は未確定。 |

## 修正と安全条件

- 観測の上限は停止0.5秒、Odometry 1.0秒のまま。模擬Followerの送信周期は50ms。
- 確認済みから観測が途切れた場合、同一プロセスの模擬Followerが同じ停止イベントを所有し、
  停止中の場合だけ `RECONFIRMING` へ遷移する。再開許可、静止数、不在数を破棄し、
  遷移より後に生成した停止通知と静止Odometry 3件を要求する。既存の確認待ち期限3秒を
  使用し、期限切れでFAULT。再確認は停止サービスの再送を行わず、停止回数にも加算しない。
- 観測した有効な `stop=false`、移動または無効値のOdometry、停止所有の喪失はFAULT。
  再確認が通った後、人物不在を新たに3回確認し、担当者が改めて `C` を押すまで再開しない。
  模擬の所有権条件は実Followerへ転用できない。
- 表示では撮影後0.5秒以内の推論元画像を優先する。生画像が一度先行した場合、現在表示中の
  画像が鮮度内の間だけ推論の追いつきを待つ。期限切れまたはカメラ途絶を検出すれば、
  生画像または映像停止表示へ切り替える。枠は同一画像にだけ描画し、表示時の画像年齢を
  併記する。追加の画像キューは設けず、表示上限5fpsと推論目標5Hzを維持した。

## 診断

共有リングバッファは256レコード。送信timer・制御timer・各購読callbackの開始間隔と
実行時間、停止送信時刻、DDS source・受信時刻、callbackの壁時計、Odometry header、
観測年齢・順序・有効性、速度と静止数、状態・イベントIDを保持する。
異常または再確認開始時には直前の状態、時刻ゲート、停止・Odometry年齢、失効条件と履歴を
`events/<session-id>/diagnostic_*.json` に非同期保存する。DDSの受信時刻が実装で得られない
場合もcallback時刻は残る。正常時の診断ファイル書き込みは発生しない。

## 開発PC試験結果

| 試験 | 結果 |
|---|---|
| 模擬の最終回帰 | 71 PASS・0 FAIL・1 SKIP。既存62件と追加9件が通過。実YOLO＋実ウィンドウ試験は別実行 |
| 保存映像＋実YOLO＋実GUI、外部CPU負荷、executor停滞 | 1 PASS。1つのCPU論理コアに低優先度の外部負荷を加え、0.62秒の停滞を注入。停止／再開各2件、要求 `[true,false,true,false]`、証拠2件。記録上の最大timer間隔0.621秒 |
| より強い負荷の探索実行 | 1 FAIL。2つのCPU論理コアの外部負荷・OpenMP制限なしで推論2.17fps、推論p95 1274.21ms、要求0。新鮮な推論が得られず停止確認段階の前にFAULT。条件の違いがあるため負荷要因を単独特定していない |
| 通常パッケージ回帰 | 86 PASS・0 FAIL・11 SKIP。以下の実Follower系で別実行 |
| 実Follower＋模擬Nav2 | 7 PASS・0 FAIL・1 deselected。既知のLauncher SIGTERMケースを選択から除外 |
| 実Follower終了回帰 | 3 PASS |
| 既存guard＋実YOLO、証拠保存 | 1 PASS。通常回帰の入力を変えた再実行 |
| colcon、flake8、compileall、XML | build成功。colcon testは97件・0 errors・0 failures・11 gated SKIP。静的検査通過 |

実GUIの正常試験では、診断に停止年齢約0.634秒、Odometry年齢約0.634秒、従前の静止数3が残った。
停止0.5秒だけが期限切れの例で、回復後に改めて `C` を入力して再開した。
持続的な停止/Odometry欠落、古い証拠、停止所有喪失、明示的なfalseと移動を注入した場合は
再開を拒否した。既存のpackageソース・設定・回帰試験は基準と同一。

| 開発PCの同一合成AVI、実GUIで各15秒 | faf1267 | 修正版 |
|---|---:|---:|
| 入力fps | 30.00 | 30.00 |
| 実測表示fps（重複除外） | 4.94 | 4.80 |
| 定常YOLO fps | 5.00 | 4.98 |
| 定常推論 平均 / p95 / 最大 ms | 58.99 / 70.04 / 72.22 | 60.81 / 75.73 / 143.16 |
| 同一画像への新鮮な推論結果付与 | 70.83% | 100.00% |
| 表示画像年齢 平均 / p95 ms | 99.91 / 185.57 | 153.51 / 253.75 |
| CPUコア換算 / peak RSS KiB | 1.13 / 678208 | 1.13 / 675820 |

固定色映像による各1回の比較では、推論周期をほぼ維持しつつ同一画像の結果付与が増えた。
一方で推論元を表示する分だけ画像年齢は上がった。負荷付きの実YOLO二サイクル試験では
実測表示4.92fps、定常推論5.01fps、結果付与90.0%。いずれも開発PCと再生入力の結果で、
NUCの25.91%からの改善を直接示す値ではない。

## 差分と次回のNUC試験

| ファイル | 内容 |
|---|---|
| `tools/care_patrol_mock_cycle.py` | 観測の再確認・送信時刻判定・診断 |
| `tools/care_patrol_guard_live_trial.py` | 非同期診断保存と推論元画像の表示優先 |
| `tools/test_guard_live_trial.py` | 停止/Odometry遅延・executor停止・順序・喪失・表示・実YOLO GUI負荷試験 |
| 本報告、`CHECKPOINT.md` | 検証と再開位置 |

次回は監査後に承認されたNUCの隔離環境で、下記の構成でC920試験を行う。
`summary.json`、`diagnostic_*.json`、2件の `stop_event.json` の時刻を照合する。
再確認表示が出た場合は、停止再確認・新たな人物不在の後に `C` を押し直す。
診断では送信timerの間隔が先に延びたか、送信は継続して受信だけが遅れたか、
時刻差や順序でdiscardされたかを比較する。

```bash
source /opt/ros/jazzy/setup.bash
export PYTHONPATH="$PWD/src/care_patrol:${PYTHONPATH:-}"
export ROS_DOMAIN_ID=171 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_STATIC_PEERS
python3 tools/care_patrol_guard_live_trial.py --camera /dev/v4l/by-id/C920_DEVICE \
  --model /absolute/path/to/yolo11n.pt --output /tmp/c920_mock_v3_unique \
  --seconds 120 --enable-mock-resume --require-cycles 2
```

残存事項は、C920・NUC上の直接測定、実カメラと開発PCの再生入力の差、DDS実装による時計の
表現差、長時間負荷。実車の停止・解除は別工程。推論の鮮度や停止観測が継続的に不足する
場合は、模擬でも再開を許可しない。
