# 最終監査指摘 修正後監査 2026-12-04

## 判定

2026-12-04の最終監査で指摘したHIGH 2件、MEDIUM 3件は、開発PC上のソース、模擬ROS、
実Follower＋模擬Nav2試験の範囲で解消した。既存正常系31件を含む分離実行51件は全件PASSした。

この判定は物理実機の合格を意味しない。C920、実マイク、実スピーカー、NUC、実Nav2、
物理停止距離は未試験である。また現行Follower executableはguard readinessを待たずに走行を
開始するため、卒研専用Launcherが完成するまで安全な本番起動構成とは扱わない。

## 指摘5件の再監査

### 1. HIGH 停止確認の履歴ラッチ: 解消

- `/stop=false`で停止保持、静止sample、Odometry鮮度を無効化する。
- `false`後の`true`は新しい静止Odometryなしでは再確認しない。
- `/stop`はmonotonic受信時刻、Odometryはheader時刻とmonotonic受信時刻を管理する。
- 既存Followerの`/stop`契約をsourceで確認した。QoSはRELIABLE/VOLATILE/KEEP_LAST 10、
  manual pause中は0.1秒周期で`true`を再送する。5発未受信に相当する0.5秒を設定した。
- 声かけ・録音中の`false`、移動、`/stop`途絶、Odometry途絶で音声を中断し、
  `safety_violation` / `safety_aborted`として記録する。
- 自動再開と速度指令は追加していない。

再現試験: `true → false → 静止Odometry`、`false → true`で古い静止sampleを再利用しない、
prompt中false、recording中false、prompt中移動、確認後Odometry途絶がすべてPASSした。

### 2. HIGH 音声watchdog欠如: 解消

- playbackはWAV実duration＋設定margin、recordingはceilした設定時間＋marginをmonotonicで監視する。
- timeoutはterminate、最大0.2秒wait、kill、最大0.2秒waitを実行し、正常完了にしない。
- pollは通常non-blockingで、cleanupも最大待ち時間を限定した。
- hang模擬でplayer/recorderともkill・wait、非正常状態、process終了を確認した。

### 3. MEDIUM readiness: 条件修正完了、外部interlockは専用Launcher待ち

ready=trueの必要条件を、初回frame取得、初回YOLO推論成功、pause service discovery、
監視timer稼働とした。カメラ取得失敗、推論失敗、service不在、入力終了、人物検出以降、
その他の終端・異常状態ではfalseになる。

実Followerはconstructorでpause serviceを生成し、`start()`で初回goalを送る。実Followerを
`start()`しない状態でexecutorへ登録し、guardがready=trueになる試験がPASSしたため、
専用Launcherの「service生成 → guard ready → Follower.start」の順序に循環待ちはない。

readiness topic自体は既存Follower executableをblockしない。既存Follower/Launcherは変更禁止の
ため変更せず、専用Launcher未実装の構成を安全な本番構成とは認定しない。

### 4. MEDIUM cleanup例外安全性: 解消

- player close失敗時もrecorder closeを実行する。
- terminate失敗時もkill/waitを試み、他resourceのcleanupを継続する。
- camera、interaction、ready publisher、ROS nodeのcleanupを独立して実行する。
- nodeとaudio backendの重複close試験がPASSした。
- 実Follower試験harnessもexecutor停止後にnodeを破棄する順序へ直し、未回収Destroyable warningは
  最終再実行で再現しなかった。

### 5. MEDIUM WAV正常性: 解消

WAV構造、PCM、sample rate、channel数、sample width、duration、data bytesを検証する。
録音中は`.wav.part`を使用し、全検証成功後だけ`.wav`へatomic renameする。timeout、形式不一致、
途中終了では検証済み`.wav`を作らない。

形式不一致、hang途中file、正常部分fileの昇格を試験した。開発PCのALSA `null`でも1秒、
16 kHz、mono、16-bit、32,000 bytesを検証し、partialが消えてfinalだけ残ることを確認した。

## 新たに確認した制約

- `std_msgs/Bool`にはheaderがなく、`/stop`の送信時刻そのものは検証できない。guardは成功応答後の
  VOLATILE subscription、RELIABLE順序、monotonic受信時刻を使用し、false後は新しいOdometryを
  必須にする。複数の不正publisherが同じtopicへ送信する構成は許容しない。
- 現行Follower executableはreadiness待ちを実装していない。卒研専用Launcher完成前の起動は
  監視準備前走行を防げない。
- timeout cleanupは無期限blockを避けるため合計最大約0.4秒待つ。これは模擬試験で確認したが、
  実音声device driverの異常挙動は実機で再確認が必要である。

## 開発範囲

C920継続、魚眼保留、AR非統合、将来のV8 Gemma職員判定流用、基本機能検証後の
デスクトップアプリ化という方針を維持した。自動巡回再開、人物接近、発話解析、無応答処理、
GUI、職員判定本体は追加していない。

commit、push、merge、NUC変更、本番ROS service call、既存ロボット・中之島側変更は行っていない。
