# CHECKPOINT

## 2026-12-06 卒研専用Followerの隔離試験

基準は c3c247c。Renya fb8b808 を流用する。v4の作業途中版は /tmp/care-patrol-v4-review/work に保全済み。構成・接続・再現は [隔離試験手順](docs/thesis_follower_trial.md) を参照。

## 2026-12-05 NUC隔離模擬試験の追跡

- 基準は `faf1267`。一時的な停止観測欠落を同一mock内だけ再確認し、明示的な停止喪失はFAULTへ遷移する。
- 履歴の保存、表示修正、再現条件・次回試験は
  [C920隔離模擬試験の再監査](docs/camera_mock_cycle_nuc_followup_2026-12-05.md) を参照。

## 2026-12-05 模擬巡回再開 再監査

- 前回コピーをアーカイブと照合し、同じ隔離コピーで継続。基準は `f25c187d`。
- 再開処理中の異常復帰、推論欠落、callback期限、厳格な統合試験判定の修正内容は
  [再監査報告](docs/camera_mock_cycle_audit_v2_2026-12-05.md) を参照。
- 次の作業は更新版累積パッチの監査と、承認後のC920接続下の隔離模擬試験。

## 2026-12-05 カメラ表示・模擬巡回再開の再開地点

- 試験ブランチの基準は `f25c187d2e4b818d6d9fb2804ef42b8ecb1b5cc6`。指定worktreeはこのセッションでは
  読み取り専用のため、試験版は `/tmp/care-patrol-camera-dev.hTxmJ4/work` にある。
- 専用mockで停止・明示指示・再開を2サイクル確認済み。実績、実行手順、既存回帰の未通過項目は
  [カメラ表示・模擬再開監査](docs/camera_mock_cycle_2026-12-05.md) を参照。
- 次は監査パッチを指定試験worktreeへ反映し、C920接続下のLOCALHOST模擬試験を実施する。
  実車再開は停止所有権の設計と別の実機試験計画が成立するまで保留する。

## 以前の記録

- Current Phase: 2026-12-05 Launcher異常系3件の追加修正。独立unit/mock試験済み、開発PCでのROS回帰試験・実音声機器・実機走行待ち
- Starting HEAD: `3c14998c135ee9eacdd20e05b4c4de1a9c4e46be`
- Scope/Safety:
  - 開発PCのみ。実機NUC、Nav2、本番pause serviceへ未接続
  - 中之島、Waypoint Follower、Camera V7/V8 sourceはREAD-ONLY
  - push、merge、commit、自動再開、速度指令追加は未実施

## Completed

- 開始時repositoryがcleanでorigin/mainと一致することを確認
- 既存`person_stop_guard.py`、test、過去結果、Follower契約、カメラ管理を監査
- 現在のFollowerでも`~/set_paused`の名前・型・manual pause契約が維持されることを確認
- 中之島V7/V8のlocal WAV＋cvlc再生方式を調査
- `/care_patrol/person_stop_guard/ready`をRELIABLE/TRANSIENT_LOCALで追加
- camera FPSをparameter化。cameraとmicrophone deviceを分離
- non-zero header stampの古い/未来Odometryを停止根拠から除外
- 職員判定接続点を追加。本番安全側`disabled`と試験用`confirmed_test`を分離
- 固定WAVの1回再生、process完了status監視、完了後だけ録音する状態機械を追加
- `arecord`録音時間（初期10秒）、device、rate、channels、保存先をparameter化
- timestamp＋UUIDでfilename重複を防止
- WAVの存在、format、duration、data bytes検証を追加
- playback/recording失敗を正常完了から分離し、自動retry・自動再開を禁止
- `/stop=false`、移動、`/stop`/Odometry途絶で停止確認を失効し、音声中は安全異常として中断
- 実FollowerのRELIABLE/VOLATILE/depth 10、manual pause時10 Hz再送契約を確認
- playback/recordingにmonotonic watchdog、terminate/kill/waitを追加
- ready条件を初回frame、初回YOLO、pause service discovery、監視timerへ強化
- player cleanup失敗時もrecorder、camera、ready、ROS node cleanupを継続
- 録音中`.wav.part`と検証済み`.wav`を分離し、PCM/rate/channels/widthを照合
- Odometry受信/header時刻の間隔切れで静止countをresetし、重複・逆順headerを除外
- zero-stamped Odometryを実機既定で拒否し、隔離mockだけ明示許可できるよう分離
- WAVのheader宣言量と`readframes()`実読込PCM bytesを照合し、途中切断を拒否
- GUIなし卒研専用Launcherを追加。Follower constructor→guard準備→Nav2確認→最終再照合→start 1回を強制
- readiness世代とguard lockで古い情報・commit直前異常を排除し、start hang watchdogを追加
- 走行中guard障害は既存pause serviceへ1回要求し、人物flowのready=falseと区別
- Launcher終了は既存Follower `release_stop()`を再利用し、独自速度指令・自動再開を追加しない
- package installに音声WAVを追加
- README、architecture、guard手順、監査、試験結果、流用一覧、source manifest、実機手順を更新

## Test results

- 分離実行: `68 passed, 0 failed, 0 skipped`
  - standard: 59 passed
  - 実Follower＋mock Nav2＋実YOLO/保存動画: 6 passed
  - Follower main lifecycle: 3 passed
- colcon test: `68 tests, 0 errors, 0 failures, 9 skipped`（integrationは別processで有効化）
- 前回成功51件はすべて再実行しPASS、今回追加17件もPASS
- flake8、compileall、xmllint、YAML、git diff --check: PASS
- colcon build: 1 package成功。installed shareにconfigとWAVあり
- 停止解除、古い観測、音声中stop喪失、移動、Odometry途絶: PASS
- playback/recording hang、cleanup例外、重複close: PASS
- camera read失敗、初回YOLO失敗、service不在、終端ready=false: PASS
- WAV形式不一致、途中file非昇格、正常file昇格: PASS
- ALSA `null`: 1秒/16 kHz/mono/16-bit、32,000 data bytes、partialなしを確認
- 実Follower `start()`前にguard ready=true、goal 0件を確認
- 実Follower＋専用Launcherで準備前goal 0、start 1回、走行後guard faultからpause/cancel/stop holdを確認
- Launcher実process SIGTERMで既存Follower cleanupのcancel/stop hold/releaseと終了code 0を確認
- 静止2件→2秒Odometry gap→静止1件でcount=1、停止未確認を確認
- 正常10秒headerを保持した244-byte切断WAV（実PCM 200 bytes）を拒否し、partial非昇格を確認

## Device findings

- 開発PCに`/dev/video*`なし
- 開発PCに`/dev/snd/*`なし、`arecord -l`は`no soundcards found`
- C920実映像、実speaker、C920 microphone、実10秒録音は未確認
- 同梱WAV: 24 kHz/16-bit/mono、1.557333秒、74,796 bytes
- WAV SHA256: `b3bfcd201ab44680bc8608211d08baa4f5ef2e99bec4bd26bcc2211e6d781415`
- 元WAVに文言metadataがなく、この環境では聴覚確認できないため内容確認が必要

## Files added

- `src/care_patrol/care_patrol/audio_interaction.py`
- `src/care_patrol/test/test_audio_interaction.py`
- `src/care_patrol/sounds/dousaretandesuka_zundamon.wav`
- `docs/audit_2026-12-03.md`
- `docs/development_pc_interaction_result_2026-12-03.md`
- `docs/audit_remediation_2026-12-04.md`
- `docs/development_pc_remediation_result_2026-12-04.md`
- `src/care_patrol/care_patrol/thesis_launcher.py`
- `src/care_patrol/test/test_thesis_launcher.py`
- `docs/thesis_launcher.md`
- `docs/audit_launcher_2026-12-05.md`
- `docs/development_pc_launcher_result_2026-12-05.md`

## Files modified

- `src/care_patrol/care_patrol/person_stop_guard.py`
- `src/care_patrol/test/test_saved_video_mock_service.py`
- `src/care_patrol/config/person_stop_guard.yaml`
- `src/care_patrol/config/person_stop_guard_nuc.yaml`
- `src/care_patrol/setup.py`
- `src/care_patrol/package.xml`
- `README.md`
- `docs/architecture.md`
- `docs/person_stop_guard.md`
- `docs/real_robot_validation.md`
- `docs/reuse_inventory.md`
- `docs/source_manifest.md`
- `CHECKPOINT.md`

## Not completed / risks

- 実機NUCの現在source/interface、実Nav2、motor、URG、物理停止、停止距離
- 実speakerでのprompt内容・音量、C920 microphoneのS/N・ハウリング・device名
- 人物が返答したかの判定、Whisper、発話解析、無応答処理
- Gemma職員判定本体、距離、接近、追跡、旋回、自動再開
- readiness topic単体は外部Followerを強制blockしない。卒研用途は専用Launcherを使用する
- 専用LauncherもDDS断、SIGKILL、pause service/駆動故障を止める物理非常停止ではない
- 実機Odometryはtimestamp付き`/odom/filtered`を使用し、zero stamp互換経路に依存しない

## Next exact actions

1. [実機検証手順](docs/real_robot_validation.md) Stage 1BをRobot/本番ROS未接続で行う。
2. C920のcamera by-idとALSA microphone deviceを別々に確定する。
3. 実機Odometry headerが非zero・単調増加し、1秒以内で継続することをREAD-ONLY確認する。
4. 同梱WAVの文言、音量、10秒録音、mic抜去異常、resource再openを確認する。
5. 監督者・非常停止・0.15 m/s以下を用意し、専用LauncherでStage 2〜4後にStage 5を実施する。
6. 実機試験中も`data=false`を送らず、completed後の停止維持を確認する。

## 2026-12-05 追加修正（レビューアーカイブ基準）

- Camera/YOLOの長時間処理と状態lockを分離。monotonicで初回・以後の監視進捗を期限管理し、遅延結果を破棄。
- runtime pauseの応答・保持観測期限を管理。受理後のvolatile観測だけを利用し、false・途絶・遅延応答をFAULTへ固定。
- 音声完了後の停止安全監視も継続。走行開始後のFAULTでは自動終了による停止保持解除を避け、物理的な安全確保と明示的終了を要求。
- 新規回帰16件を含む59件を、ROS importだけをshimに置換した独立環境で実行しPASS。実ROS通信の再試験ではない。
- 既存の実Follower統合試験にcamera/inference hangの2ケースを追加（開発PCで未実行）。
- 前掲の68件成功は修正前の開発PC結果。修正後の全ROS回帰試験・colcon・実機試験は未実施。
- 適用後は開発PCの隔離ROS環境で全回帰試験を行う。実機へはまだ反映しない。
