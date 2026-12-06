# care-patrol-thesis

卒研専用Followerの隔離試験手順は [thesis_follower_trial.md](docs/thesis_follower_trial.md) を参照。

介護施設向け卒業研究として、既存Waypoint自律走行中にYOLOで人物を検出し、既存
`/koko_waypoint_follower/set_paused`へ停止要求を1回送ります。停止保持と静止を
確認した後、固定音声「どうされたんですか？」を1回再生し、再生完了後に返答音声を
WAV保存するROS 2 Jazzy packageです。

開発PCでは、10月25日版の実Waypoint Followerと模擬Nav2を使い、保存動画から
`person検出 → set_paused(true) → Nav2 cancel → /stop保持`まで統合確認済みです。
2026年12月3日の開発PC試験では、保存動画＋実YOLO＋模擬停止serviceと、音声再生・
録音の模擬状態遷移まで確認済みです。物理停止、C920、実スピーカー、C920マイク、
実機network、停止距離は実機での確認が必要です。

## Repository範囲

```text
src/care_patrol/   卒研専用ROS 2 package、config、tests
docs/              設計、検証結果、実機・NUC移植手順
CHECKPOINT.md       現在の進捗と再開位置
```

既存Robot、Camera V7、Nav2本番sourceは含めません。実機ではこのrepositoryを
`~/inoueyuki_ws/care_patrol_overlay/repo`へcloneし、`COLCON_IGNORE`付きの親directoryと
専用build/install/logで既存環境から隔離します。既存Robot workspaceへ直接
`git pull`しないでください。

## Buildと通常test

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select care_patrol
source install/setup.bash
colcon test --packages-select care_patrol
colcon test-result --verbose
```

UltralyticsはROS entry pointと同じPython環境へ導入します。

```bash
python3 -m venv --system-site-packages .venv
source .venv/bin/activate
python -m pip install -r src/care_patrol/requirements.txt
```

## 安全条件

- serviceの`success=true`は要求受付であり、物理停止完了ではありません。
- `/stop=true`と静止Odometryの両方を新しい観測として確認して初めて停止確認とします。
- service timeout・拒否・結果不明時は再送しません。
- guardは`data=false`を送らず、自動再開しません。
- `/care_patrol/person_stop_guard/ready=true`は、カメラの初回取得、YOLO初回推論、pause
  service discovery、監視timer稼働が揃った場合だけpublishされ、異常・終端状態でfalseへ戻ります。
  topic単体はFollowerの走行開始を禁止するinterlockではありません。既存Follower executableは
  service生成直後に`start()`するため、安全な卒研起動構成には使用しません。実装済みの
  `thesis_launcher`はFollowerを生成してもstartせず、同一process内のguard状態・readiness世代と
  Nav2 Action到達性を二段階で確認し、起動直前にguard lock内で再確認してから1回だけstartします。
- `person_check_mode=disabled`では、停止確認後も声かけへ進みません。
  `confirmed_test`は未実装の職員判定を明示的に迂回する開発試験専用設定です。
- 音声再生プロセスが正常終了した後だけ録音を開始します。録音成功は人物の返答を
  意味しません。
- 声かけ・録音中も`/stop`とOdometryを監視し、停止解除、移動、観測途絶時は音声処理を
  中断します。自動再開や独自の速度指令は行いません。
- 静止Odometryは受信間隔またはheader timestamp間隔が許容時間を超えた時点で連続回数を
  リセットします。重複・逆順timestampは新しいsampleに数えません。zero timestampは実機設定で
  拒否し、`allow_zero_odometry_stamp=true`は隔離mock試験だけに限定します。
- manual pause中のFollower終了は、cancel解決済みの場合`/stop=false`を送ります。
  Followerを停止・再起動する前に物理非常停止等へ安全を引き継いでください。
- 実機service callと走行には別途明示許可が必要です。

実機移植は[NUC移植手順](docs/nuc_migration.md)と
[最終チェックリスト](docs/pre_nuc_final_checklist.md)を使用してください。
`inoueyuki_ws`へのGitHub cloneは
[専用配置手順](docs/nuc_inoueyuki_ws_deployment.md)を正本とします。

今回の監査・実装結果は[2026年12月3日監査](docs/audit_2026-12-03.md)、
開発PCでの試験値は[開発PC試験結果](docs/development_pc_interaction_result_2026-12-03.md)
に記録しています。
最終監査指摘の修正は[2026年12月4日修正後監査](docs/audit_remediation_2026-12-04.md)、
再検証結果は[修正後開発PC試験結果](docs/development_pc_remediation_result_2026-12-04.md)
を正本とします。
Odometry/WAV再監査とLauncher実装は[2026年12月5日監査](docs/audit_launcher_2026-12-05.md)、
実行結果は[Launcher開発PC試験結果](docs/development_pc_launcher_result_2026-12-05.md)を参照してください。

## 音声・録音設定

主要parameterは `prompt_audio_path`、`playback_volume_percent`、
`playback_timeout_margin_sec`、
`recording_device`、`recording_duration_sec`（初期値10秒）、
`recording_timeout_margin_sec`、`recording_output_directory`です。カメラとマイクのdeviceは
独立しています。録音中は`.wav.part`、形式検証とduration/data量検証を通過後だけ`.wav`へ
renameします。headerのframe数から推定するだけでなく、実際に読み取れたPCM bytesがheader
宣言量と一致することも確認するため、途中切断fileは昇格しません。

## 卒研専用Launcher

起動方法、parameterの渡し方、異常時動作、既存interfaceによる安全保証の限界は
[卒研専用Launcher手順](docs/thesis_launcher.md)を参照してください。LauncherはGUIを持たず、
既存Follower・Nav2を変更しません。走行中にguard監視が失われた場合は既存pause serviceへ
`data=True`を1回だけ送り、拒否・結果不明時は再送せず異常終了cleanupへ進みます。

software pause、`/stop=true`、静止Odometryはいずれも物理非常停止と同等ではありません。
実機試験では独立した物理非常停止、監督者、低速制限が必要です。

同梱WAVは24 kHz/16-bit/mono、1.557秒、SHA256
`b3bfcd201ab44680bc8608211d08baa4f5ef2e99bec4bd26bcc2211e6d781415`です。
元ファイルに文言metadataがなく、今回の環境では聴覚確認できていないため、施設試験前に
「どうされたんですか？」の内容、ずんだもん音声、音量を人が確認してください。

## Model管理

`yolo11n.pt`はrepositoryへ含めません。検証済みartifactのSHA256は
`0ebbc80d4a7680d14987a577cd21342b65ecfd94632bd9a8da63ae6417644ee1`です。
モデルは配布条件を確認した別管理artifactとしてNUCへ配置し、起動前にhashを照合します。

## License・由来

卒研packageは[Apache License 2.0](LICENSE)です。流用元とSHA256は
[source_manifest.md](docs/source_manifest.md)、Git管理方針は
[git_repository_policy.md](docs/git_repository_policy.md)に記録しています。
