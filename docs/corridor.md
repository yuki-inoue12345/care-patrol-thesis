# 12月24日 廊下統合試験

**この版は非走行検証用。今日の自律走行は未承認。** 実機に接続せず開発した。停止距離・認識率・機器・並列負荷を保証しない。

## 監査と設計

- 開発元 main 699c678、構成C 438f281、画像評価 2ac1ff9、暗所 5ed5151。後者に両者が含まれている。独立checkoutで暗所版から派生。V8 b78b6fa は参照のみ。Renya開発側 fb8b808 と上流 d70f22d は異なる。オフライン親試験には d70f22d、waypoint_follow.py の Git blob 0b27cff321b73270ea45813c924ab8f0683ae9c7 を使用。NUCのHEADと現場設定は要照合。
- 既存 desktop/site_launcher.py と site_runtime.py は隔離低速用。desktop/external_patrol.py の既存リリースは通常設定専用。通常Launcher2、Renya、Nav2、V8は変更していない。既存の通常設定照合と低速設定照合は同時に通らない。監査結果の読み替えは禁止。新しい低速走行専用の承認範囲、配置済みコード・モデル・設定・地図と経路の固定、起動元と実効値の継続監視が別途必要。APPROVED と corridor.bridge.REVIEWED は空、NORMAL_SPEED_REVIEWED と SUPERVISED_RELEASE_REVIEWED は false。
- 既存 CarePatrolFollower._begin_stop が未通過WPを保持し、親の person_area、Goal取消と終端確認、停止ロック、速度ゼロ、オドメトリ、Roboteq診断を利用。_drive_ready は今回の停止以降の要求・エンコーダ、指令ゼロ、車輪ほぼゼロ、外部停止と他Goalを確認。_release_blocker の TF、ロック所有、到着ACK、手動保留を維持。新しい interaction_safe は声かけ用の証拠だけで、解除権限はない。再開は人物不在3件、証拠保存、同じイベント・世代・窓・セッション・シーケンスと操作者の完了要求が必要。新しい経路や追跡用Goalはない。
- V8 daikoudai_v8.py と V7 person_search_vlm_milestone2_v7.py の送信判定、照合、記憶が参考。既存 vision_lab.gui、assessment、local_vlm を再利用。V8の面積7%で0/10だった例があり、検出は既存YOLO人物クラス confidence 0.5、入力640。全身が見えるうちに開始。高さ25%、幅10%、端2%、明度と鮮明度は服装用だけ。15%余白、長辺480以下。上着色・種類と固有マーク等を2画像で照合。指定服装の一致だけを意味する。メモや曖昧な記載は一致に使わない。
- 従来は人物有無で停止。今回は --corridor-config を両プロセスが検証した場合の分岐を追加。カメラの二重取得なし。設定は camera（geometry.Camera の全校正値）、latency_s、brake_m、error_m、gemma（ローカル識別子）、asr_dir、model（small/base）、input（raw/adaptive）。校正値・遅延上限・制動距離・誤差は未確定で実用設定の同梱なし。実機向けモジュール配置と依存性も未検証。
- 単独人物をIoUで短期追跡。複数、飛び、消失時に判定を継承しない。交差や同じ位置での入れ替わりは保証できない。判定は非同期1件、1区間最大2回。3.5→1.8m は0.15m/sでも約11.3秒で2回の推論が間に合わない可能性が高い。停止域到達後は遅延結果を破棄。不明・不一致は即時停止要求。距離不明、複数、消失は故障保持。指定一致でも見失い時は同様で通過完了は未保証。追跡IDは永続的な本人識別ではない。
- 横長比1.3以上は距離や服装を待たず優先表示・ログ、通常声かけなし。連続数と対応幅も記録するが、転倒の確定・外部通知・精度保証なし。対象再発見時も安全停止は抑止しない。声かけは同じ停止イベントに1回、再開直後10秒は抑止。60秒は録音完了からの要求ログのみ。親側の探索タイムアウト（試験値60秒）が先行し得る。自動再開しない。
- 北陽 /hokuyo_scan、robot/base_footprint → robot/hokuyo_link の平行移動 (0.196,0,0.11)m・回転なしを照合。カメラ取得時刻とscanヘッダーの差50ms以内、鮮度0.5秒以内。足元が映らないため水平投影。隣接差12cmで分割、4点以上、奥行き幅35cm以内、枠中央60%と重なる一意の候補。枠端の手前または近接競合を棄却。前方距離はクラスタx中央値からカメラxを引く。人物の体表・バンパー距離とは異なる。停止要求距離は1.8m＋0.15m/s×遅延上限＋制動距離＋測距誤差。旋回、走査内時差、移動人物、遮蔽と壁の誤対応、近距離、校正は実測が必要。
- 音声は VOICEVOX:ずんだもん（ノーマル、話者3）「どうされましたか？」。CvlcAudioPlayer 正常終了＋350ms後、Anker PowerConf Monoのみ一意に選択し、100%、非ミュート、s16le 1ch 16000Hzを照合。dark_devices.audioを20秒で再利用。停止証拠失効時は中断。実際のスピーカー出力、残響、PulseAudioの途中経路変更は別途確認。
- 12/23 process.py の適応型Wiener・選択増幅・リミッターを移植。当時の区間マスクで4本各736000サンプルがstaffと完全一致。20秒の自由発話には新規候補マスクを使用。1〜4秒の雑音推定に発話が入る可能性があり無言判定も暫定。RNNoise等量混合は従来比較候補。原音を残し、Whisperは原音かadaptive。無言の誤認識と小声の誤りがあり、文字列は制御・応答に使わない。後処理中の次の録音は原音保存を優先。終了時に後処理を中断した場合は再処理する。

## 非走行の確認手順

新規checkoutのルートから実行。既存NUCのインストール先、アイコン、設定は上書きしない。駆動を物理的に隔離し現場責任者が確認。センサーや走行系の自動起動はない。

1. 既存設定を照合する。失敗時は出力を保存して中止。登録GUIで文字・参考画像の特徴を確認する場合は既存登録を上書きせず、ライブプレビューは閉じてから他のカメラ利用を行う。

```bash
python3 -B desktop/site_launcher.py --check
python3 -B -m vision_lab.gui
```

2. 案内音声が未配置なら同じローカルVOICEVOXエンジンが127.0.0.1の50021番で稼働中の場合だけ python3 -B -m corridor.make_prompt を実行。生成物のSHA256不一致時は保存しない。既存の whisper.cpp 1.7.6 実行環境（共有ライブラリを含む）と base.bin または small.bin を使う。音声・モデル・機体設定はGitに入っていない。--asr-dir は whisper-cli と重みのあるディレクトリ。既定は ~/.local/share/care-corridor/asr 。LM Studioのロード済みローカル識別子を指定する。

```bash
python3 -B -m corridor.check --gemma google/gemma-4-e2b
python3 -B desktop/care_patrol_app.py --external-base
```

GUIは未承認表示まで。録音済み20秒の原音を使う場合は python3 -B -m corridor.check --wav "$WAV" --model small --input raw で別フォルダへ保存する。依存未導入・機器不一致は未確認扱い。チェックだけで推論成功や録音成功を主張しない。

3. 隔離状態で別途許可された既存の低速検証用Launcher2セッションのみを使う。実機基本（介護）、低速Nav2、選択地図、通常RVizの自己位置設定を現場で確認。通常版との同時起動・Goal送信禁止。以下は既に起動済みの場合の読み取り専用確認。地図とWaypointの絶対パスを入力する。

```bash
(
set -eo pipefail
source /opt/ros/jazzy/setup.bash
source "$HOME/robotbase_ws_renya/bash/activate_koko_env.sh"
source "$HOME/robotbase_ws_renya/install/setup.bash"
[[ "$ROS_DOMAIN_ID" == 54 && "$ROBOTBASE_TF_PREFIX" == robot ]]
export CARE_PATROL_RENYA_V4=1
export PYTHONPATH="$PWD/src/care_patrol:$PWD:${PYTHONPATH:-}"
read -r -p "地図YAML " MAP
read -r -p "Waypoint YAML " WP
python3 -B tools/corridor_audit.py "$MAP" "$WP"
)
```

audit.json の low_speed_session、low_speed_limits、受動診断、0.594m（未校正）、controllerとsmootherの±0.15m/s・±0.9rad/s、地図・経路、AMCL、TF、scan、lifecycle、外部Goalと停止競合を照合。通常設定との比較も残る。どの結果も走行許可には使えない。

4. 後日の別審査で停止・再開、安全監視、機器負荷と試験区画を確認するまで走行手順は適用しない。異常時は現場の非常停止・物理隔離を優先し、GUI終了だけで安全と判断しない。停止ロック解除や再起動をせず、残存プロセス、車輪、他Goal、エラーを記録し、原因確認後に非走行監査からやり直す。

## 出力・再現

- 外部GUIのセッション出力下 evidence/corridor/events.jsonl、人物とGemma入力画像、遭遇別 audio_config.json、audio.wav、adaptive.wav、staff.wav、whisper.json、transcript.json。位置は取得可能なmap TFとWP、時刻は単調時計とUnix。停止距離は要求時の観測と停止確認付近の観測で、同期された制動実測ではない。CPU・RSSはカメラプロセス。単独確認は ~/.local/state/care-corridor/ 。個人データの共有禁止。
- python3 -B -m corridor.replay "$SESSION" "$DETECTIONS" で12/23の7本の親フォルダと既存n.csvを指定。Jazzyのメッセージ復号だけを使う。各条件中央1枚の計21枚で既存YOLO結果から0.5以上10枚、距離候補6枚。弱ライト直立3mで3.086m、1.8mで1.860m、1mは棄却。仰向け中央は検出なし。試行中の調整に使った同一データで、独立評価でも実機校正でもない。
- 回帰試験は CARE_RENYA にd70f22dのcheckout、CARE_PATROL_PARENT_FILE に同じ版の src/robotbase_waypoint/robotbase_waypoint/waypoint_follow.py を指定。PYTHONPATH にリポジトリ直下、tools、desktop、src/care_patrol と親パッケージを含める。python3 -B -m pytest -q -p no:cacheprovider tools/test_corridor.py tools/test_person_area_offline.py tools/test_external_patrol.py は実機や実Goalを使わない。
