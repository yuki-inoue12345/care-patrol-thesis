# 静止実験の同時記録

通常環境を変えず、独立した checkout のルートで実行する。撮影者だけが移動し、独立した物理的な駆動遮断を維持する。周囲の安全を確認し、無理な動作や実際の転倒は行わない。映像・bag・ログはローカルの研究データとして管理する。

## NUCでの準備

1. 通常Launcher2の個別項目 koko_hokuyo と koko_velodyne を使用。実機基本・Roboteq・Twist Mux・Nav2・追従制御・IMU・RVizは不要。V8やナビのカメラ使用を終了してから開始する。センサ側も ROS_DOMAIN_ID=54、prefix=robot を確認。
2. `bash tools/record_experiment.sh --check` でJazzyとPython依存関係、C920候補を確認。次に `bash tools/record_experiment.sh` を実行。システムPython優先、次に既存person_search環境を検査。環境更新は行わない。必要なのはTk、OpenCV、PyYAML、fuser、Jazzyのrclpy・メッセージ型・rosbag2_py・SQLite3ストレージ。paplayがなければTkベルを使用。消音設定等で聞こえない場合も録画可能。
3. GUIで北陽・Velodyneの受信とTFを確認。Renya d70f22d の bash/bash_alias2.sh では両センサ単独起動時に robot_state_publisher は含まれない。robotbase_bringup/launch/roboteq.launch.py の起動は避ける。既存のTF発行元がなく両方の固定TFが不足する場合だけ、別ターミナルで `bash tools/record_tf.sh` を実行。既存インストールの robotbase.urdf で robot_state_publisher だけを起動する。重複起動しない。撮影後はこの端末で Ctrl+C。TF取得表示は robot/base_footprint から robot/hokuyo_link と robot/lidar_link への固定辺を意味する。カメラ光学座標の校正は別途必要。
4. 「音を確認」と「10秒試験」。動画の再生枚数と時刻件数が一致し、推定欠落なし、両センサの記録件数が正、全区間被覆、静的TFありを確認する。時差p95が50 msを超えたら同期を見直す。最大値と超過件数も確認。1件でも超えれば注意表示する。取得不可の場合は試行ごとに部分記録・動画のみの確認が出る。欠測のある記録は同時記録成功に含めない。試験後に一覧から動画を開き、画角・明るさ・時刻を確認。

## 本番とラベル

直立、前傾、椅子座位、しゃがみ、床臥位を各1本。5.0→3.0→1.8 m の順。各移動・準備15秒、各保持10秒で計75秒。椅子と臥位は準備30〜60秒以上など余裕を持たせる。1音で移動準備、2音で保持、3音で終了。早めに到着しても待てる。間に合わない場合は安全を優先し、後で区間を修正する。椅子も移動。臥位は床に静かに横たわる。次の姿勢は手動選択。途中停止・終了では動画を閉じてbagを後録りし検査する。保存結果が出るまで待つ。電源断や強制終了時の復旧は保証しない。撮り直しは同じ姿勢で再開始する。

レンズ中心の床への投影点から人物側の基準点の床投影までの水平距離を測る。直立・前傾は両足首中点、座位・しゃがみは骨盤中心、臥位は胴体中心。前傾時の前出量、椅子や身体の向き、臥位の最も近い身体位置までの距離を別記。床上の基準位置を先に印す。

一覧から試行を選び「実区間を編集」。距離ごとにスライダーで実際に姿勢を保った最初と最後のフレームに合わせ「開始」「終了」を押し保存。両端を含む。移動・姿勢変更や不明部分を含めない。撮影直後は全区間が未確認。再指定可能。評価では confirmed=yes の actual_start_s〜actual_end_s のみ使用する。予定区間を正解にしない。

## 保存形式と限界

~/care_vision_experiments/session_*/ 以下。各姿勢ごと take_*/ を作り、試験は00_testに分離。1試行あたり固定余裕2 GB＋28 MB/秒で空きを事前確認し、残り1 GB未満で中止する。実レートは点群構成に依存。撮影前に5本分の余裕を確認する。

- video.avi は640×480のMJPEG。検出枠や文字の合成、画角の変更、音声記録は行わない。非可逆圧縮。プレビューのみ縮小。V8の軽量設定とV7の取得方式を参照しV4L2へ640×480、15 fpsを要求する。露出・フォーカス・ゲイン・WBは変更せず、camera_config.jsonに読取値を保存。0は未対応の可能性もある。実機のUSB名に920を含むindex 0のデバイスを1台だけ選ぶ。既存カメラロック、fuser、オープン・受信結果を検査。
- frames.csv は0始まり。read直後のソフトウェア受信時刻を単調時計、システム、ROS時計で記録。offset_s は録画開始からの実経過。video_s は固定FPS動画内の位置。read_ms は取得呼出し所要時間。露光時刻・USB遅延は未測定。欠落は取得連番と時刻間隔による推定。OpenCV書込だけでは成功を確定できないため全フレーム再読込で検査。件数不一致は個別位置不明。
- rosbag/ はJazzy SQLite3で前後約2秒を含む。/hokuyo_scan と /velodyne_points を優先。/scan、/scan3、/hokuyo_scan_filtered、/tf は配信時のみ。/tf_static は reliable transient local で受信した固定変換を開始時にまとめて再記録する。既存のheaderは保持。ほかはbest effort。sensor_config.jsonに配信者の型・QoS、受信頻度、フレーム等を記録。sensors.csv にheader_ns、記録時刻record_nsを保存。TFは変換ごとに1行。metadata.jsonにはデコード件数、容量、bagのmetadata.yamlとDB集計、時間被覆、時差、エラーを記録。
- 各フレームのros_nsと両LiDARの直近header_nsを比較。時差は人との対応精度を示さない。センサの時刻基準、実測遅延、キャリブレーション、人物と背景の分離は後続実験で確認。センサ間隔1秒以上や逆行も検査するが、1秒未満の散発的なパケット欠落の完全な検出はできない。
- 録画中はYOLO、Gemma、外部通知、走行操作なし。後からフレームとoffset_sをvision_labの解析に渡す。予定区間以外も動画には残る。

テストは `source /opt/ros/jazzy/setup.bash && python3 -m pytest -q tools/recording_checks.py` 。合成画像・メッセージで実施し、カメラや走行系は起動しない。
