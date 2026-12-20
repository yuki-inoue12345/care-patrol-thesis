# ココ介護と通常走行基盤の分担

開発PCで読んだ版は Renya d70f22d、V8 b78b6fa、卒研 f28f043。NUC の V8 の現在の HEAD、稼働中の実行元は未確認。
ここでの正式構成は設計上の採用を表す。通常設定での走行は未承認。旧手順 site_c.md は低速試験用。

## どこを使うか

A は Renya の直接利用、B は V8 と共通の仕組み、C は卒研成功版から継続、D は必要な接続変更、
E は試験限定、F は正式経路で使わない機能を示す。今回の実装に他リポジトリのコードのコピーはない。

|分類|機能と実装元|採用方法|
|---|---|---|
|A・D|Renya の bash/start_launcher2.sh、other_programs/sirius_launcher/robot_launcher.py → sirius_launcher.py の RobotLauncher.load_aliases / launch_preset、LaunchButton.launch / stop、process_manager.py の ProcessManager.launch / load_pid / is_running / stop|介護アイコンから同じ sirius_launcher.main を呼ぶ。desktop/normal_launcher.py の adapt で実機基本の Roboteq だけコマンドを差し替える。元のPID管理・Terminator・各停止ボタンを使う。専用の起動グループは作らない。|
|A|bash/bash_alias2.sh の実機基本、koko_nav2_real、koko_rviz_real。alias_parser.py の parse_bash_aliases|通常の5項目とNav2・RVizの展開後のコマンドをそのまま使用。介護入口で他プリセットや通常巡回の開始を制限する。独立した通常Launcher2は変更しない。|
|A|bash/activate_koko_env.sh、robot.env、bash/startup_bash/nav2_bringup_real.sh の get_map_list / select_map / write_current_map_state、src/robotbase_bringup/launch/nav2.launch.py の generate_launch_description|Domain 54、prefix robot。通常地図選択と現在地図記録を使用。通常の ROBOTBASE_PARAMS_DIR/real/nav2.yaml でAMCL、経路計画、回避、制御、平滑化を行う。|
|A|params/real/nav2.yaml の controller_server.FollowPath、velocity_smoother と params/real/twist_mux.yaml、launch/twist_mux.launch.py|/cmd_vel_nav → velocity_smoother → /cmd_vel_smoothed → twist_mux → /cmd_vel。加減速・旋回等は既存設定。卒研から速度パラメータを書かない。|
|A・C|src/roboteq_ros2_jazzy_driver/roboteq_ros2_driver/src/driver_dev.cpp の cmdvel_callback / bumper_callback、drive_diagnostics.inc の publish_drive_diagnostics、launch/roboteq.launch.py|既存 overlay と integration/renya-roboteq-active-queries.patch のみ。通常版は診断購読中に追加の FF/FS/FM/A 照会を行う。従来報告のエンコーダ途絶を考慮し追加照会だけを止める。機器通信は残る。|
|A・B|両版の src/robotbase_waypoint/robotbase_waypoint/waypoint_io.py の load_waypoints、waypoint_follow.py の WaypointFollower.start / _send_current_goal / _timer_callback / waypoint_arrival_threshold / _arrive_at_waypoint / _finish_arrival / _advance / _complete_or_loop|V8側は robot_ws/ 配下。実行時はRenya版を継承。通常は閾値・タスク精密判定とGoal結果を扱う。最後は loop なら index=0、単発は request_shutdown。|
|B・C|親の _ensure_cancel_requested / _observe_cancel_response / _observe_goal_result、_start_person_search / _begin_person_area_stop / _continue_person_area_stop / _activate_person_search / _person_search_ack_callback / _invalidate_person_search_session|既存の取消・ゼロ保持・ロック・探索セッションを直接呼ぶ。起点と復帰先だけを夜間見守りに合わせた既存アダプタを維持。|
|C|src/care_patrol/care_patrol/thesis_follower.py、thesis_protocol.py、person_stop_guard.py、real_drive_evidence.py、tools/camera_terminal.py|過去に実機動作した動的割込みと現在の手動保留、識別子付きACK、停止証拠を維持。今回変更なし。|
|D|desktop/external_patrol.py、site_audit.py の matches_normal / normal_evidence、normal_launcher.py の driver_file / preflight|GUIの選択・承認と既存接続監査を通常起動に接続。旧監視プロセスの runtime.json に依存せず稼働中の launch 引数、環境、ドライバ実行物、実効値を照合。|
|E|desktop/care_profile.py の candidate、care_profile_c.prepare、launcher2_c.additions、site_launcher.py、site_runtime.check_limits、launcher/start_review.validate_report|旧低速候補と初期試験の条件を保存。通常入口は check_inputs、verify_install、graph_snapshot 等の読み取り検査だけを共用。旧速度・旧周長で正式走行を許可しない。|
|F|site_runtime.Owned / supervise、旧介護タブ・地図選択代行・独自一括終了・低速Nav2、V8人物照合・AR表示|通常運用から除外。旧検証の再現用コードと既存テストは保持。|

## 実装を分ける理由

- Renya と V8 の bash/startup_bash/waypoint_follow.sh は経路、開始番号、モード、周回を選び既存実行物を起動する。卒研GUIは同じ意味の引数を launcher/start_review.commands → thesis_protocol.supervised_args / waypoint_options に渡す。別Followerは起動しない。卒研は単一階の to_pose。2つのAction /navigate_to_pose と /navigate_through_poses の状態を監視する。Nav2自身の /waypoint_follower と /koko_waypoint_follower は異なる。
- V8 の camera_v8/development_20261123/run_daikoudai_v8_ui.sh は利用可能なRenya環境を読み ui_v7_compat.py を開く。daikoudai_v8.py の run_person_search_server_mode 内 on_arrived は /person_area_arrived へ /person_search/arrival_received で応答する。_search_worker、write_mission_summary、publish_result は探索結果の保存と /person_search_done_detail、/person_search_done を担当。Bool の意味は safe_to_advance。曖昧な重複は許可しない。停止の所有者は走行側。
- 両版とも固定 person_area は到達後に実行。_finish_person_search の成功は通常 _publish_stop(False) → _advance、終点は _complete_or_loop。失敗時は保持。validate_person_search_route は探索順に制約を設け、対象ルートのループを拒否する。卒研では固定 person_area を経路から拒否し、途中の人物検知を動的に扱うので、単発と連続の選択が可能。固定探索の完了を擬装しない。
- V8 の run_kokochan_navi_desktop_shared.sh → select_kokochan_navi_mode.sh と ar_ws/src/ar_reference_planner/scripts/run_kokochan_navi_launcher2、launch/launcher2_reference_ar.launch.py は表示・参照計画用。ar_reference_planner/legacy_follower_bridge.py の LegacyFollowerBridge._on_status / _on_follower_log / _active_goal / _publish_state はActionのstatus・feedbackと /rosout を関連付け、曖昧なGoalを除外し /waypoint_follower/reference_state を出す。auto_supervisor.py の _follower_callback が参照する。既定の監視対象は通常Follower。卒研には自分のGoal記録とイベント状態があるので、この推定経路やARプロセスを重ねない。V8の別実装をimportしていない。
- 通常の SetBool ~/set_paused は _set_paused で未通過indexを保持して取消し、再開時は終端とゼロ保持時間を確認して解除後に再送する。診断・カメラ世代・不在・新Goal受理後の解除は提供しない。単独の既存サービス呼出しでは卒研条件を満たさない。

## 卒研で維持する停止経路

1. Camera._publish_observation → /care_patrol/person/input → CarePatrolFollower._on_camera / _observe / _begin_stop。未通過indexを保持し、_publish_safety_zero で /cmd_vel_direct にゼロ、旧Goalに cancel_goal_async。_cancellation_safe で結果と取消を確認する。
2. _continue_area_stop が親の停止処理を呼ぶ。親のゼロ整定中の解除を卒研の _publish_stop が抑止。/stop はMuxのロックかつRoboteqの停止入力。StopConfirmationTracker.observe_stop_hold / observe_odometry と /odom、parse_drive_status と /roboteq/drive_diagnostics、_drive_ready で実停止を判定する。
3. /care_patrol/person/status → Camera._status、operator_status と CARE_STATE → ExternalApp.event / tick。Camera.completion_blocker / complete と _complete / _release_blocker が操作者、不在、鮮度、所有権、TF、世代・イベント・セッション・window・sequenceを検査。_owns_stop / _foreign_goal で競合を拒否。異常は _fault、保留を継続する。
4. _request_resume は _invalidate_person_search_session 後、ロック中に同じindexへ _send_current_goal。_goal_response は該当する新Goal受理と停止証拠を再検査し、既存publisherで解除する。親の一般解除は新Goalも未解決として拒否するため、ここに限定した解除処理を保持する。
5. 手動保留は Camera.request_hold → /care_patrol_follower/set_paused。GUIの p は保留、r は手動保留解除、c は条件成立後の再開、q は終了。Camera.end_by_operator / summary、Follower.release_stop と終了監査を維持。接続ログは ~/.local/state/care_patrol_app/external_*/、巡回証拠は承認後の同セッション内 evidence/。
6. 過去のNUC監査で報告されたハッシュを ecaa380 と比較。Camera、protocol、guard、drive evidence は一致。Follower は承認フラグ差を考慮した照合で一致。ecaa380 → f28f043 の該当5ファイル中、変更は手動停止対応のFollower・Cameraのみ。NUC成功版そのものは今回再取得していない。

## 接続手順と制約

既存 checkout で指定コミットへ fast-forward 後、通常ユーザーで次を実行する。静的確認のみ。

```bash
cd "$HOME/.local/share/care-patrol-c/repo" &&
/usr/bin/python3 -B desktop/normal_launcher.py --check &&
/usr/bin/python3 -B desktop/install_site.py
```

物理的な駆動遮断を現場で確認し、他端末を含め操作を専有できる場合のみ別途非走行検証へ進む。
既存アイコン「ココちゃんLauncher2（介護接続）」→ 実機基本 → 通常 koko_nav2_real の地図選択 → koko_rviz_real の 2D Pose Estimate →「ココ介護（構成C）」→ 同じ地図・Waypoint・周回条件 → 接続確認。Goal送信禁止。通常アイコンから実機基本を重ねない。通常の直接起動では受動診断がないため監査は不成立。

通常Launcher2は各項目を個別管理する。部分起動、失敗、終了時は遮断を維持し、起動済み項目を通常停止ボタンで個別に終了し残存を確認する。ウィンドウを閉じるだけでは終了を保証しない。旧独自監視の自動一括回収は使用しない。起動前・接続時の照合は常時監視を保証しない。地図の引数・時刻・ハッシュ・配信形状・WPセルの検査だけでは経路安全や配信画像全体の一致を保証しない。

通常設定と試験設定の承認は別。車輪周長は通常YAMLを継承し、旧値を転記しない。旧試験用の速度条件は正式承認に転用しない。通常速度での検知遅延・停止距離・実停止・ロック・外部Goal拒否・不在・同一WP復帰、機体校正、単発／連続の別審査が必要。NORMAL_SPEED_REVIEWED と SUPERVISED_RELEASE_REVIEWED は False、APPROVED は空。未観測のAction状態を待機中とみなさない。
