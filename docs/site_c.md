> 過去の低速試験用資料。現在のデスクトップ入口と手順は [通常基盤の利用方針](normal_patrol.md) を参照。

# 構成C • NUC非走行接続検証

対象は Renya d70f22d と監査した NUC の組合せ。実機用の起動経路を使うため、
ドライバの初期化と機器通信が発生する。追加診断照会の無効化だけで駆動は遮断されない。
独立した物理的な駆動遮断を現場責任者が確認・維持できない場合は登録と静的照合で終了する。
試験中は他端末を含め操作を専有する。Goal、キー操作、停止ロックの操作、遮断解除は禁止。

## Git 反映・登録のみ

既存アプリを閉じ、通常ユーザーで実行する。既存の開発用 checkout は使わない。

```bash
(
set -eu
url=https://github.com/yuki-inoue12345/care-patrol-thesis.git
branch=review/care-profile-c
repo="$HOME/.local/share/care-patrol-c/repo"
mkdir -p "$(dirname "$repo")"
if [ ! -e "$repo" ]; then
  git clone --single-branch -b "$branch" "$url" "$repo"
fi
cd "$repo"
test "$(git rev-parse --show-toplevel)" = "$repo"
test "$(git remote get-url origin)" = "$url"
test "$(git branch --show-current)" = "$branch"
test -z "$(git status --porcelain)"
git fetch origin "refs/heads/$branch"
git merge --ff-only FETCH_HEAD
test "$(git rev-parse HEAD)" = "$(git rev-parse FETCH_HEAD)"
git log -1 --oneline
/usr/bin/python3 -B -c 'import tkinter, yaml, psutil, PIL, PySide6.QtWidgets'
/usr/bin/python3 -B desktop/install_site.py
/usr/bin/python3 -B desktop/site_launcher.py --check
)
```

登録先は XDG デスクトップとユーザーのアプリ一覧。必要なら新しい2アイコンを右クリックし
「起動を許可」。旧アイコンは残る。通常 RViz には従来の Terminator 環境が必要。
最後のコマンドは ROS を開始せず設定を生成し、インストール済み launch と試験用ドライバの
ハッシュを照合する。失敗時は接続に進まない。通常ファイルの復元、ハッシュ変更、通常版への
フォールバックは行わない。ドライバは NUC 既設の
`~/roboteq-diagnostic-trial.EZSWdo/ws/install` を継続利用する。Git にはバイナリを入れない。

## 物理遮断下の接続

1. 通常Launcher2、既存の基盤、遠隔操作、Followerを終了した状態で
   「ココちゃんLauncher2（介護接続）」を開く。通常項目は従来の実機操作なので使用しない。
   「実機基本（介護）」を押して現場確認。Velodyne、Hokuyo、IMU、Sensor Fusion、
   Twist Mux は既存エイリアス、Roboteq は専用 overlay と生成した params_file を使う。
2. ココ介護タブで接続表示後「Nav2（介護低速）」を選ぶ。通常スクリプトと同じ一覧で地図を指定。
   通常の nav2_bringup_real.sh に選択番号を渡すので通常の現在地図記録も更新される。
   activate_koko_env.sh 後、Nav2 子プロセスだけ ROBOTBASE_PARAMS_DIR を生成先にする。
   setup 後の環境と引数を照合し、起動は1回限り。プロファイルの launch_enabled と
   motion_authorized は false。候補を単独で実行せず、遮断確認済みの監視下でのみ使用する。
3. 低速設定確認後に通常の koko_rviz_real を開き、2D Pose Estimate で自己位置を設定。
   Goal ツールは使わない。地図と実際の壁・スキャンの重なり、向き、TFの連続性を確認。
4. 「ココ介護（構成C）」で同じ地図と経路を選択。1周または連続巡回を選び「接続確認」。
   実機承認ゲートが閉じている旨が出ても観測結果を確認できる。巡回開始は無効。
   カメラと Follower は起動しない。表示は監査時点の結果。
5. 「ログを開く」で `~/.local/state/care_patrol_app` を確認。
   - `site/<番号>/runtime.json` と項目別ログで実行元、PID、Domain 54、prefix robot、
     drive_diagnostics_active_queries=false、周長 0.594、地図、パラメータ適用先を照合。
     FollowPath の vx_min/vx_max/wz_max は -0.15/0.15/0.9、
     smoother は ±[0.15,0,0.9]。実測速度、全入力への強制制限は未確認。
   - `external_<番号>/audit.json` の checks、site、lifecycle を確認。
     /scan3、AMCL、map → robot/odom → robot/base_footprint、9ノードの active、
     静止診断の鮮度、停止入力の購読者と競合発行者、外部Goal状態を確認。
     状態未受信は未確認として残す。確認用Goalを送らない。通常Nav2内の waypoint_follower
     と Renya の巡回用 koko_waypoint_follower は別ノード。後者は起動しない。
   - 起動時の地図・画像ハッシュ、配信地図の寸法・原点・解像度、各WPの空きセルを確認。
     同一形状の別地図、WP間の安全、機体幅、階の取り違えは自動照合だけでは判定できない。
     現場図と全経路を照合する。途中で監査が失敗した場合は session.log も確認。
6. ココ介護を閉じ、通常 RViz を元のボタンで停止して「介護基盤を終了」。
   異常時も物理遮断を維持。監視側は所有するプロセスグループに限って INT、次に TERM を送る。
   残存・監視異常時は再起動せず、monitor.log と各ログ、PID、ROS グラフを現場で確認。
   別端末からの起動を物理的に排除する機構はない。強制終了や電源障害後の自動回収は保証しない。

## 車輪周長と走行審査

Renya の `params/real/roboteq.yaml` は d0688da → d70f22d で 0.6283 から 0.594 に変更。
同じ d70f22d の DOCS/PROJECT_CONTEXT.md と DOCS/REAL_PC_MIGRATION.md は公称直径
200 mm、周長 0.6283 m。motor_id_results/REPORT.md の床上試験は odom 2.50791 m に対して
実測 2.420 m。補正案 0.60628 と 0.600236 は手測定誤差のため撤回。0.594 の校正根拠は未確認。
機体・荷重・床面に対応する校正記録と再現性を確認するまで両値を区別して保持する。
旧 start_review.validate_report は 0.6283 を要求する。走行前には校正、実停止、ロックの実効性、
低速制限、外部Goalの排他、人物検知から同一WPへの再開、経路別の承認とリリース審査が必要。
