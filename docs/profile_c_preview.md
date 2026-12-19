# 構成Cの表示確認と設定検証

2026年12月20日。前回の [NUC照合記録](profile_c_nuc.md) のうち、追加Goal Checkerの型と
Roboteq設定の意味上の差分は確認済み。走行承認は保留中。

## 走行許可が不要な範囲

NUCのデスクトップ端末で以下を実行する。既存の卒研checkout、通常Launcher2、
Renyaの設定を変更しない。通常のROS起動やsetupの読み込みは不要。
Python 3、PyYAML、Tk、Launcher2画面にはPySide6が必要。

```bash
(
  set -e
  work=$(mktemp -d)
  git clone --depth 1 --single-branch -b review/care-profile-c \
    https://github.com/yuki-inoue12345/care-patrol-thesis.git "$work/review"
  cd "$work/review"
  git rev-parse HEAD
  python3 -B desktop/preview_c.py --root "$HOME/robotbase_ws_renya"
)
```

開発PCでは独立した卒研checkoutの直下から、固定Renyaコピーを指定する。

```bash
python3 -B desktop/preview_c.py --root /tmp/care-c-renya
```

手元に固定コピーがない場合は、独立したディレクトリに以下のように用意する。
既存の作業用Renyaでcheckoutしないこと。

```bash
(
  set -e
  base=$(mktemp -d)
  git clone --no-checkout --filter=blob:none \
    https://github.com/renya-droid/robotbase_ws_renya.git "$base/renya"
  git -C "$base/renya" sparse-checkout set bash params/real other_programs/sirius_launcher \
    src/robotbase_bringup src/roboteq_ros2_jazzy_driver/roboteq_ros2_driver
  git -C "$base/renya" checkout --detach d70f22d1895f967dd472f6b7198049d1ccbf1659
  python3 -B desktop/preview_c.py --root "$base/renya"
)
```

1. ココ介護に「表示確認専用」「ROS未接続・操作無効」が出ることを確認する。
   「選択内容を確認」はローカルの地図YAML・画像・Waypointを読む。地図の切替は行わない。
   地図と経路の組合せを変更し、地点数と1周・連続の表示を確認する。
2. 「状態の表示例」で巡回・検知停止・手動保留・再開待ち・異常を切り替える。
   表示は模擬値。開始・一時停止・再開は無効。「終了」は画面を閉じるだけ。
3. 「Launcher2の表示確認」で通常のタブ、実機基本（介護）、Roboteq（介護）、
   Nav2（介護低速）、通常Nav2・RVizを確認する。Qtの表示部品とエイリアス解析を再利用し、
   プロセス管理を組み込まない。全起動・停止・保存ボタンは無効。
   単独表示は上のPythonコマンドに `--launcher` を追加する。
4. 「設定記録」の出力先は毎回独立した `~/.local/state/care_patrol_app/previews/` 配下。
   画面不要なら `--check` を追加する。成功時は終了コード0、生成保留は2。
   生成保留でもココ介護の表示確認は可能。Launcher2のUI自体のファイルが
   照合できない場合はその読み込みを拒否する。生成された起動定義は実行しない。

## 入力と出力の検査

integration/care-c.json に通常原本とNUCのSHA-256を別々に記録した。
RoboteqとNav2の組を照合し、片方だけ異なる構成は拒否する。
NUC側のRoboteqは原本と解析結果が一致し、0.594 mで追加照会指定なし。
Nav2はalpha5=0.0、Goal Checkerの順序と型を検証する。
追加SimpleGoalCheckerの許容値とstatefulは値を補完せず実ファイルから保持する。
検査用コピーで3項目の差分のみを戻し、全体をキー順にJSON化したSHA-256を
固定版と比較する。未知の設定、型の違い、上書きは拒否する。

NUCでは review.json の source=nuc、開発PCの原本では upstream を確認する。
両方とも launch_enabled、motion_authorized、calibration_verified は false。
受動診断指定は介護用Roboteqだけ。MPPIとsmootherは並進±0.15 m/s、
角速度上限0.9 rad/sを維持。通常の nav2_bringup_real.sh と地図選択を使う定義を
生成し、RVizは従来のまま。車輪周長は原本から継承。旧試験値0.6283 mは比較記録のみ。
生成物の照合により実機で設定が適用されたとは判断しない。

## ここから先は別の実機確認

実際のドライバやNav2起動は本プレビューの対象外。
校正記録と機体の一致、受動診断版の実行元、速度制限の実効値、TF・scan・lifecycle、
外部Goalと停止競合、実地図と経路、独立停止手段を別途確認する。
旧監査の0.6283 m固定と新候補の0.594 mは不一致のまま。
走行には校正と監査の整合、リリース承認、現場の許可が必要。

## 開発PCの回帰検証

固定Renyaの src/robotbase_waypoint と、Tkの表示環境、PySide6も用意する。

```bash
export CARE_RENYA=/tmp/care-c-renya
export CARE_PATROL_PARENT_FILE="$CARE_RENYA/src/robotbase_waypoint/robotbase_waypoint/waypoint_follow.py"
python3 -B -m pytest -q tools/test_person_area_offline.py tools/test_profile_c.py \
  tools/test_external_patrol.py tools/test_preview_c.py
```

NUC固有YAMLの生データは開発PCにない。テストでは差分を再現した一時ファイルと
そのテスト用ハッシュを使い、実機用の固定値は変更しない。実ファイル一致はNUC側で確認する。
