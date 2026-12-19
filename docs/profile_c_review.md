# 構成Cのレビューと再開手順

基準は卒研 `96987bf` と Renya `d70f22d1895f967dd472f6b7198049d1ccbf1659`。
開発PC上での候補生成まで。実機への登録、承認、起動は行っていない。

## 成功版との対応

保存済み camera3 リリース ZIP の release.json は当時の全経路用ランチャーが固定する
SHA-256 と一致した。`tools/check_care_release.py` は manifest、初期経路、実行エントリ、
カメラ、4モジュールのソースとインストール済みモジュールを照合する。
カメラ、thesis_protocol、person_stop_guard、real_drive_evidence は同一。
thesis_follower の差は成功版 True、開発版 False の SUPERVISED_RELEASE_REVIEWED のみ。
この ZIP の初期経路は全30地点版の外部経路とは別物で、実際の走行時の機体設定、
モデル、地図、経路の使用実績を証明するものではない。

## Roboteq の管理

保存されていた診断レビュー資料5組のパッチが一致。原本パッチを integration に置き、
care-c.json に基準、パッチ、対象3ファイルの適用前後の SHA-256 を固定した。
Renya 本体、ビルド成果物、承認記録、配布 ZIP は卒研 Git に取り込まない。
将来のビルドは開発PCの独立した固定版コピーで行い、前後のハッシュを検証する。
基準更新は差分レビューと再試験の対象。通常環境に上書きしない。

driver_dev.cpp が読み取り専用 bool を宣言し、ヘッダが値を保持する。
既定値は true。drive_diagnostics.inc では false のとき購読連動の FF/FS/FM/A
照会を抑制する。診断配信、エンコーダ、停止処理には変更なし。
今回のビルドは fb8b808 の周辺ソースと serial に対象3ファイルの固定版を組み合わせた
開発PC上のコンパイル確認。NUC実行物との同一性、実通信、カクつきは未確認。

## 追加項目

通常の bash_alias2.sh を書き換えず、介護用の項目だけを care.aliases.preview に出力する。
通常Launcher2はこのファイルを自動では読まない。統合試験では一時コピー上で
通常定義の末尾に追加して実際の alias_parser.py に渡す。将来の登録も独立した
Launcher2環境内で行い、通常の定義を保持する。旧専用GUIの直接起動経路は使わない。

- 実機基本（介護）は通常6項目のうち Roboteq のみ置換。独立した非 merged install を想定。
  YAMLのハッシュとパッケージ解決先を照合する。解決先だけではバイナリの同一性は証明できない。
- Nav2（介護低速）は koko_env の後で子 bash に限定して ROBOTBASE_PARAMS_DIR を渡す。
  通常 nav2_bringup_real.sh の地図選択、現在地図記録、AMCL、TF、odom 引数を維持する。
  RViz は既存項目を使用。通常スクリプトの対話入力は残る。
- 通常設定から診断照会だけを false にし、MPPI と smoother の並進を ±0.15 m/s に制限。
  角速度 ±0.9 rad/s、車輪周長 0.594 m は継承。旧監査の 0.6283 m 固定は維持。
  承認ゲートと校正値照合の両方で現行の巡回開始は拒否される。

## オフラインでの再現

下記変数は固定版Renyaの独立コピー、保存済みZIP、介護用installの予定パス、
未作成の出力先を指す。生成器はROSを起動せず、overlayの存在・承認を保証しない。
出力の launch_enabled と motion_authorized は false。preview 内は実コマンドなので実行しない。

```bash
python3 -B tools/check_care_release.py "$RELEASE_ZIP"
export CARE_RENYA
export CARE_PATROL_PARENT_FILE="$CARE_RENYA/src/robotbase_waypoint/robotbase_waypoint/waypoint_follow.py"
python3 -B -m pytest -q tools/test_person_area_offline.py tools/test_profile_c.py
python3 -B desktop/care_profile_c.py --root "$CARE_RENYA" --overlay "$CARE_INSTALL" --output "$NEW_OUTPUT"
```

実施結果はオフライン74件合格。テストでは ros2 を代替関数に限定し、通常の地図選択と
別地図の引数、設定改変・overlay取り違えの拒否を確認した。実際のROS実効値は未確認。

## 次の照合

tools/nuc_c_readonly.sh の全文は端末に一度で貼れる単一コマンド。
ファイルを配置せず、Git HEAD と対象ファイルの SHA-256、車輪周長、診断設定だけを読む。
通常側は care-c.json の renya_files と before、試験側は after と比較する。
欠落や不一致は未確認として保留。稼働中のノードや実車校正値までは判定できない。
次のレビューでは校正根拠、実際のoverlay、実効パラメータと通常起動への影響を確認する。
