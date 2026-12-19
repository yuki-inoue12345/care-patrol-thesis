# 構成CのNUC照合と外部基盤GUI

基準は卒研 ecaa380、NUCの卒研 96987bf、Renya d70f22d。実機反映・走行承認は保留。
今回の作業は独立したGitHubクローンで行った。

## 照合結果

- integration/care-c.json の renya_files は11件中9件一致。例外は params/real の2件。
  Roboteqの通常側3ソースと試験側3ソースはそれぞれ before と after に一致。
  通常バイナリ 866c2aa4… と試験用 e4c1c83c… は異なる。ロックに実行物の基準はなく、
  ハッシュだけでコンパイル元や稼働中のノードは確定できない。試験用YAML 799f92d7… は
  0.6283 m、追加照会 false。通常側は 0.594 m、設定キーなし。
- NUCの成功版manifestとカメラ、Follower、protocol、guard、drive evidenceは
  旧版照合結果と一致。比較対象は ecaa380 のコードで、Followerのみ承認フラグ差を考慮した。
  今回は手動停止用にCameraとFollowerを拡張したため、旧ZIPの完全一致チェックは
  ecaa380で行う。旧承認は新しいコードに引き継がない。
- GitHubから別途取得した d70f22d の Roboteq SHA-256 は ce228f6c…、
  NUCは b209b8dc…。Git blob は 4e9a2df0…。Git側の全行CRLF化は bcb51e5a…、
  末尾LF削除は 7fca8f4b…、追加は 4b023b3c…。いずれもNUCと一致しない。
  固定版で対象に適用されるGit属性は見つからなかった。NUCのローカル属性、
  cleanフィルター、インデックスのフラグ、statキャッシュ、測定時点差は未確認。
  git diff HEAD が空でもバイト一致を保証しない。生ファイルのハッシュを固定し続ける。
- Nav2は e6323365… に対し NUCは 5609022a…。提示された差分の再構成では
  NUCのblob・SHA-256を再現できなかった。コメントのalpha1～4は無効。alpha5=0.00と
  goal_checker_plugins の追加は設定上の変更。固定版と提示差分には
  elevator_entry_goal_checker.plugin が見当たらない。
  src/navigation2/nav2_controller/src/controller_server.cpp の on_configure は
  既定リスト一致時のみ既定型を宣言し、各IDの型を取得してインスタンス化する
  (102–109、167–185行)。型が実効設定にもなければ、通常・介護の両方で
  Controller Serverの構成に失敗し得る。過去のmap TF障害の原因とは確定していない。
  IDを削除したり別の型を補ったりせず、定義不足と未確認のファイルを拒否する。
- installの参照14件はすべてlaunch.py。提示一覧にsetup側での再代入はない。
  bash/activate_koko_env.sh の通常設定より後に子bashだけを上書きする。
  NUCの設定読込結果は未確認。実効速度は従来のlive_auditとvalidate_reportで再確認する。
- 車輪周長はRPM変換とオドメトリに影響する。同じ速度指令で 0.6283/0.594 ≈ 1.058。
  機体の実測・校正記録と他の駆動設定を確認するまで選択しない。
  固定版からの候補生成は0.594を継承するが、旧0.6283固定の監査は変更していない。

## 操作と制約

- desktop/launcher2_c.py は --root、--overlay、--profile を受け取る任意の入口。
  起動済み環境の通常Launcher2クラスをプロセス内で拡張し、既存の実機基本、
  地図選択、RVizは変更しない。介護用プリセットと追加2項目は確認表示専用。
  不一致理由をツールチップに表示し、プリセットの残り5機器も起動させない。
  通常版スクリプトの地図選択は従来どおり対話式。追加項目の有効化は別レビュー。
- desktop/care_patrol_app.py は外部接続が標準。--install によるデスクトップ登録後は
  ココ介護のアイコンから利用する。旧試験画面は --legacy-trial に限定。
  新画面の地図選択は稼働地図の照合用で、地図変更や試験Goalの送信は行わない。
  地図YAML・画像・経路・周回条件を開始前に再確認する。地図範囲、通行可能性、
  自己位置は現場での承認が必要。接続表示は監査時の結果。状態・人物表示は更新途絶時に失効。
- ~/.local/state/care_patrol_app に監査とログを保存する。
  ~/.local/share/care_patrol/release のrelease.jsonは別途レビュー・ハッシュ固定が必要。
  APPROVEDは空で、実機ゲートもFalse。旧リリースを登録しない。
  計画ごとに care_c_single または care_c_loop の範囲、地図画像を含むハッシュ、
  実行物、承認記録を検証する。未承認時は接続監査まで。新経路の実機試験は未実施。
- 一時停止は既存サービスを使う。手動保留解除と再開を分ける。
  手動のみの場合、直近の不在画像を手動記録として保存し、不在の連続判定をやり直す。
  その後の人物検知は新しい証拠とACKを要求する。従来のGoalキャンセル、所有権、
  ロック保持中の同一WP再送、受理後の解除処理は維持。手動操作を人物試験の合格に数えない。
  一時停止は非常停止の代用にならない。

## 次の検証

1. tools/nuc_profile_audit.sh 全文をNUCに一度貼り付ける。Git HEAD・index・生ファイル、
   属性、差分キー、追加プラグイン型、インストール済みlaunchのハッシュを読む。
   setupやROSは起動しない。設定ファイルそのものや利用者情報の送付は不要。
2. 機体管理者の校正記録と結果を照合。通常設定の差分を確認してから、
   固定値を単に差し替えず別の承認対象として検討する。
3. 開発PCでPySide6によるLauncher2表示を確認する。今回の開発環境ではPySide6がなく、
   パーサー、模擬Qt部品、実Tk画面で検証した。実機への反映は別途承認後、Git経由に限定。
4. その後の隔離確認では起動元、車輪設定、両速度制限、TF、/scan3、lifecycle、
   外部Goalと停止競合を確認する。走行や解除の承認はこの手順に含まれない。

オフライン再現は固定版Renyaの独立コピーを CARE_RENYA に指定する。

```bash
export CARE_RENYA
export CARE_PATROL_PARENT_FILE="$CARE_RENYA/src/robotbase_waypoint/robotbase_waypoint/waypoint_follow.py"
python3 -B -m pytest -q tools/test_person_area_offline.py tools/test_profile_c.py tools/test_external_patrol.py
```
