# 2026-12-05 Odometry・WAV再監査と卒研専用Launcher監査

## 結論

ChatGPT側の独立監査で再現された2件は、同じ再現条件を回帰試験へ固定したうえで解消した。
GUIを持たない卒研専用Launcherも追加し、既存Follower＋模擬Nav2の隔離環境で起動gateと
走行後guard障害時の既存pause連携を確認した。

既存Follower、既存Launcher、Nav2、Robot、中之島側sourceは変更していない。自動再開、独自速度指令、
人物接近、発話解析、無応答処理、GUI、魚眼、AR、Gemma職員判定は追加していない。

## 再現不具合1: Odometry連続性

修正前は、静止2sample後にOdometryが2秒途絶しても`stationary_count=2`が残り、次の静止1sampleで
3回連続として停止確認できた。修正後は以下を適用する。

- monotonic受信間隔が`odometry_observation_timeout_sec`を超えたらcountを0へ戻す。
- 非zero header timestamp同士の間隔が同timeoutを超えた場合もcountを0へ戻す。
- header timestampが直前以下なら重複・逆順として無視し、countと受信鮮度を更新しない。
- zero stampは実機既定で拒否する。明示的な`allow_zero_odometry_stamp=true`は隔離mockだけで使う。

再現試験では2sample、2秒gap、新規1sample後のcountが1で、停止未確認であることを確認した。
重複、逆順、古いheaderによって停止確認または鮮度更新が起きないことも確認した。

## 再現不具合2: WAV実データ

修正前はheaderの`getnframes()`からdata bytesを計算し、320,000 bytesを宣言した10秒WAVを244 bytesへ
切断しても正常扱いできた。修正後は`readframes(header_frames + 1)`でPCMを実読込し、次を確認する。

- 実読込bytesと`frames * channels * sample_width`が完全一致する。
- sample frame途中で切れていない。
- 実frame数とheader frame数が一致する。
- 従来のrate、channels、width、duration、最小・最大data bytes検証を維持する。

244 bytesへ切断したfileと`.wav.part`はいずれも拒否され、正式`.wav`へrenameされない。正常WAVは
従来どおり検証・昇格する。

## Launcher監査

`thesis_launcher.py`は実Followerをconstructorまで生成し、pause serviceを利用可能にする一方、
以下を満たすまで`start()`を呼ばない。

1. guardがcamera frame取得、YOLO初回推論、pause service discovery、監視timerを完了する。
2. Nav2 Action Serverが到達可能である。
3. 同一readiness世代を2回連続で確認する。
4. guard lock内で現在世代、ready、`MONITORING`を走行開始commit直前に再照合する。

`start()`は1回だけcommitする。Nav2到達確認後のstartが2秒以内に戻らない場合は既存Followerの
shutdown requestで起動を中止する。準備中の人物検出、古いreadiness、ready直後の異常は起動をblockする。

走行後、人物検出に伴うready=falseは`WAITING_FOR_SERVICE`から`STOP_CONFIRMED`までの正常flowとして
区別する。それ以外のcamera、YOLO、guard監視喪失では既存pause serviceへ`data=True`を1回だけ送る。
拒否、service不在、結果不明、既に失敗した人物pauseは自動再送せず、異常終了cleanupへ進む。

SIGINT/SIGTERMおよび異常終了では、独自の速度指令を追加せず、既存Followerの`release_stop()`を
呼ぶ。player、recorder、camera、guard、coordinator、Followerの解放は個別に進め、一部例外で後続を
飛ばさない。

追加した実process SIGTERM試験の初回実行では、Followerをexecutorから外した直後にexecutorを
shutdownし、その後`release_stop()`を呼んでいたため、cancel結果をdrainできず終了code 2となる問題を
再現した。cleanup順序を「nodeをexecutorからremove → guard/coordinator解放 → Follower
`release_stop()` → Follower解放 → executor shutdown」へ修正した。再試験ではcancel resultを受け、
stop holdとreleaseを観測し、終了code 0となった。

## 安全保証の限界

- readiness topicは外部processに対する強制interlockではない。安全な順序は専用Launcherを使う場合に
  限られる。
- software pauseの受付、`/stop=true`、静止Odometryは物理停止の証明ではない。
- DDS断、pause service故障、SIGKILL、process全体停止、駆動系故障ではLauncherだけで停止を保証できない。
- Follower終了cleanupはgoal解決後に`/stop=false`を送る場合がある。process終了前に物理停止へ
  引き継ぐ必要がある。
- C920、実speaker、C920 microphone、実Nav2、車体停止距離は今回未試験である。

よって、物理非常停止と同等の機能を実装できたとは扱わない。実機では監督者、独立非常停止、低速、
隔離区画を必須とする。
