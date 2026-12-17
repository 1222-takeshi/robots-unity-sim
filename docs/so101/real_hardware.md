# SO-101 実機（STS3215）で動かす

sim と同じトピック（`/joint_commands` を購読、`/joint_states` を出力）で動く。起動の引数 `mode` だけで切り替える。
実機はまだ動かしていない。mock（実機なし）までは確認済みで、実機で確かめる項目は末尾にある。

| mode | 動くもの | 実機 |
|---|---|---|
| `sim` | Unity（`so101_unity_bringup` をそのまま起動） | 不要 |
| `mock` | `so101_hardware` のドライバ + STS3215 のレジスタを再現した mock | 不要 |
| `real` | 同じドライバ + シリアルのバス | 必要。`real_enable:=true` が要る |

`use_sim_time` は mock と real で常に false。sim は既定 false（Unity が `/clock` を出すまで。`sim_clock:=true` で true）。

## 配線

- バス: Waveshare の Bus Servo Adapter（USB-C でホストに接続。UART 側のジャンパ／スイッチを確認）に、サーボ 6 台を 3 ピンケーブルで数珠つなぎにする。
- 電源: アダプタの DC 入力に、**サーボの型番（7.4 V 版 / 12 V 版）に合う電圧**の電源をつなぐ。容量は組み立て資料で確認する。USB だけではサーボは動かない。
- ホスト: Linux / ラズパイでは `/dev/ttyACM0` などに見える。Mac では `/dev/cu.usbmodem*`。
  Docker Desktop for Mac のコンテナには USB シリアルを渡せない。実機のドライバは、USB をつないだホスト側の ROS 2（ラズパイ等）で動かし、
  Unity 側の ROS 2 とは同じ ROS_DOMAIN_ID で DDS をつなぐ。
- pyserial が要る（`python3-serial`）。実機のバスを開くときだけ import する。

## サーボ ID を付ける

出荷時はすべて ID 1。**1 台ずつ**バスにつないで付け替える（shoulder_pan=1, shoulder_lift=2, elbow_flex=3, wrist_flex=4, wrist_roll=5, gripper=6）。

```bash
ros2 run so101_hardware so101_scan --port /dev/ttyACM0                 # 見えている ID を表示
ros2 run so101_hardware so101_scan --port /dev/ttyACM0 --set-id 1 3    # ID 1 のサーボを ID 3 にする
ros2 run so101_hardware so101_scan --mock                              # 実機なしで動作確認
```

全台をつないで `so101_scan` を実行し、`found: 1, 2, 3, 4, 5, 6` になることを確かめる。ボーレートは 1,000,000 bps（出荷時の設定）。

## 較正

`ros2_ws/src/so101_hardware/config/calibration_template.yaml` を複製して、実機に合わせる。**テンプレートの値のままでは実機を動かさない**（`calibrated: false` の間、`mode:=real` は起動を拒否する）。

1. 各関節を URDF の 0 姿勢（腕をまっすぐ伸ばした姿勢。`so101_description` の URDF を基準にする）に手で合わせる。トルクは切ったまま。
2. その姿勢でのサーボの位置（ticks, 0〜4095）を `offset_ticks` に書く。`so101_scan` に位置を読む機能はないので、`--mock` を外した `STS3215Bus.read_states` を Python から呼ぶか、ほかの読み取りツールを使う。
3. 正の指令で URDF と逆向きに回る関節は `direction: -1` にする。
4. `min_rad` / `max_rad` を、機械的に当たらない範囲まで絞る（URDF の limit 以内。ケーブル・机との干渉も見る）。
5. すべて確かめたら `calibrated: true` にする。

## 動かす

```bash
# mock（実機なし。Docker の ros-jazzy でそのまま動く）
ros2 launch so101_hardware so101.launch.py mode:=mock

# 実機（腕の周りを空け、電源を入れ、非常時にすぐ電源を切れる状態で）
ros2 launch so101_hardware so101.launch.py mode:=real real_enable:=true port:=/dev/ttyACM0 \
    calibration_file:=<較正済みの YAML> max_velocity_rad_s:=0.5
```

`mode:=real` では `max_velocity_rad_s` が必須（省略すると起動しない）。初回は 0.5 rad/s のような控えめな値を明示する。

実機は、停止期限（`command_timeout_s` = 0.5 s）の根拠文書 `docs/so101/stop_deadline.md` が無ければ起動しない（R-06(f)。
置き場所は launch 引数 `stop_deadline_rationale_file:=<path>` で変更できる）。

安全のための動作（mock で確認済み）:

- 起動時に 6 台すべてが ping に答え、位置が読めなければ、エラーで終了する（終了コード 1）。
- 最初の有効な指令が来るまでトルクは切ったまま。入れるときは、今の位置を目標として書いてから入れる。
  移動は次の周期から開始する。今の位置が較正の範囲外の関節があるときは、トルクを入れずにエラーで終了する（終了コード 1）。境界へ寄せると速度制限を迂回して急に動くため、手で範囲内に戻してから起動し直す。
- 目標は較正範囲内の整数 tick に限り、前回正常書込みからの目標差を、書込み開始間隔（単調時計、計算上は最大 0.2 s）と `max_velocity_rad_s` で制限する。実機は速度の明示が必要。
  範囲内に整数 tick がない場合や公称周期（最大 0.2 s）で 1 tick も進めない設定は起動前に拒否する。NaN / inf と知らない関節名は捨てる。
- 指令が 0.5 s（`command_timeout_s`）来なければ、今の位置で保持する。
  測定欠落や位置・差分の上限により保持できない場合はエラーを通知し、目標を書かず自動再開しない。
  **以前の目標が残り得る。保持不能時の停止方法の決定と独立した停止手段・停止の確認が済むまで実機には接続しない。**
  この 0.5 s の根拠（初速・制動・不安定さ）は `docs/so101/stop_deadline.md` にある。文書が無い状態では実機は起動しない。
- 読めなかった周期の関節は `/joint_states` に含めない（前回値を新しい時刻で配信しない）。受信側では欠測として扱われる。
- 終了（Ctrl-C）でトルクを切る。

## 評価と比較

評価は sim と同じコマンドで、mock / 実機に対してもそのまま動く（`/joint_commands` に送り、`/joint_states` を記録する）。

```bash
SEQ=$(ros2 pkg prefix --share so101_joint_commander)/config
ros2 run so101_eval eval_step_response --ros-args -p sequence_file:=$SEQ/targets_steps.yaml -p run_id:=so101_hw_steps_$(date +%Y%m%d_%H%M%S)
ros2 run so101_eval eval_step_response --ros-args -p sequence_file:=$SEQ/targets_poses.yaml -p run_id:=so101_hw_poses_$(date +%Y%m%d_%H%M%S)
```

2 つの記録を同じ基準で判定し直して、関節ごとの指標の差を出す（入力の記録は書き換えない）。

```bash
# sim と mock／実機（既定の基準）
ros2 run so101_eval compare /eval/<sim の記録> /eval/<mock または実機の記録> --out /eval/compare_<名前>
# 実機向けに緩めた基準（別ファイル。sim の既定の基準は変わらない）
ros2 run so101_eval compare /eval/<sim の記録> /eval/<実機の記録> \
    --criteria $(ros2 pkg prefix --share so101_eval)/config/criteria_hardware.yaml
```

終了コードは PASS 0、FAIL 1、引数・記録の誤り 2、INVALID 4。`criteria_hardware.yaml` の値は実機を見る前に決めた仮の値で、
実機の結果を見て変えるときは、そのファイルの履歴に理由を残す。

## 実機作業のチェックリスト（R-19）

実機でしか確認できない項目をここに集約する。R-19 の受け入れ基準は
`docs/sim2real/requirements.md` の R-19（「SO-101 の安全と性能」）。
項目ごとの出典を添える。出典に合格の目安があるものはそのまま転記し、
無いものは基準を作らず「確認する」までにとどめる。

### 開始前に決める・確認すること

- [ ] ドライバを動かすホストが決まっている（出典: requirements R-19、design §10-1）
  - Docker Desktop for Mac のコンテナには USB シリアルを渡せない。ホスト側の ROS 2 で
    ドライバを動かし、Unity 側とは同じ ROS_DOMAIN_ID で DDS をつなぐ（「配線」の節）。
  - 確認方法: 実機を動かすホストと、そのホストでの起動手順が決まっていること。
  - 制御ホストの候補は Jetson Nano または Mac で、評価のうえ決定する。
    決定するまで、この項目は未完了のままにする。
    GPU ワークステーションは実機の制御には使わず、学習・訓練用とする。
- [ ] 電源ユニットの定格が、使う実物で確認できている（出典: design §10-2、stop_deadline.md）
  - サーボは STS3215-C001 の 7.4 V 版 ×6、アダプタ（Waveshare Bus Servo Adapter）の
    DC 入力は 9〜12.6 V。SO-ARM100 の README にある 5 V 4 A は、その README の値であり
    アダプタの入力仕様ではない。
  - 手持ちの電源ユニットは GJTL 製 AC アダプタ AK36WG-1200350J（出力 12 V 3.5 A）で、
    定格は 2026-11-13 にラベルで確認した。12 V はアダプタの入力範囲（9〜12.6 V）には
    入るが、アダプタは降圧しないのでバスにはそのまま 12 V が出て、7.4 V 版のサーボには
    直接つなげない。
  - 7.4 V の用意は解消した: 手持ちの安定化電源 LONGWEI LW-K3010D（出力 0〜30 V／
    0〜10 A 可変、300 W）を 7.4 V に設定して使う。降圧コンバータや 7.4 V 電源を
    別途用意する必要はなくなった。
  - つなぐときの手順: つなぐ前に出力 7.4 V へ設定し、電流制限を入れてから通電する。
  - 残りの確認事項: 給電経路（アダプタの DC 入力経由か、バスへ直接か）が未確定。
    アダプタの DC 入力の定格は 9〜12.6 V で、7.4 V を入れる使い方はアダプタ側の
    文書の記載に基づくため、経路とバス側の電圧は実機で確認する。
- [ ] 独立した停止手段を確認してから開始する（出典: requirements R-19）
  - 電源スイッチ／非常停止で、ソフトを介さずに止められること。作業範囲内に障害物が
    ないこともあわせて確認する（出典: stop_deadline.md の結論）。
- [ ] 較正 YAML が `calibrated: true` になっている（出典: requirements R-19）
  - 手順は「較正」の節（手順自体も実機では未確認）。`calibrated: false` の間、
    `mode:=real` は起動を拒否する。

### 通信と安全の前提

- [ ] ボーレート 1 Mbps が 7.4 V で通る（出典: design §10-3）
  - 確認方法: 全台をつないで `so101_scan` を実行し、`found: 1, 2, 3, 4, 5, 6` になること。
- [ ] 50 Hz で 6 台を Sync Read で読み切れる（出典: design §10-3。下記の周期の確認でも測る）
- [ ] 読み書きのタイムアウトが 100 ms の安全予算に収まる（出典: so101_hardware の
  driver.py の docstring、requirements R-06(d)）
  - I/O 停止の検出は同期方式（詰まった I/O が戻った時点で検出する）。検出は注入から
    60 ms 以内（CI の試験で担保）で、トルク OFF は検出と同一周期に出るため、指令は
    100 ms の期限内に収まる。ただし戻らない I/O は検出できないので、実機では
    transport の読み書きタイムアウトが 100 ms の予算内に収まることが前提になる。
  - 現在の設定: バスの応答待ちは `DEFAULT_TIMEOUT_S` = 20 ms、シリアルの
    `write_timeout` は 0.1 s。確認方法: 実機で読み書きのハング・切断を注入し、
    100 ms 以内にトルク OFF の指令が出ること（送れない切断は fault を出して終了）。
- [ ] エコーのあるアダプタで、存在しない ID への ping が誤って True にならない
  （出典: 設計前提（2026-11-18 close））
  - 送ったパケットが応答として解析されることがある。対策（ID>0xFD / ERR>0x7F の
    応答を捨てる等）はコード側で実施済み。実機のアダプタで実際に False に
    なるかは未確認。
  - 確認方法: 実機のアダプタで、バスにいない ID へ ping して False になること。
    起動時の「全サーボが ping に答える」確認がこの誤判定で素通りしないこと。
- [ ] serial_transport で開く・閉じるときの挙動を実機で確認する
  （出典: 設計前提（2026-11-18 close））
  - serial_transport の単体テスト（`exclusive=True` で開くことを含む）は実施済み
    。実機で開く・閉じる操作をしたときに、想定外の動きやトルクの残りが
    ないことを確認する。
- [ ] パケット長まわりの扱いを確認する（出典: 設計前提（2026-11-18 close））
  - 引数長の検証（1 パケットの上限 250 バイト）は実施済み。実機の通常操作の
    範囲では上限を超える送信をしない前提で進める。
- [ ] 読み込みのブロックと node の設計前提（出典: 設計前提（2026-11-18 close））
  - 読み込みは最大 20 ms（`timeout_s`）ブロックする。2026-11-18 の計測に基づき、
    node は同期のまま据え置き、読み込み専用スレッド＋キューへの組み替えはしないと
    判断した。再検討の条件は別途記録している。
  - 実機で 50 Hz 運転を始める前に、実機側のホストで周期を再確認する
    （「周期と性能の確認」の節）。
- [ ] レジスタ・パケットの並びが実機と合う（出典: 旧「実機でまだ確かめていないこと」）
  - 公式 SDK の定義に合わせたが、実機との通信は未確認。負荷の符号ビットの位置は
    想定のまま（負荷の単位と N·m への換算も未確認。出典: design §10-5）。
- [ ] 通電時のトルク状態と、通信断・指令途切れのときのサーボ側の挙動
  （出典: design §10-5、旧「実機でまだ確かめていないこと」）
  - サーボ側に期限の仕組みがあるかも含めて、実機で観察して記録する。

### R-06 の実機確認（各 3 回）

出典: requirements R-19。項目は R-06 の (a) 起動時トルク OFF、(b) limit、
(c) 期限切れ、(d) 通信断。

- [ ] 起動はトルク OFF で、最初の有効な指令で現在位置を目標に書いてからトルク ON になる
- [ ] limit: 較正の範囲外の指令でも出力は範囲内、書く目標の速度は上限以内
- [ ] 期限切れ: 指令が 0.5 s（`command_timeout_s`）来なければ現在位置で保持する。
  あわせて stop_deadline.md の未確認事項を測る（次項）
- [ ] 通信断: I/O 異常でトルク OFF になり、自動再開しない（再起動と `real_enable` が要る）

### stop_deadline.md の未確認事項（R-19 で実機確認する）

出典: `docs/so101/stop_deadline.md` の「未確認事項」。

- [ ] 目標が凍ってからのサーボの減速距離・行き過ぎ量（負荷あり）
- [ ] 全姿勢・想定負荷で保持トルクが足りるか（定格トルク 5 kg·cm @7.4 V は仕様値。
  姿勢範囲の確定は design の未解決事項とあわせて行う）
- [ ] 50 Hz で目標を書き続けたときのサーボの追従遅れの実測

### 周期と性能の確認

- [ ] 50 Hz × 10 分で、6 サーボの読み書きの周期が R-03 の基準内（出典: requirements
  R-19、R-03）
  - 目安（R-03 原文）: 1 周期（Sync Read + Sync Write）の処理時間 p99 ≤ 10 ms、
    開始間隔が周期の 1.5 倍（30 ms）を超えた回数 0。
  - 開始間隔の余裕の再確認を含む: mock での完全版（30000 周期）の記録では、共有
    ホスト上の余裕が薄かった（出典: 実測記録。再実行の最悪 29.5 ms 対
    上限 30 ms、初回は 41.2 ms の超過が 1 回）。実機側のホストで同じ基準で測り直す。

### 姿勢範囲と精度

- [ ] 実機試験で使ってよい姿勢の範囲が決まっている（出典: design §10-6）
  - 机・ケーブルとの干渉を見て決める。関節ごとの速度上限の既定値、加速度・トルクの
    上限、P/I/D、デッドバンドも実機の値としては未決（出典: design §10-4）。
- [ ] 既存の steps / poses を `mode:=real` で変更なしに実行し、R-13 の SO-101 を
  各 3 回（出典: requirements R-19）
  - 判定は `so101_eval/config/criteria_hardware.yaml`（実機を見る前に決めた仮の値。
    結果を見て変えるときは、そのファイルの履歴に理由を残す）。回の間のばらつきも
    記録して基準内であること。系間の差の目安（requirements R-13）: 関節ごと
    RMSE ≤ 2.0°、最大誤差 ≤ 5.0°、整定時間の差 ≤ 0.5 s、行き過ぎの差 ≤ 5 ポイント、
    遅れの差 ≤ 40 ms。
  - 手先に求める精度（R-13 の 2°/5° の根拠）は未確認（出典: design §10-7）。
    精度の要件が決まったら基準を見直す。
