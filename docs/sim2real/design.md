# sim-to-real 基盤 設計（1 ページ）

対象: SO-101 アーム（STS3215）、2 輪車両（diff-drive-robot）、倒立二輪（inverted_pendulum）。
数値の合否は [requirements.md](requirements.md)（R-xx）が正。この文書の数値は説明用。
SO-101 の実機の手順・配線・較正は [docs/so101/real_hardware.md](../so101/real_hardware.md)（ここでは繰り返さない）。

## 1. 構成
```mermaid
flowchart LR
  L["launch: mode:=sim|mock|real（+ replay）"] --> S["sim: Unity + topic bridge + DomainRandomizer"]
  L --> D["driver node（mock / real）\n安全処理を内蔵"]
  D --> B{{"バス（transport）"}}
  B -->|mock| MK["レジスタ再現 mock（背後に動きのモデル）"]
  B -->|real| DRV["STS3215 / Pico+L9110S / XL330"]
  UP["上位入口（公開トピック）\n/joint_commands /cmd_vel"] --> S
  UP --> D
  S --> PUB["/joint_states /tf /odom /imu /scan"]
  D --> PUB
  PUB --> EV["sim2real_eval: record → compare"] --> ID["sim2real_sysid → params_fit.yaml → Unity"]
```
- **境界は公開トピック**。sim・mock・real は同じトピック（名前・型・単位 SI・frame・publisher QoS）で入出力し、上側（評価、上位の制御ノード）は mode を知らない。ros2_control は使わない。
- 倒立二輪の `balance_controller` は既存のノードのまま、`/imu` を購読して車輪の指令トピックへ出す。driver はその指令を受ける側（トピック名は実装時に既存のものに合わせる）。
- `/imu` `/scan` も mode が変えるのは供給元だけ（sim は Unity、mock は合成、real は各ドライバ、replay は bag）。
- TF: `robot_state_publisher` が関節由来と静的 frame を出す。2 輪車両の odom→base_link は driver が出す。

## 2. 切り替え
- **`mode` が唯一のスイッチ**。SO-101 は `ros2 launch so101_hardware so101.launch.py mode:=sim|mock|real`（単独で動く。sim は `so101_unity_bringup` を include）。
- 共通の入口 `ros2 launch sim2real_bringup bringup.launch.py robot:=so101|diffdrive|pendulum mode:=…` は、robot ごとの launch へ**同じ `mode` を渡すだけ**にする。`replay` は共通の入口だけが持つ追加の mode。
- mode が変えるのは ① 動かす node（Unity かドライバか）と transport、② センサ供給、③ `use_sim_time` だけ。トピック名・型・frame・公開 QoS は共通。差は R-01 で守る。
- `use_sim_time`: **sim だけ true にできる**（Unity が `/clock` を出すまでは false。SO-101 は `sim_clock:=true`）。mock・real は常に false。**唯一の拡張として replay も `/clock` で動くので true**。launch が mode から決め、上書きは拒否（R-05）。
- 検証用の `check:=launch|start`: `launch` は launch の組み立てと引数の解決だけ、`start` は node を起動して公開グラフを採る。real は、実機なしでは **pty の擬似バス（transport=serial の本物のコード）で `start` まで**確認し、実機は NOT-RUN（R-01）。

## 3. ドライバ node・状態・安全
**plain なトピックのドライバ node**（SO-101 は `so101_hardware` の `so101_driver`）。`/joint_commands`（`sensor_msgs/JointState`、position [rad]）を購読し、`/joint_states`（position [rad]、velocity [rad/s]）を出す。2 輪車両は `/cmd_vel`（Twist）を購読して `/odom` `/joint_states` を出し、倒立二輪は車輪の effort 指令を購読する（新しい実機の事実は足さない）。安全処理は driver node に内蔵する（2 輪車両・倒立二輪も同じ形の node で、ROS 非依存の部品として持つ）。
- 状態（real）: 起動（ポートを開く、全 ID を ping、較正済みか確認。失敗なら終了コード 1）→ **トルク OFF のまま待つ**→ `real_enable:=true` のときだけ、最初の有効な指令で**現在位置を目標に書いてからトルク ON**（古い指令は使わない）→ 異常（I/O 失敗）でトルク OFF。異常のあとは**自動で再開せず**、再起動と `real_enable` を要する（R-06）。終了（Ctrl-C）でトルク OFF。
- **指令の鮮度は node が受信時刻で見る**。期限切れで安全状態: SO-101=現在位置で保持（既定 0.5 s。Unity の `Hold` と同じ。`KeepLastTarget` は使わない）、2 輪車両=速度 0（300 ms）、倒立二輪=effort 0（200 ms）。NaN/Inf と未知の関節名は捨て、鮮度も更新しない。
- I/O は時間上限付き（1 回の読み書き ≤ 周期の 2 倍、再試行 ≤ 3 回）。超えたらトルク OFF を試みる。プロセス停止・USB 切断は node では防げないので、**独立した停止手段**（電源スイッチ／非常停止、Pico のファームウェアの 300 ms 期限）を実機試験の前提にする（R-19）。必要なら指令トピックの鮮度だけを見る薄い監視 node を別プロセスで足せる。
- limit は URDF の velocity=10・effort=10 を使わない。**位置**は較正 YAML の関節ごとの min/max（URDF `so101_new_calib` の範囲の内側）、**速度**は driver 設定の関節ごとの `max_velocity_rad_s`（既定は未決: §10）。`calibrated: false`、または位置・速度の上限が無ければ real は起動しない。加速度・トルクの上限は未決（§10）。停止期限は根拠（初速・制動・倒立の不安定さ）を書いてから決める（初期値は既存の設定）。
- sim 側は Unity とトピックだけ（サービスは使わない。Endpoint は応答待ちで ROS→Unity が止まる: F1_README）。reset は §6。

## 4. インターフェース（SO-101 の事実は SO-101 の実機計画に合わせた。ほかは初期案）
| | SO-101 | 2 輪車両 | 倒立二輪 |
|---|---|---|---|
| 入力 | `/joint_commands`（JointState） | `/cmd_vel`（Twist） | `/imu`（controller 入力）、車輪の effort 指令 |
| 出力 | `/joint_states`, `/tf` | `/odom`, `/imu`, `/scan`, `/joint_states`, `/tf` | `/imu`, `/joint_states`, `/tf` |
| 周期 | 50 Hz | 50 Hz、`/scan` は機器の周期 | 100 Hz |
| frame | base_link→各リンク | odom→base_link、imu_link、laser_frame | base_footprint、imu_link |
| 実機の素子 | STS3215-C001（7.4 V）×6、半二重 TTL | Pico + L9110S（PWM 開ループ、上限 75%。エンコーダ未実装: OQ-05〜07） | XL330 ×2（電流制御）、MPU-6050 |
- **SO-101**: ID は shoulder_pan=1, shoulder_lift=2, elbow_flex=3, wrist_flex=4, wrist_roll=5, gripper=6（LeRobot の順。出荷時は全て ID 1 なので 1 台ずつ付け替える）。既定のボーレートは 1 Mbps（7.4 V では未確認、設定可能）。4096 カウント/周。較正 YAML は関節ごとに offset・direction・min/max（LeRobot の手順。テンプレートは「実機で較正が必要」と明記）。位置の範囲 [rad]: pan ±1.91986、lift ±1.74533、elbow ±1.69、wrist_flex ±1.65806、wrist_roll −2.74385〜2.84121、gripper −0.174533〜1.74533。
- 単位は SI。度・カウント・PWM・電流の生値への変換は driver の 1 か所だけ。sim の内部経路の `/robot_joint_commands` `/robot_joint_states` は公開契約に含めない。
- QoS: **publisher は全公開トピックを reliable・volatile・depth 10**（`/tf_static` は transient_local）。subscriber は `/imu` `/scan` を SensorDataQoS にしてよい。bag は QoS override ファイルで記録/再生する。
- 遅れ: 倒立二輪の閉ループでは Unity↔TCP↔ROS の遅れが効く。F1 の RTT（p50 2.4 ms）は擬似クライアントの値なので、**Unity 込みで測り直す**（R-07）。

## 5. 評価の流れ（既存の `so101_eval` を変えずに使う）
1. SO-101 は既存の `so101_eval`（`eval_step_response` の steps / poses）を **mode:=sim|mock|real のどれでもそのまま**実行する。結果は `so101_eval` の run ディレクトリ（steps.csv、samples.csv、run.json）。`sim2real_eval run` はこれを呼び、隣に `meta.json`（git SHA と dirty、mode、seed、clock_source、URDF/較正/Unity 設定/シナリオ/コンテナの hash）を足す。`so101_eval/metrics.py` は移さない。2 輪車両・倒立二輪は bag（mcap）＋ meta.json。
2. 時刻は**指令イベントを 0 とする**（SO-101 は `so101_eval` のステップ時刻のまま）。合否の遅れ・過渡の指標は**補正しない値**。相互相関（±200 ms）は「形の比較」として別に報告し、補正量を引かない。
3. `sim2real_eval compare <結果 A> <結果 B> [--reference <実機の基準ファイル>]`（許可する組: sim/real, sim/mock, mock/real, 同 mode）。入力は 2 つの結果ディレクトリで、読むだけ。robot・scenario・URDF・指令列の hash が一致しないとエラー。**実機の基準ファイル**は実機向けに緩めた単独基準（SO-101 は `so101_eval/config/criteria_hardware.yaml`）で、実機を見る前に決めて固定する。SO-101 の比較は `so101_eval compare` と同じ判定を使い、重複して実装しない。
4. 2 輪車両は独立した位置の実測（床の目印等）を ground truth に宣言したシナリオだけ評価する。無ければ NOT-RUN。

## 6. 同定と domain randomization
- **同定**（`sim2real_sysid`）: 入力は eval の記録。励起はステップ複数振幅、チャープ、低速ランプ。推定対象と固定する量、観測、励起条件、識別可能性の判定（感度・条件数）を明記し、**識別不能なら推定せず「不可」を返す**。対応表（推定量⇔Unity の項目）を README に置く。
  SO-101: stiffness/damping/jointFriction/遅れ（forceLimit は飽和データがあるときだけ）。2 輪車両: PWM→速度の不感帯とゲイン（車輪速度の観測が前提）。倒立二輪: トルク定数、摩擦、遅れ、IMU のバイアス/雑音。回復（合成データ）と予測の改善（保持データ）は別の試験（R-15）。
- **reset の取引**: `/sim/reset_request`（`std_msgs/String` の JSON: episode_id, seed）→ Unity が**物理ステップの境界で** reset・DR 適用・指令キュー破棄をまとめて行い → `/sim/reset_done`（episode_id, physics_step, params_hash）。評価は done を受けてから始める。同じ episode_id の再送は無視（冪等）。
- **DR**（`DomainRandomizer`）: 範囲は設定ファイル。サンプリングは固定仕様（SplitMix64 を `seed` と `episode_id` で初期化、キー名の昇順に引く、一様は上位 53 bit、正規は 2 つの一様乱数からの log/cos 変換 z=√(−2 ln u1)·cos 2πu2）で、既知 seed の期待値を golden にする。質量を変えたら慣性も同じ倍率で変える。引いた値は `episode_params.jsonl` と `/sim/randomization` に残す。保証するのは**値の再現**（物理の軌跡ではない）。

## 7. 実機なしの検証
- **mock**: SO-101 は **STS3215 のレジスタを再現する transport**（`so101_hardware` の mock）。本物と同じプロトコルの符号化・復号を通り、その背後に動きのモデル（一次遅れ + むだ時間 + 雑音。位置は 4096 カウント/周 ≒ 0.088° に量子化）を置く（R-02）。2 輪車両・倒立二輪の mock は同じ形（レジスタ相当の入出力の背後に動きのモデル）。
- **STS3215 のプロトコル**: pty の擬似バスで符号化/復号と異常（分割/連結受信、遅延、部分欠落、古い応答、切断・再接続）を注入（R-03、プロトコルの試験として維持）。実バスの周期・半二重・USB 遅延は擬似バスでは再現できないので実機試験（R-19）。
- **replay**: 2 層。厳密な再現は DDS を使わない固定刻みの harness、DDS 経由の再生（`ros2 bag play --clock`）は完走と件数の統合試験。bag の過去の指令は `/reference/…` に退避（R-08）。
- **Unity 込みの統合**（Mac）: 既知の指令・遅れ・欠落・reset・Endpoint 再起動を通し、関節の順・符号・単位・frame・clock を確かめる（R-21）。
- 実機なしで保証できる範囲と、実機認定の項目（NOT-RUN）を分けて記録する。

## 8. 段階
| 段階 | 内容 | 完了条件 |
|---|---|---|
| P1 | `so101_hardware`（sim/mock/real の launch、レジスタ再現 mock、擬似バス試験）、`sim2real_bringup`、`/clock`、2 輪車両・倒立二輪は driver の枠 | R-01〜R-06, R-08, R-09, R-21, R-23 の CI/Mac 項目 |
| P2 | `sim2real_eval` の run/compare、SO-101 の sim↔mock 比較、倒立二輪の遅れ測定（R-07） | R-07, R-10〜R-14 の CI/Mac 項目 |
| P3 | `sim2real_sysid`、`DomainRandomizer`、reset の取引 | R-15〜R-18 の CI/Mac 項目 |
「段階の完了」は CI/Mac で実行できる項目の合格。実機の項目（NOT-RUN）は別に「実機認定」として管理する。1 Issue = 1 PR（目安 300 行）。Unity 側の 2 輪車両・倒立二輪のアセットは F2 以降。

## 9. リスク
- Unity↔ROS の閉ループ遅れで倒立二輪の sim が実機より不安定になる → R-07 の測定と遅れ注入の A/B で切り分ける。
- 2 輪車両は車輪径・車輪間距離・エンコーダが未確認（OQ-05〜07）。埋まるまで odom の精度比較はできない。
- PhysX は非決定的。DR は値の再現だけを保証する。
- Humble/Jazzy の API 差。倒立二輪の設計書は「Ubuntu 24.04 + Humble」だが Humble の対象は 22.04。実機側の OS/distro を決める必要がある。
- 基準を結果を見て動かす誘惑 → 変更は requirements.md の履歴に残す。

## 10. SO-101 実機についての未解決事項（確定済みの事実は §4 と real_hardware.md）
1. **実機のドライバを動かす場所**: Docker Desktop は USB シリアルを渡せない。`so101_hardware` の node を Mac のホスト側で直接動かすか、別の Linux ホストで動かすか。Unity 側との DDS のつなぎ方もこれで決まる（ラズパイは前提にしない）。
2. **電源**: SO-ARM100 の README は 5 V 4 A、Waveshare アダプタの入力は 9〜12.6 V。7.4 V 版のサーボに何を使うか。→ 解消済み：手持ちの安定化電源 LONGWEI LW-K3010D（出力 0〜30 V／0〜10 A）を 7.4 V に設定して使う。設定手順（つなぐ前に出力 7.4 V へ設定し、電流制限を入れてから通電する）と残りの実機確認（給電経路・バス側の電圧）は、実機チェックリスト（real_hardware.md の R-19）で管理する。
3. ボーレート 1 Mbps が 7.4 V で通るか。50 Hz で 6 個を Sync Read で読み切れるか。
4. 関節ごとの速度上限の既定値（URDF の 10 rad/s は実機の値ではない）。加速度・トルクの上限、P/I/D、デッドバンド。
5. 負荷（load）の単位と N·m への換算。通電時のトルク状態、通信断・指令途切れのときのサーボ側の挙動（期限があるか）。
6. 実機試験で使ってよい姿勢の範囲（机・ケーブルとの干渉）、非常停止の方法。
7. 手先に求める精度（R-13 の 2°/5° の根拠）。
