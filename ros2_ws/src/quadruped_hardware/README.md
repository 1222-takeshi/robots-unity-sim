# quadruped_hardware

4脚ロボット（mini-quadruped）のハードウェア層パッケージ。
4脚用シミュレーション土台の成果物で、設計は設計メモ「4脚用・ヒューマノイド用
シミュレーション土台の設計」（2026-12-04）§4.2〜§4.4 にある。

構成:

- `quadruped_hardware/profile.py`: `profiles/quadruped/default.yaml`（型式既定）
  の schema（コード既定値・層解決・検証）と、解決済み有効値の正規化ダンプ／
  ハッシュ（resolved_hash）。計算方式は既存2機種（sim2real_drivers、
  so101_hardware）の profile.py と同一で、ゴールデンは
  `test/test_profile.py` に固定する（作業 Q-2）。
- `quadruped_hardware/calibration.py`: 関節の較正（rad ⇔ PCA9685 のカウント）。
  変換は実機ファームウェア（mini-quadruped `quadruped_nano.ino`）の形で、
  脚ごとの direction / offset、膝の共通オフセット（knee_offset_deg、既定 -25°）、
  関節ごとの min / max を `config/` の較正ファイルに置く。プロファイルが持つのは
  rad / SI の世界の量だけで、較正値は較正ファイル側の正である（§4.3）。
- `quadruped_hardware/pca9685.py`: PCA9685 の定数とパルス変換
  （500 µs = 0°、2500 µs = 180°、12 bit カウント）。レジスタの再現は含めない
  （設計メモ §8 の判断事項7）。
- `quadruped_hardware/model.py`: 動きのモデル。パルス→角度変換の背後に
  一次遅れ＋むだ時間を置く（量子化は 12 bit 分解能として変換に含まれる）。
  MG90S の応答特性の実測値はまだないため、時定数・むだ時間は仮のパラメータで、
  対象値の実測は mini-quadruped 実機側のベンチ確認に依存する（設計メモ §9）。
- `quadruped_hardware/mock.py`: mock バス。書き込み口だけを受け、背後に
  動きのモデルを置く（レジスタ再現なし）。
- `quadruped_hardware/driver.py`: ドライバ本体（ROS 非依存）。共通基盤の
  安全コアを継承する: 起動は出力 OFF 待機、最初の有効な指令で現在位置を
  書いてから出力を入れる、指令の鮮度期限で安全状態、NaN・未知関節名の破棄、
  I/O 異常で出力 OFF・自動再開なし。安全状態の「内容」は設計上の判断事項
  （設計メモ §8 の項目2）のため、`_safe_state_targets()` を差し替え点として
  残し、仮の実装（現在位置の保持）だけを置く。内容は決めていない。
- `quadruped_hardware/node.py`: ノード（`quadruped_driver`）。トピックは
  sim と同じ `/joint_commands` 入力、`/joint_states` 出力、50 Hz。

## 状態の意味（mock と実機で違う）

MG90S は位置を読み戻せず、PCA9685 は出力専用のため、実機の `/joint_states` は
実測ではなく「最後の指令＋ドライバ内の動きのモデルによる推定」になる
（設計メモ §4.2）。mock の状態はモデルの真値。この区別はバスの `state_kind`
（mock は `model_truth`、実機側は `estimate`）で表し、ノードは起動ログに
`state_kind` と較正ファイル名を残すので、記録の meta と評価で区別できる。

## 起動

```sh
ros2 launch quadruped_hardware quadruped.launch.py mode:=mock
# 共通入口から:
ros2 launch sim2real_bringup bringup.launch.py robot:=quadruped mode:=mock
```

- `mode:=sim` は Unity 側の Quadruped 資産がまだないため起動できない（Q-7）。
- `mode:=real` は `real_enable:=true` と `max_velocity_rad_s` の明示と、
  `calibrated: true` の較正ファイルが必要。ただしホストから PCA9685 への
  接続形態（実機では Arduino Nano 互換機が間に入る）が未定義のため、骨格では
  起動条件の検査までを行い、接続自体は行わない。接続は後続作業で足す。
- `/imu` は骨格では出さない。実機の MPU-6050 と姿勢推定は歩容・姿勢推定
  ノード（Q-6）側の範囲。

較正テンプレートは `config/calibration_template.yaml`。チャンネル割当だけは
実機ファームウェアの実績（股 0/2/4/6、膝 1/3/5/7）で、それ以外は仮の値。
