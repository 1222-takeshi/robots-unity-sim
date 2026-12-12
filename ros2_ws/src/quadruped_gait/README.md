# quadruped_gait

4脚ロボット（mini-quadruped）の歩容生成と姿勢推定のパッケージ。
mini-quadruped の参照実装（`software/gait.hpp`・`posture.hpp`・`leg_ik.hpp`）
の ROS 2 移植で、4脚用シミュレーション土台の成果物。設計は設計メモ
「4脚用・ヒューマノイド用シミュレーション土台の設計」（2026-12-04）
§4.2・§5.2 にある（作業 Q-6）。

歩容・姿勢推定ノードは sim / mock / real で共通にし、替えるのはドライバと
供給元だけにする（設計メモ §5.2）。このパッケージは mode を知らない。

構成:

- `quadruped_gait/leg_ik.py`: 2リンク脚の FK / IK（参照実装 `leg_ik.hpp`
  の移植。内部はラジアン・mm、到達不能は ValueError）。
- `quadruped_gait/gait.py`: トロット歩容生成（参照実装 `gait.hpp` の移植。
  対角ペア位相差 0.5、支持期は直線・遊脚期は楕円、`generate_cycle()` は
  サーボ角 [deg] の1周期分）。数値挙動と既定値は参照実装のまま。
- `quadruped_gait/posture.py`: 姿勢推定（参照実装 `posture.hpp` の移植。
  加速度からの傾斜と、alpha = 0.98 の相補フィルタ）。
- `quadruped_gait/params.py`: 歩容パラメータの読み元（後述）。
- `quadruped_gait/gait_node.py`: ノード（`quadruped_gait_node`）。
  `/cmd_vel` を購読し、50 Hz で `/joint_commands`（JointState、
  position [rad]）を出す。
- `quadruped_gait/posture_node.py`: ノード（`quadruped_posture_node`）。
  `/imu` を購読し、pitch / roll の推定を `/posture`
  （geometry_msgs/Vector3Stamped、x = roll・y = pitch [rad]）へ出す。

## /cmd_vel との対応づけ（gait_node）

参照実装の歩容は stride と周期が固定で速度の大きさを持たないため、
ノード側の対応づけは次のとおりとする（歩容生成そのものの数値は
参照実装のまま）:

- `linear.x` の符号 → `direction`（+ = 前進、- = 後退）。大きさは使わない。
- `angular.z` → `turn`。`turn_full_scale_rad_s`（既定 1.0 rad/s）で
  turn = ±1 になるよう線形に対応づけ、[-1, 1] でクランプする。
  符号は ROS（angular.z > 0 で左旋回）と参照実装（turn > 0 で左旋回）
  で一致する。
- 両方が 0、未受信、または `cmd_timeout_s`（既定 0.5 s）より古い指令は
  静止として扱い、全脚の足先を股の真下に置く中立姿勢を出す。
- 位相は 1 周期を `steps_per_cycle` 刻みで進める（50 Hz × 40 刻み =
  0.8 s/周期）。

関節角の約束は quadruped_description の URDF と同じ
（q_hip_pitch = -a1、q_knee = -a2）。サーボ角への変換（servo_center /
dir / offset）と較正はドライバ側（quadruped_hardware の較正ファイル）が
正で、このノードは関節角 [rad] だけを出す。gait.py の `to_servo_angles`
は参照実装との数値照合のために移植してある。

## 姿勢推定（posture_node）

- 加速度は [m/s^2] → [g]（`gravity_m_s2` = 9.80665 で割る）、ジャイロは
  [rad/s] → [deg/s] へ変換し、参照実装の約束どおり pitch 率 = +gy、
  roll 率 = +gx を渡す（センサ軸が胴体軸に一致する前提。URDF の
  imu_link は base_link と同軸）。
- dt は /imu の header.stamp の差分。stamp が無い・単調でない・1 秒を
  超える場合は `nominal_dt_s`（既定 0.02 s、参照実装の更新周期）を使う。
- 出力の符号は参照実装の定義（pitch > 0 で機首下げ、roll > 0 で左側が
  上）のままで、ROS の RPY の並びと一致する。yaw は推定しない（0）。
- 推定値 [deg] は実機の姿勢ログ（`P <pitch_deg> R <roll_deg>`、
  mini-quadruped の `posture_log_stats.py` が読む形式）の pitch / roll と
  同じ量になる。

## 歩容パラメータの読み元

歩容パラメータの置き場（制御・シナリオ側か、個体プロファイルに寄せるか）
は設計上の判断事項（設計メモ §8 の項目3）で未決定。そのため読み元は
差し替え可能な形にし、優先順位は

  コード既定値（= 参照実装の GaitConfig の値）
  ← YAML ファイル（`params_file`。同梱の `config/gait_params.yaml` が例）
  ← ROS パラメータ（各項目をノードのパラメータとして上書き可能）

とする。当面は参照実装の値をそのまま使う。判断が決まれば、読み元の
差し替えは params.py とノードの宣言部だけで済む。プロファイル
（profiles/quadruped）は読み元に含めていない（幾何の正の置き場も
判断事項 §8 の項目1 で未決定のため）。サーボ変換の較正値は読み元に
含めない（ドライバ側の較正ファイルが正）。

## 起動

```sh
ros2 launch quadruped_gait quadruped_gait.launch.py
ros2 run quadruped_gait quadruped_gait_node --ros-args -p stride_mm:=30.0
ros2 run quadruped_gait quadruped_posture_node
```

ドライバ（quadruped_hardware）と組み合わせると `/cmd_vel` から実機 /
mock まで通る。共通入口（sim2real_bringup）への組み込みはこのパッケージ
の範囲外（launch はドライバ側と独立に起動する）。

## 検証

- `test/test_leg_ik.py`・`test/test_gait.py`・`test/test_posture.py`:
  参照実装の検証テスト（mini-quadruped `software/tests/test_main.cpp` の
  [IK]・[1]〜[7]）の流用。許容差も参照実装のまま。
- `test/test_golden.py`: 参照実装（C++）の出力そのもの
  （`test/golden_reference.txt`、生成の出典はファイル冒頭参照）と
  移植の出力が一致することの照合（許容差 1e-9）。
- `test/test_gait_node.py`・`test/test_posture_node.py`: ノードを起動し、
  /cmd_vel → /joint_commands が参照実装の歩容サイクル上の値になること、
  /imu → /posture が静止傾斜に収束することを見る。
