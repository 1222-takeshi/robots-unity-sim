# SO-101 MoveIt 2 の軌道の受け口の設計

MoveIt で計画した軌道を、シミュ（Unity）でも実機（STS3215）でも、
計画側を変えずに実行できるようにするための受け口の設計。
検証基準と結果は `docs/so101/moveit_verification.md`。

## 全体のつながり

```
MoveIt (move_group)
  |  計画: /plan_kinematic_path 等
  |  実行: moveit_simple_controller_manager が
  |        FollowJointTrajectory アクションで軌道を渡す
  v
so101_trajectory_bridge（受け口、この設計の対象）
  /arm_controller/follow_joint_trajectory      アーム5関節
  /gripper_controller/follow_joint_trajectory  グリッパ1関節
  |  /joint_commands (sensor_msgs/JointState, rad) を 50 Hz で流す
  |  /joint_states で到達を確認する
  v
so101_hardware ドライバ（mode:=sim / mock / real）
  Unity / モック / STS3215 実機
```

## 設計の決め

1. **受け口は FollowJointTrajectory（control_msgs）にする。**
   MoveIt の標準のコントローラ接続（moveit_simple_controller_manager）が
   そのまま使え、将来 ros2_control の実機コントローラへ替える場合も
   計画側（move_group の設定）はコントローラ名と関節の対応だけの話で済む。

2. **計画グループは2つ。**
   - `arm`: base_link → gripper_frame_link のチェーン（5関節:
     shoulder_pan, shoulder_lift, elbow_flex, wrist_flex, wrist_roll）。
     運動学は KDL。
   - `gripper`: gripper 関節だけの1関節グループ。URDF では gripper 関節が
     gripper_link から枝分かれした先にあるため、チェーンには入らない。
     関節空間でのみ計画する（IK は使わない）。

3. **受け口はドライバの mode を知らない。**
   受け口が見ているのは /joint_commands と /joint_states だけ。
   後ろが Unity（sim）でもモックでも実機（real）でも、計画側と受け口は
   無変更。差し替えはドライバ側の起動（so101.launch.py の mode）だけで済む。

4. **安全の仕組みは迂回しない。**
   受け口はドライバの前段に立つだけで、安全の判定はすべてドライバ側に
   残す: 較正ファイルの確認（calibrated でなければ実機は起動しない）、
   較正範囲のチェック、速度上限（max_velocity_rad_s）、指令の鮮度期限
   （0.5 秒。受け口は実行中 50 Hz で送り続けるので途切れない）。
   受け口側でも最後の砦として、指令を URDF の位置制限の内側に丸める。
   さらに MoveIt 側の joint_limits.yaml で速度を 1.5 rad/s に絞り、
   ドライバのソフト上限（2.0 rad/s）より内側で計画させる。

5. **指令は常に関節6つ全部の形で送る。**
   対象外の関節は直前の目標を保持する（ドライバの指令の形を
   既存の so101_joint_commander と揃えるため）。アームとグリッパの
   ゴールが同時に来た場合は、実行できるのは1つだけで、もう一方は
   中断で返す（MoveIt の実行は通常は逐次的で問題にならない）。

6. **到達の判定は受け口が /joint_states で行う。**
   軌道の最終点に対して、対象関節の誤差がゴール公差（指令にあればその値、
   無ければ 0.01 rad）以内に 0.3 秒続いたら成功。時間内（軌道時間＋15 秒）に
   届かなければ GOAL_TOLERANCE_VIOLATED で中断する。ドライバ側の状態配信が
   そのまま判定に使えるので、mode によらず同じ物差しで測れる。

## 隔離モックでの停止と結果の確認

通常の `verify_moveit.py` は MoveIt の `/execute_trajectory` を使う。
隔離モックで停止契約を確認する場合は、次のように待ち時間を秒単位で明示する。
`SECONDS` には正の有限値を指定する。既定値はない。

```sh
ros2 run so101_moveit_config verify_moveit.py --stop-contract --result-wait-s SECONDS
```

このモードでは `/plan_kinematic_path` で計画し、アームまたはグリッパの
`FollowJointTrajectory` に直接送る。実行中に検証クライアントへ Ctrl+C を送ると、
そのクライアントが出したゴールだけを取り消す。受け口は取消を受理した時点で
そのゴールの指令発行を止める。クライアントは取消応答と終端結果を別々に扱い、
同じゴールの終端結果に `CANCELED` が届いたときにその状態を報告する。

計画要求と実行ゴールには、それぞれ送信時点から単調時計で期限を設ける。
実行の期限にはゴール受付、取消、結果配送を含む。停止操作や取消応答で期限は延びない。
応答が期限に間に合ったかは、クライアント側で応答を受け取った時点で判定する。
期限までに計画応答または実行の終端結果が届かなければ、該当段階で
`result unknown` を一度報告して終了する。実行を始めた後は、プランナーの
稼働状況にかかわらず受け口の結果を待つ。再実行の前に指令と関節の状態を個別に確認する。

## ファイルの対応

| 役割 | 場所 |
|---|---|
| SRDF・運動学・関節制限・コントローラ対応 | `ros2_ws/src/so101_moveit_config/config/` |
| move_group と受け口の起動 | `ros2_ws/src/so101_moveit_config/launch/moveit.launch.py` |
| 受け口の実装 | `ros2_ws/src/so101_trajectory_bridge/so101_trajectory_bridge/bridge_node.py` |
| 検証スクリプト | `ros2_ws/src/so101_moveit_config/scripts/verify_moveit.py` |
| MoveIt 入り検証用イメージ | `docker/ros-jazzy-moveit/Dockerfile`（標準の ros-jazzy イメージは変更しない） |

## 実機へ差し替えるときに変わるもの・変わらないもの

- 変わらない: move_group の設定一式、受け口、計画する側のコード。
- 変わる: ドライバの起動だけ（`mode:=real real_enable:=true
  max_velocity_rad_s:=... port:=... calibration_file:=...`）。
  実機の較正範囲が URDF の制限より狭い場合は、ドライバ側が範囲外の指令を
  止める。計画側でも実機の範囲に合わせたい場合は、較正後に
  joint_limits.yaml へ位置制限を追記する運用にする（現時点では未実施。
  実機の較正が済んでから決める）。
