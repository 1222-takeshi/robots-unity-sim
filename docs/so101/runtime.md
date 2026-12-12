# SO-101: ROS 2 との接続（Unity 側の部品と ROS 2 側のパッケージ）

対象: `unity/Assets/Robots/SO101/Runtime/`、`Editor/Setup/`、`Tests/Editor/`、`ros2_ws/src/so101_{joint_commander,unity_bringup,eval}`。

## 1. 構成
```
ROS 2 (ros-jazzy コンテナ)                          Unity (Mac)
so101_joint_commander ──/joint_commands──▶ Endpoint 10001 ──▶ SO101JointCommandSubscriber ─▶ ArticulationBody.xDrive.target [deg]
so101_eval            ◀─/joint_states──── Endpoint 10001 ◀── SO101JointStatePublisher (50 Hz) ◀ jointPosition/jointVelocity [rad]
robot_state_publisher ◀─/joint_states   → /tf → Foxglove
```
- 型はどちらも `sensor_msgs/msg/JointState`。`name` と `position` は必須、関節名は URDF のまま、`header.frame_id` は空。トピック名は Inspector で変えられる。
- Unity とのやり取りはトピックだけ（サービスは使わない）。部品は `Assets/Robots/SO101/` に置き、`Packages/` には入れない。
- 単位: ROS 側は rad・rad/s。ドライブの target と可動範囲は度。変換は `SO101JointMath` の 1 か所だけ。
- 物理の Fixed Timestep は 0.005 s（Project Settings > Time）。`SO101Arm` は値が違えば警告するだけで、変えない。

## 2. Unity 側
| ファイル | 役割 |
|---|---|
| `Runtime/SO101JointMath.cs` | 関節表（名前・可動範囲・子リンク）、rad↔deg、範囲内への制限、指令の検証、時刻の変換。UnityEngine に依存しない |
| `Runtime/SO101DriveConfig.cs` | 関節ごとの stiffness / damping / forceLimit / jointFriction / angularDamping / 符号（ScriptableObject） |
| `Runtime/SO101JointMap.cs` | 関節名 → ArticulationBody（`UrdfJoint.jointName`、無ければ子リンク名で探す） |
| `Runtime/SO101Arm.cs` | Prefab のルートに付ける。対応表を作り、ドライブ設定を書き込み、リンク同士の衝突を無効にする |
| `Runtime/SO101JointCommandSubscriber.cs` | `/joint_commands` を購読して target を設定（範囲内に制限、知らない名前と NaN は無視、長さ違いは破棄、途切れたら timeoutBehavior に従う） |
| `Runtime/SO101JointStatePublisher.cs` | `/joint_states` を 50 Hz で publish（stamp の既定は WallClock、/clock が入ったら PhysicsTime） |
| `Runtime/SO101SelfCollision.cs` | アームの Collider の組すべてに `Physics.IgnoreCollision` |
| `Editor/Setup/SO101RuntimeSetup.cs` | 一度きりのメニュー: Prefab に上の部品を付け、`Config/SO101DriveConfig.asset` を作り、URDF Importer の Controller を外し、timeoutBehavior を KeepLastTarget にする（Prefab と開いているシーン） |
| `Tests/Editor/SO101JointMathTests.cs` | EditMode テスト |

### 2.1 手順（取り込みの後に 1 回）
1. `Robots/SO101/3. Add runtime components to prefab`（batchmode なら `-executeMethod Robots.SO101.Editor.Setup.SO101RuntimeSetup.AddRuntimeComponents`）。
2. Robotics > ROS Settings: Protocol = ROS2、ROS IP = 127.0.0.1、ROS Port = **10001**。
3. シーンに Prefab を置いて Play。Console に `[SO101] subscribe /joint_commands` と `[SO101] publish /joint_states every 4 steps (50.0 Hz)` が出ることを確かめる。
4. 生成した `.asset`・`.prefab`・`.meta` はコミット前にサイズを確かめる（Robots/SO101/1. Check import）。

### 2.2 Inspector の設定
| 部品 | 項目 | 既定 | 備考 |
|---|---|---|---|
| SO101JointCommandSubscriber | topic / topicNamespace | `/joint_commands` / 空 | ros2_control に移るときは `/robot_joint_commands` |
| | cmdTimeout / timeoutBehavior | 0.5 s / Hold（Setup メニューを通した Prefab は KeepLastTarget） | Hold: 途切れた時点の位置を目標にする。KeepLastTarget: 最後の目標のまま（`ros2 topic pub --once` でも最後まで動く） |
| SO101JointStatePublisher | topic / topicNamespace | `/joint_states` / 空 | ros2_control に移るときは `/robot_joint_states` |
| | rateHz | 50 | 物理ステップの整数倍に丸める（0.005 s なら 4 ステップごと） |
| | stampSource | WallClock | Unity が `/clock` を出すようになったら PhysicsTime（`Time.fixedTimeAsDouble`）にし、ROS 側を `use_sim_time:=true` にする |
| SO101DriveConfig | stiffness / damping / forceLimit | 10000 / 100 / 10 | 初期値。ステップ応答の評価（§4）で調整する |
| | sign | +1 | 関節ごとに +0.5 rad を送り、Foxglove の表示と向きが同じかで決める（§2.4）。-1 にすると、可動範囲も上下を入れ替えて（[−upper, −lower]）ドライブに入れる |

### 2.2.1 補足
- 指令が途切れたかどうかの時刻は、目標として使える要素（既知の関節名で、NaN/Inf でないもの）が 1 つ以上ある指令でだけ更新する。知らない名前だけの指令では延びない。
- Setup メニューは、timeoutBehavior が既定値（Hold）のときだけ KeepLastTarget に書き換える。ほかの値にしてある Prefab や、Prefab のインスタンスで上書きしたシーンの値は残す。
- Hold を意図して選ぶときは、同じコンポーネントの `timeoutBehaviorExplicit` を true にする。Prefab のアセットや、Prefab に属さないシーン上の部品でも、Setup を何度実行しても書き換わらない（値が Hold のままでは、既定値なのか選んだ値なのかを区別できないため）。
- 同じ種類の警告は、関節ごとに 1 秒（`warnInterval`）に 1 回までにする。関節名が重複した指令は、メッセージごと捨てる。
- Endpoint のポートは、compose 側で `127.0.0.1:10001` にだけ公開されていることを前提にしている（Unity は Mac から 127.0.0.1:10001 に接続する）。

### 2.3 衝突の扱い
- アームのリンク同士: 無効（`SO101Arm.ignoreSelfCollision`）。Mesh Decomposer = Unity の凸包は形が太るため。
- 床・環境とアーム: 有効のまま。base_link は Immovable なので、台座と床の接触は動きに影響しない。アームを床に向けて動かすと、凸包が床に当たって目標に届かないことがある（その場合は誤差として評価に出る）。
- MoveIt を使う段階では、衝突してよい組み合わせを SRDF（disable_collisions）で管理する。

### 2.4 関節の向きの記録（表は確認後に埋める）
| 関節 | +0.5 rad を送ったときの向き（Foxglove と一致?） | sign |
|---|---|---|
| shoulder_pan | | |
| shoulder_lift | | |
| elbow_flex | | |
| wrist_flex | | |
| wrist_roll | | |
| gripper | | |

## 3. ROS 2 側
| パッケージ | 中身 |
|---|---|
| `so101_joint_commander` | `send_joint_targets`: 1 つの目標か、YAML の目標の列を `/joint_commands` に送る（10 Hz で繰り返し、可動範囲に制限）。`config/targets_{hold,steps,poses,limits,names}.yaml` は静止保持・単関節ステップ・6 関節の姿勢・範囲外・名前の扱いの試験用（§3.2） |
| `so101_unity_bringup` | `so101_unity.launch.py`: robot_state_publisher、`sim_common_bringup/launch/sim_common.launch.py` があれば include（`include_sim_common:=false` で外す。自分の `use_sim_time` だけを渡す）、`start_endpoint:=true` で Endpoint（10001、既定 false）、`start_commander:=true` で目標の送信。`use_sim_time` の既定は false |
| `so101_eval` | `eval_step_response`: 目標の列を送りながら `/joint_states` を記録し、指標と合否を `/eval/<run_id>/` に書く。`analyze <run_dir>` で記録から計算し直せる |

```bash
docker compose -f docker/compose.yaml exec ros-jazzy ros-env bash
cd /robots-unity-sim/ros2_ws && colcon build --symlink-install && source install/setup.bash
ros2 launch so101_unity_bringup so101_unity.launch.py
ros2 run so101_joint_commander send_joint_targets --ros-args -p joint_names:="[shoulder_pan]" -p positions:="[0.5]" -p duration_s:=3.0
ros2 run so101_eval eval_step_response   # 既定は targets_steps.yaml（単関節ステップ）
ros2 run so101_eval eval_step_response --ros-args -p sequence_file:=$(ros2 pkg prefix --share so101_joint_commander)/config/targets_poses.yaml
```

### 3.1 時刻（/clock の前後）
| 時期 | Unity の stampSource | ROS 側 use_sim_time |
|---|---|---|
| /clock が入るまで（既定） | WallClock | false |
| /clock が入った後 | PhysicsTime | `use_sim_time:=true`（launch の引数。単体で動かすノードは `--ros-args -p use_sim_time:=true`） |

`use_sim_time:=true` で `/clock` が来ないと、ノードの時計が止まったままでタイマーが動かない。`send_joint_targets` と `eval_step_response` は、時計が進まないまま `wait_for_clock_s`（既定 10 s、壁時計。0 で無効）が過ぎたらエラーを出して終了コード 3 で終わる。

### 3.2 試験用のシーケンス（`so101_joint_commander/config/`）
| ファイル | 内容 | criteria_profile |
|---|---|---|
| `targets_hold.yaml` | ゼロ姿勢を 10 s 保持 | hold |
| `targets_steps.yaml` | 各関節を 0 → +50% → −50% → 0 | step |
| `targets_poses.yaml` | 6 関節同時の 5 姿勢（各 3 s） | pose |
| `targets_limits.yaml` | 各関節に上限 +0.2 rad、下限 −0.2 rad（`raw: true` で送る側の制限を外す。受ける側が丸めることを確かめる） | limits |
| `targets_names.yaml` | name の並びを逆にした指令、1 関節だけの指令、知らない名前（`foo`）を混ぜた指令（`raw_names: true`） | pose |

名前の扱いを手で確かめる場合（Unity の Console に警告が 1 回出て、gripper だけが動き、例外が出ないこと）:
```bash
ros2 topic pub -r 10 /joint_commands sensor_msgs/msg/JointState "{name: [foo, gripper], position: [0.0, 0.3]}"
```
`ros2 topic pub --once` で試すときは、timeoutBehavior が KeepLastTarget の Prefab（Setup メニューを通したもの）だと最後まで動く。

## 4. 評価の判定（so101_eval）
シーケンスの `criteria_profile` で、判定する項目を選ぶ。

| profile | 判定する項目 |
|---|---|
| hold | 誤差の最大、振幅、可動範囲 |
| step | 誤差の最大、整定時間、行き過ぎ（動かす関節だけ）、可動範囲 |
| pose | 誤差の最大、可動範囲 |
| limits | 誤差の最大（受ける側が丸めた目標に対して）、可動範囲 |

| 指標 | 基準 | 計算 |
|---|---|---|
| 誤差 | ≤ 1.0° | 指令から 2.0 s 後〜ステップの終わりの全区間での \|誤差\| の**最大**（平均は参考値として metrics.csv に残す） |
| 振幅 | ≤ 0.5° | 同じ区間の（最大 − 最小）/ 2 |
| 整定時間 | ≤ 2.0 s | \|誤差\| が 1.0° 以内に入り、そのステップの終わりまで出なくなった時刻（指令からの経過）。動かない関節では見ない |
| 行き過ぎ | ≤ 10% | 目標を越えた最大量 ÷ ステップの大きさ。2° 未満のステップでは見ない |
| 可動範囲 | 超過 ≤ 0.1° | 記録の最小・最大が URDF の範囲 ±0.1° に入っている |

データが足りないときは、判定できなかったものとして FAIL にする。
- 各ステップ・各関節で、最初のサンプルが指令から 0.1 s 以内、最後のサンプルがステップの終わりの 0.1 s 以内、サンプルの間隔が最大 0.1 s、数が 50 Hz の 80% 以上であること（`metrics.DEFAULT_CRITERIA`）。
- `run.json` の `expected_steps` どおり、全ステップ × 6 関節の行が `steps.csv` にあること。途中で止めた実行は FAIL になる。
- `run.json` がない記録は、完全かどうか確かめられないので FAIL にする（summary に `INCOMPLETE run.json is missing`）。
- シーケンスの各ステップは、誤差を見る区間（指令の 2.0 s 後〜ステップの終わり）が 0.5 s 以上残る長さ（`hold_s` ≥ 2.5 s）が必要。足りないシーケンスは、評価の開始時にエラー（終了コード 2）にする。同梱の YAML は、テストで確かめている。
- `verdict.json` に期待したステップ数（`expected_steps`）と評価した行の数を残す。

その他:
- **INVALID（ノードが止まった）**: 評価ノード自身のタイマーの間隔を、ステップごとに `steps.csv` の `tick_max_s` に残す。カバー率が足りない行があり、かつそのステップの `tick_max_s` がタイマーの周期（`rate_hz` の逆数、既定 0.1 s）+ `stall_margin_s`（0.1 s）を超えているときは、アームの FAIL ではなく「ノードが止まった」と判断する。ほかに FAIL がなく、不足した行がすべてそうであるときだけ、結果を `INVALID`、終了コードを 4 にする（PASS にはならない。やり直す）。アーム側の途切れ（ノードのタイマーは止まっていない）、本物の FAIL が 1 つでもあるとき、記録が途中で終わっているときは、FAIL のまま。
- `run.json` に、実行環境（ホスト名、開始と終了の loadavg）、タイマーの周期とその間隔の最大、基準の上書きを残す。`verdict.json` と `summary.txt` に、受信の間隔の最大と p99、ノードのタイマー間隔の最大を残す（Unity での最初の実行で、カバー率の基準を決めるための値）。
- カバー率の基準（`coverage_edge_s`、`coverage_max_gap_s`、`expected_rate_hz`、`coverage_min_fraction`）と `stall_margin_s` は、シーケンスの YAML の `criteria:`（例 `criteria: {coverage_max_gap_s: 0.2}`）、同名のノードのパラメータ（優先。未指定は -1）、`analyze <run_dir> coverage_max_gap_s=0.2` で変えられる。既定値は変わらない。合否のしきい値（誤差・整定・行き過ぎ・振幅・可動範囲）は変えられない。
- 時刻は評価ノードの時計（指令と受信の両方）。通信の遅れは整定時間に含まれる（厳しめの判定になる）。`/joint_states` を待つ時間と、ノードの時計が進み始めるのを待つ時間（`wait_for_clock_s`、既定 10 s）は壁時計で測る。
- 可動範囲は、so101_description の URDF から読む（無ければ組み込みの表。警告が出る）。`so101_joint_commander` も同じ。
- `summary.txt` の worst には、判定した項目の値だけを出す。
- 出力: `run.json`、`steps.csv`、`samples.csv`、`metrics.csv`、`verdict.json`、`summary.txt`。終了コードは PASS で 0、FAIL で 1、引数・ファイルの誤りで 2、`/joint_states` が来ないとき、または時計が進まないときは 3、INVALID（ノードが止まった）で 4。既存の run_id は上書きしない。
