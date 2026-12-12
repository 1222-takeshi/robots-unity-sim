# SO-101 MoveIt 2 適用の検証基準と結果

この文書は、SO-101 アームに MoveIt 2 を適用する作業の「合格のものさし」を、
結果を見る前に固定したもの（事前登録）と、実行後に追記する結果の記録である。
**基準は結果を見てから緩めない。** 未達の基準は、理由つきで未達として残す。

関連文書:

- 受け口の設計: `docs/so101/moveit_interface.md`
- 実機の安全の決まり: `docs/so101/real_hardware.md`、`docs/so101/stop_deadline.md`

## 前提（検証の環境）

- リポジトリ: robots-unity-sim、ブランチ `feat/so101-moveit-config`。
- 実行環境: Docker の ROS 2 Jazzy コンテナ（プロジェクト標準の
  `robots-unity-sim/ros-jazzy:f1` に MoveIt 2 を追加した派生イメージ）。
- ドライバは `mode:=mock`（実機なし。トピック契約は sim / real と同一）。
- Unity の GUI は SSH 環境では起動できないため、C4 はモックでの実証と
  設計確認までとし、Unity 上での見た目の実行は「未確認」と明記する。
- 実機（シリアルポート）には触らない。

## 対象モデル（URDF の確認結果）

対象は `ros2_ws/src/so101_description/urdf/so101_new_calib.urdf`
（onshape-to-robot 生成、ロボット名 `so101_new_calib`）。

- 回転関節は6つ。名前はドライバ／較正ファイルと完全に一致する。
  いずれも位置制限と速度制限（10 rad/s）を持つ。

  | 関節 | 親→子リンク | 位置制限 [rad] |
  |---|---|---|
  | shoulder_pan | base_link → shoulder_link | -1.91986 .. 1.91986 |
  | shoulder_lift | shoulder_link → upper_arm_link | -1.74533 .. 1.74533 |
  | elbow_flex | upper_arm_link → lower_arm_link | -1.69 .. 1.69 |
  | wrist_flex | lower_arm_link → wrist_link | -1.65806 .. 1.65806 |
  | wrist_roll | wrist_link → gripper_link | -2.74385 .. 2.84121 |
  | gripper | gripper_link → moving_jaw_so101_v1_link | -0.174533 .. 1.74533 |

- 固定関節は1つ（gripper_link → gripper_frame_link）。末端の座標系として
  `gripper_frame_link` が使える。
- mimic 関節はない。全リンクに inertial と collision（STL メッシュ）がある。
- チェーンの形: base_link から gripper_frame_link までのチェーンには
  先の表のうち gripper を除く5関節が入る。gripper 関節は gripper_link から
  枝分かれした先（moving_jaw）にあるため、MoveIt ではグリッパを
  1関節の別グループとして扱う。

MoveIt 用に不足しているもの（この作業で用意する）:

1. SRDF（計画グループ、末端の定義、自己衝突の無効化ペア）が無い
   → `so101_moveit_config` で新規作成する。
2. URDF の速度制限（10 rad/s）がドライバのソフト上限（2.0 rad/s）より
   緩い → moveit_config の joint_limits.yaml で速度を 1.5 rad/s、
   加速度を 3.0 rad/s^2 に絞る（C5 のため）。
3. ros2_control の記述は無いが、実行は FollowJointTrajectory の受け口
   （`so101_trajectory_bridge`）経由なので不要。MoveIt 側は
   moveit_simple_controller_manager で受け口につなぐ。

## 事前登録した検証基準

- **C1**: `so101_moveit_config` を含むワークスペースがコンテナでビルドでき、
  move_group が SO-101 モデルで起動すること（起動ログで planning pipeline と
  コントローラの読み込みが確認できること）。
- **C2**: 下の「固定した目標姿勢」のすべてについて、MoveIt の計画
  （/plan_kinematic_path 相当）が成功し、空でない軌道が返ること。
- **C3**: 計画した軌道を軌道の受け口（FollowJointTrajectory）経由で
  `mode:=mock` のドライバに実行させ、各目標について、落ち着いた時点
  （到達後に /joint_states が安定した時点）の各関節の誤差が
  **0.02 rad 以内**であること。
- **C4**: 計画側のコードと設定が無変更のまま、`mode:=sim` でも同じ実行が
  できる設計であること。今回はモックでの実証＋設計の確認までとし、
  Unity での実行そのものは未確認と明記する（未達ではなく「確認範囲外」
  として扱い、その理由を結果に書く）。
- **C5**: 実行した軌道の各関節の速度が、URDF の制限（10 rad/s）と
  ドライバのソフト上限（2.0 rad/s）の両方以内であること
  （軌道の点列から求めた最大速度で判定する）。

## 固定した目標姿勢

すべて URDF の位置制限の内側（端から 0.24 rad 以上の余裕）にある。
アームの目標は5関節（shoulder_pan, shoulder_lift, elbow_flex, wrist_flex,
wrist_roll）の関節空間目標、グリッパの目標は gripper 関節のみ。
開始姿勢は全関節 0 rad（モックの初期状態）とし、T1→T5、G1 の順に、
各目標を現在姿勢から計画・実行する。

| 目標 | shoulder_pan | shoulder_lift | elbow_flex | wrist_flex | wrist_roll |
|---|---|---|---|---|---|
| T1 | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| T2 | 0.6 | -0.5 | 0.9 | -0.4 | 0.8 |
| T3 | -0.8 | 0.4 | -1.0 | 0.6 | -1.2 |
| T4 | 1.2 | -1.0 | 1.3 | -0.9 | 1.8 |
| T5 | -1.4 | 0.9 | 0.5 | 1.2 | -2.0 |

| 目標 | gripper |
|---|---|
| G1 | 1.0 |

## 結果（2026-11-23 実施）

実施環境の注記: 本来の作業場所である Mac に SSH が通らなかったため、
開発本拠である GPU ワークステーション上の複製（同じ main、同じコンテナ方式）で実施した。
対象コード・基準・手順は Mac で行う場合と同一である。

再現手順:

```
docker build -t robots-unity-sim/ros-jazzy-moveit:f1 docker/ros-jazzy-moveit
# コンテナ内で:
colcon build --symlink-install
ros2 launch so101_hardware so101.launch.py mode:=mock &
ros2 launch so101_moveit_config moveit.launch.py &
ros2 run so101_moveit_config verify_moveit.py
```

| 基準 | 判定 | 実測・根拠 |
|---|---|---|
| C1 | 合格 | ワークスペース全10パッケージがビルド成功。move_group が SO-101 モデルで起動し、ログに「You can start planning now!」。moveit_simple_controller_manager が arm_controller と gripper_controller を FollowJointTrajectory として登録したこともログで確認。 |
| C2 | 合格 | T1〜T5・G1 のすべてで計画成功。軌道の点数: T1=2、T2=13、T3=20、T4=26、T5=32、G1=13。 |
| C3 | 合格 | 落ち着いた時点の最大関節誤差: T1=0.0077、T2=0.0076、T3=0.0100、T4=0.0088、T5=0.0064、G1=0.0060 rad。すべて基準の 0.02 rad 以内。実行は /execute_trajectory → 受け口 → mode:=mock ドライバの経路。 |
| C4 | 確認範囲外（設計確認まで） | 計画側と受け口は /joint_commands と /joint_states の契約だけに依存し、ドライバの mode を知らないことをコードで確認した。差し替えはドライバ側の起動（mode:=sim）だけで済む設計。Unity での見た目の実行は未確認（SSH 環境では Unity の GUI を起動できないため）。 |
| C5 | 合格 | 軌道の最大速度は全目標で 1.500 rad/s（joint_limits.yaml で絞った上限どおり）で、ドライバのソフト上限 2.0 rad/s 以内。 |

検証スクリプトの最終行: `VERIFY_RESULT PASS`（終了コード 0）。

ついでに確認したテスト:

- so101_trajectory_bridge の単体テスト（補間の3件）: pytest で合格
  （CI と同じくパッケージ内で pytest を直接実行）。
- colcon test（so101_hardware、so101_joint_commander、
  so101_trajectory_bridge）: 242 件、失敗 0。

## C4 の Unity 目視確認（2026-11-29 追記）

2026-11-23 の検証で「確認範囲外（設計確認まで）」とした Unity での見た目の実行を、Mac 上で実施した。基準・手順は変更していない。

実施方法:

- Unity 6000.0.85f1（プロジェクト `unity/`、シーン `SO101_Import`）を batchmode で Play し、カメラ映像（1280×720、10 fps）と関節位置の CSV を同時記録した。
- ROS 2 側は Mac の Docker コンテナ（`robots-unity-sim/ros-jazzy-moveit:f1`）で `so101.launch.py mode:=sim` と `moveit.launch.py` を起動し、`verify_moveit.py` で固定目標 T1〜T5・G1 を実行した。Unity とは ROS-TCP-Endpoint 経由で接続した。
- 切り分けのため、共有 ROS グラフ（ROS_DOMAIN_ID=20）での実施の後、独立グラフ（ROS_DOMAIN_ID=42、専用エンドポイント）でも実施した。以下の結果は独立グラフでの実施のもの。

結果:

| 目標 | 実行結果 | 到達誤差 (rad) |
|---|---|---|
| T1 | OK | 0.0100 |
| T2 | OK | 0.0099 |
| T3 | タイムアウト (-6) | 姿勢には到達（Unity 側ログで 0.02 以内） |
| T4 | OK | 0.0101 |
| T5 | OK | 0.0092 |
| G1 | OK | 0.0067 |

- Unity 側の関節ログでは全6目標とも誤差 0.02 rad 以内で到達し、動きにも異常な跳ね・反転はなかった。C4 の設計（計画側無変更で `mode:=sim` 実行）が Unity 実機相当でも成立することを確認した。
- T3 のタイムアウトは切り分け済み。T3 だけを受け口へ直接送るプローブでは、受け口のフィードバック誤差が 0.0141 rad（肩リフトの定常誤差 0.0148 rad が支配的）で一定となり、軌道時間＋15 秒で公差未達（-5）として打ち切られた。Unity 側の物理ドライブの定常誤差が受け口の到達公差 0.01 rad を切れないことが原因で、受け口・MoveIt 側の実装不良ではない。モック検証では T3 の静定誤差が 0.0100 rad と公差の境界内だったため合格していた。
- 共有グラフでの実施では、他セッションの残存と思われる joint_state_publisher（約29個）が /joint_states の約84%に全関節ゼロの状態を流しており、到達判定が不安定になった。独立グラフでは再現せず、SO-101 スタック自体の欠陥ではない。
- 確認動画と生ログは Mac のローカルの作業ディレクトリ配下（`so101_moveit_c4_20261129.mp4`、`c4_20261129/`）に保管している。

## 追記（2026-11-29）: T3 の到達タイムアウトの駆動側切り分けと再実施

C4 の Unity 実施（独立 ROS グラフ）では、T3 のみ MoveIt 実行がタイムアウトした。
姿勢自体は基準 C3（0.02 rad 以内）に到達していたが、受け口内部の到達公差
（0.01 rad、軌道最終点との誤差で判定）に対して shoulder_lift の定常偏差
0.0141 rad が残ったためである。公差と C3 の基準は変更せず、駆動パラメータ側で
要因を1つずつ変えて切り分けた（測定は T3 軌道を受け口へ直接送るプローブ方式、
変更は個体プロファイル内に閉じた）。

| 条件（shoulder_lift のみ変更） | 定常偏差 (rad) | 受け口 |
|---|---|---|
| 変更なし（2回実施） | 0.01410 / 0.01420 | 公差未達で中断 |
| stiffness 10000 → 40000 | 0.00470 | 成功 |
| damping 400 → 100 | 0.00469 | 成功 |
| solver 反復 既定 → 16（アセット側、参考） | 0.00321 | 成功 |
| joint_friction 0.05 → 0 | 0.01402 | 公差未達で中断 |
| force_limit 10 → 50 N・m | 0.01406 | 公差未達で中断 |
| angular_damping 0.05 → 0 | 0.01412 | 公差未達で中断 |

定常時の driveForce は全条件で約 0.59 N・m（重力トルク級）で不変であり、
力飽和・摩擦は原因ではない。効いたのはドライブ拘束の実効的な硬さを上げる
変更だけで、残差は PhysX ドライブ拘束のソルバ収束残差と整合する。

候補として、個体プロファイルで shoulder_lift の stiffness のみを 40000 へ
上げた設定（damping は overshoot 対策の 400 を維持）を採用し、C4 を再実施した。
全6目標が EXEC OK となり、最終誤差は T1=0.0105、T2=0.0094、T3=0.0088、
T4=0.0105、T5=0.0044、G1=0.0084 rad で、変更前と同程度だった。
本結果は Unity シミュレーション内の設定の話であり、実機の設定とは関係しない。
