# Quadruped（四脚）の Unity 側モデルと接続

ROS 側の四脚基盤（Q-1〜Q-6: URDF・プロファイル・bringup・歩容/姿勢ノード）に対する Unity 側の接続（Q-7）。
最初の対象機はミニ四脚（決定: 案A）。接続の仕組みは機種に依存しない形に保ち（同: 案C の構造上の注意）、
モデルは URDF を正として生成するので、大型四脚など別機種は URDF と関節表の差し替えで同じ仕組みに載る。

## 構成

- `Runtime/` — ROS との接続（SO-101 と同じ drive 方式）
  - `QuadrupedJointMath.cs` — 関節表（名前・子リンク・URDF の可動範囲）と指令の検証・変換。純粋な計算のみ
  - `QuadrupedDriveConfig.cs` — 関節ごとのドライブ設定（ScriptableObject）。値の出典は `profiles/quadruped/default.yaml`
  - `QuadrupedJointMap.cs` — 関節名 ↔ ArticulationBody の対応とドライブ値の書き込み
  - `QuadrupedRobot.cs` — 根元コンポーネント（対応表の構築、開始時のドライブ適用と target 初期化、読み口）
  - `QuadrupedJointCommandSubscriber.cs` — `/joint_commands`（sensor_msgs/JointState）の購読
  - `QuadrupedJointStatePublisher.cs` — `/joint_states` の発行（50 Hz、契約 §4.2）
  - `QuadrupedSelfCollision.cs` — 自分のリンク同士の衝突の無効化（床・環境との衝突は有効）
- `Editor/QuadrupedModelBuilder.cs` — URDF からプレハブとシーンを生成する（メニュー: Robots/Quadruped/Rebuild Model）。形状は box のみ対応し、それ以外はエラーで止まる
- `Config/QuadrupedDriveConfig.asset` — ドライブ設定の実体（生成スクリプトが無ければ作る。手で変えた値は再生成でも保持）
- `Prefabs/quadruped.prefab` / `Scenes/Quadruped.unity` — 生成物。手で編集せず、URDF を直して再生成する
- `Tests/Editor/` — EditMode テスト（関節表・生成モデル・URDF との一致）
- 駆動確認は `Editor/QuadrupedDriveCheck.cs`（バッチ実行でプレイモードを回し、結果を `eval/quadruped_q7_drive_check.txt` に残す）

## 契約（ROS 側との取り決め）

- `/joint_commands`（in）: 名前で関節を指し、位置 [rad] を出す（歩容ノード quadruped_gait の出力先）
- `/joint_states`（out）: 関節の並びは歩容ノードの JOINT_NAMES と同じ 8 関節。シム側の値は物理の真値
  （実機側 quadruped_hardware の値は指令とモデル推定で、実測ではない点が違う。区別は meta 側の前提）
- `/cmd_vel` は歩容ノード側の入力で、このモデルは直接扱わない。`/imu` の供給は後続の課題
- 名前空間は subscriber/publisher の `topicNamespace` で付ける（bringup の robot ごとの分離と同じ考え方）

## 再生成の手順

1. URDF（`ros2_ws/src/quadruped_description/urdf/quadruped.urdf`）を直す
2. 関節名・可動範囲が変わったら `QuadrupedJointMath` の関節表とテストの期待値も合わせる
   （生成スクリプトは関節表と URDF が食い違うとエラーで止まる）
3. Unity エディタで Robots/Quadruped/Rebuild Model を実行する
   （バッチ: `-executeMethod Robots.Quadruped.Editor.QuadrupedModelBuilder.BuildBatch`）
4. EditMode テストとプレイモードの駆動確認を通す

## ドライブの符号（sign）の決め方

URDF の回転の正の向きと Unity のドライブの正の向きの対応は、駆動確認
（`Editor/QuadrupedDriveCheck`、バッチ: `-executeMethod Robots.Quadruped.Editor.QuadrupedDriveCheck.RunBatch`）
で実測して決め、`QuadrupedDriveConfig.asset` の各関節の `sign` に入れる。
駆動確認は機体を固定したうえで fl_hip_pitch に +0.30 rad、fl_knee に −0.30 rad の目標を
`/joint_commands` と同じ変換で入れ、読み値が ROS の向き・大きさに合うかを見る（歩行の成否は判定しない）。
結果は `eval/quadruped_q7_drive_check.txt` に残る（終了コード 0 = 一致、2 = 符号が逆、1 = それ以外）。

## 対象外・未決定（判断事項として切り分け済み）

- 安全状態の内容（指令が途切れたとき脚をどうするか: 保持／伏せ姿勢／即時トルク OFF 等）は設計上の判断事項で
  未決定。現状は差し替え可能な置き場として、購読側の `timeoutBehavior`（既定 Hold）と
  `QuadrupedTimeoutBehavior` を用意しただけで、内容は決めていない
- 歩行の成否は判定しない（設計文書 §9 のとおり、実装段階の最初の論点として分離）
- 脚・リンク・デッキの干渉検査（Q-8）は URDF 側のモデル検査
  （`tools/sim2real/check_quadruped_interference.py`）で扱う。本パッケージでは
  `Tests/Editor/QuadrupedGeometryTests.cs` が、生成モデルの BoxCollider 形状が
  URDF の collision 形状と一致することを固定し、URDF への検査結果が生成モデルへ
  及ぶことを担保する
- プロファイル YAML を Unity 側で直接読む読み手は後続（現状は `QuadrupedDriveConfig` に値を写す。
  プロファイル側の golden が正で、ここの値はその写し）
