# DiffDrive simulation truth (ground truth pose)

`DiffDriveTruthPublisher` は、車体の実際の姿勢（Unity ワールドでの車体ルートの
姿勢）を `map` フレームの姿勢として `/sim/truth`（`geometry_msgs/PoseStamped`）
に出す。**評価専用のチャネル**であり、ロボット側の推定（自己位置推定・制御）
には使わない。推定結果と真値を突き合わせて誤差を測るための物差しである。

公開契約との関係：

- `/odom`・`/tf`・`/imu` を Unity から直接出さない、という約束は変えない。
  `/sim/truth` は推定の入力ではなく、推定と別系統の計測値である。
- 購読してよいのは評価ツール（記録・集計）だけ。sim の走行系・推定系の
  ノードは購読しない。

## 約束

| 項目 | 扱い |
|---|---|
| トピック | `/sim/truth`（既定。シリアライズ項目で変更可） |
| 型 | `geometry_msgs/PoseStamped` |
| frame_id | `map`（部屋中心＝開始姿勢が原点） |
| stamp | `/clock` と同じ物理時刻（`Time.fixedTimeAsDouble`） |
| 周期 | 既定 20 Hz（物理ステップからの間引き） |
| 座標変換 | Unity ワールド (x, z) → ROS (z, -x)。yaw は前方ベクトルから `atan2(-fx, fz)` |
| `/sim/reset` | 時刻は巻き戻さない。姿勢はリセット後の実際の姿勢を反映する |

## 使い方

シーン生成（`DiffDriveProjectSetup.BuildScene`）で車体ルートに 1 つだけ付く。
ROS 側では `tools/sim_eval` の記録ツールで CSV に落として使う想定。
