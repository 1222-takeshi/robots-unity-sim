# sim2real_drivers

2 輪車両（`/cmd_vel` → `/odom` `/joint_states` `/imu` `/scan` `/tf`）と倒立二輪（車輪の effort 指令 → `/imu` `/joint_states` `/tf`）の driver node の枠。
実機のプロトコルが未確定なので transport は mock だけ（`mode:=real` は起動を拒否する）。2 輪車両の車輪径・車輪間距離などの物理量は個体プロファイル（`docs/sim2real/parameter_profiles.md`）で決まり、型式既定は実測値。mock の係数は試験条件として別管理。

- `profile.py`（ROS 非依存）: 個体プロファイルの解決・検証と、解決済み有効値の正規化ダンプ／ハッシュ（Unity 側ローダと一致させる）。`DiffDriveNode` は schema のキーをドット名の ROS パラメータとして宣言して読み、`diffdrive.launch.py` が型式既定ファイル（`profiles/diffdrive/default.yaml`）と個体プロファイル（`unit_profile:=` 引数）を `parameters=[...]` の順で重ねる。起動ログに解決済みの有効値とハッシュが残る。
- `safety.py`（ROS 非依存）: R-06 の安全処理の部品。`sanitize`（NaN/Inf・未知の名前を捨てる）、`require_limits`（real の起動条件）、`CommandGuard`（受信時刻の鮮度、期限切れで安全値、古い stamp は破棄）、`Gate`（WAIT→ACTIVE→FAULT、自動再開なし）、`IoGuard`（I/O の時間上限と再試行、超えたら fault 処理）。
- `models.py`（ROS 非依存）: むだ時間 + 一次遅れ + 雑音 + 量子化の動きのモデル。
- `conformance/`: このツリーの `so101_hardware`（`ros2_ws/src/so101_hardware`）への適合試験（R-02, R-03, R-06, R-23）。colcon test には含めず、`tools/sim2real/it_conformance.sh` で実行する。

## R-03 完全版（30000 周期）の実行手順

通常の適合試験で走る R-03 は短縮版（1500 周期）で、完全版（50 Hz × 10 分 = 30000 周期、`test_so101_r03.py` の `test_cycle_time_full_30000_cycles`）は skip される。完全版は、CI と同じ使い捨てコンテナ（イメージ `robots-unity-sim/ros-humble:f1` / `ros-jazzy:f1`、リポジトリを `/repo` にマウント）で `ros2_ws` をビルドし、`install/setup.bash` を source してから、環境変数 `S2R_R03_FULL=1` を付けて個別に実行する（Humble ではコンテナ内に `python3-serial` が無い場合は入れる。CI の `ci_inside.sh` は自動で入れる）。

```bash
cd /repo/ros2_ws/src/sim2real_drivers/conformance
S2R_R03_FULL=1 python3 -m pytest test_so101_r03.py::test_cycle_time_full_30000_cycles -s
```

所要時間は周期の実行だけで約 10 分（実測 600 秒前後、ビルド時間は別）。合否基準は短縮版と同じ（1 周期の処理時間 p99 ≤ 10 ms、開始間隔が周期の 1.5 倍を超えた回数 0）。
