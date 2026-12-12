# sim2real_bringup

`robot:=so101|diffdrive|pendulum|quadruped|humanoid` と `mode:=sim|mock|real|replay` を受ける共通の入口（設計: `docs/sim2real/design.md` 2 節）。
robot ごとの launch へ**同じ mode を渡すだけ**で、トピック名・型・frame は変えない。

```
ros2 launch sim2real_bringup bringup.launch.py robot:=so101 mode:=mock
ros2 launch sim2real_bringup bringup.launch.py robot:=so101 mode:=real real_enable:=true port:=/dev/ttyACM0 calibration_file:=<較正済み>
ros2 launch sim2real_bringup bringup.launch.py robot:=diffdrive mode:=mock
ros2 launch sim2real_bringup bringup.launch.py robot:=pendulum mode:=replay bag:=<bag> topics:=/imu
```

| mode | 動くもの | use_sim_time |
|---|---|---|
| sim | Unity（`so101_unity_bringup`）。2 輪車両・倒立二輪の Unity アセットは F2 以降 | false（`use_sim_time:=true` で true） |
| mock | レジスタ再現 mock（SO-101）/ 動きのモデル（2 輪車両・倒立二輪） | false のみ |
| real | 実機（SO-101 のみ。2 輪車両・倒立二輪は実機のプロトコルが未確定なので起動しない） | false のみ |
| replay | `ros2 bag play --clock 100`。bag の過去の指令は `/reference/…` に退避 | true のみ |

許されない `use_sim_time` は launch ごと失敗する（R-05）。`check:=launch` は引数の解決だけ、`check:=start` は起動して公開グラフを `graph_out` に採って終了する。

| 実行ファイル | 内容 |
|---|---|
| `graph_probe` | 公開グラフ（トピック・型・publisher の reliability/durability・サービス・frame_id）を JSON に採る |
| `graph_diff` | 2 つのグラフを `config/modes_allowlist.yaml`（理由付き、10 項目以内）を除いて比べる（R-01） |
| `clock_guard` | `/clock` の監視。未着/5 s 停止は終了コード 3、逆行は 4（R-05） |

`so101` の mode は、このツリーの `so101_hardware`（`ros2_ws/src/so101_hardware`）の `so101.launch.py` を使う。
CI は `tools/sim2real/ci.sh humble|jazzy`（使い捨てコンテナ）。
