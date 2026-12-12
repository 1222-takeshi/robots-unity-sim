# so101_unity_bringup

```bash
ros2 launch so101_unity_bringup so101_unity.launch.py            # use_sim_time:=false（既定）
ros2 launch so101_unity_bringup so101_unity.launch.py use_sim_time:=true   # Unity が /clock を出すようになったら
```

| 引数 | 既定 | 内容 |
|---|---|---|
| use_sim_time | false | sim_common_bringup にもそのまま渡す |
| include_sim_common | true | `sim_common_bringup/launch/sim_common.launch.py` を include する（入っていなければスキップ） |
| start_endpoint | false | ROS-TCP-Endpoint（ros_tcp_port 既定 10001）をここで起動する |
| start_commander / targets_file | false / targets_poses.yaml | 目標の列を送る |

詳しくは [docs/so101/runtime.md](../../../docs/so101/runtime.md) を参照。

ライセンス: Apache-2.0
