# so101_hardware

SO-101 の STS3215 サーボ用ドライバ。`/joint_commands` を購読して `/joint_states` を出す（sim と同じトピック）。
バス（`bus.py`）、Feetech のパケット（`protocol.py`）、STS3215 の実装（`sts3215.py`）、レジスタを再現する mock（`mock.py`）、
ROS に依存しないドライバ本体（`driver.py`）、ROS ノード（`node.py`）。使い方は `docs/so101/real_hardware.md`。

    ros2 launch so101_hardware so101.launch.py mode:=mock
