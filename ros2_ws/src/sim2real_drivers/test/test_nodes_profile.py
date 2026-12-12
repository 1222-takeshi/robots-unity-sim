"""DiffDriveNode がプロファイル（ドット名パラメータ）から幾何を解決すること。

コード既定＝型式既定の実測値であること、パラメータファイル（launch の
parameters=[...] と同じ渡し方）で個体プロファイルが効くことを、ノードを
実プロセス内で作って確かめる。
"""
import pytest
import rclpy

from sim2real_drivers.nodes import DiffDriveNode

# test_profile.py と同じ個体プロファイルのフィクスチャ（文面まで同一に保つ）。
UNIT_YAML = """\
/**:
  ros__parameters:
    profile:
      robot: diffdrive
      unit: unit-reconcile
      schema_version: 1
    vehicle:
      wheel_diameter_m: 0.08
    wheels:
      left:
        motor:
          gain: 0.9
          deadband_rad_per_s: 0.5
          time_constant_s: 0.2
    firmware:
      watchdog_s: 0.45
      encoder:
        true_slits: 18.0
    lidar:
      range_max_m: 6.5
"""


def _make_node(args):
    rclpy.init(args=args)
    try:
        return DiffDriveNode()
    except Exception:
        rclpy.shutdown()
        raise


def _drop_node(node):
    node.destroy_node()
    rclpy.shutdown()


def test_node_defaults_use_measured_geometry():
    node = _make_node(['--ros-args', '-r', '__node:=diffdrive_test_defaults'])
    try:
        # 旧仮値（半径 0.033 / トラック 0.16）ではなく型式既定の実測値
        assert node.core.r == pytest.approx(0.0335915)
        assert node.core.track == pytest.approx(0.12873)
        params = node.resolved_profile
        assert params['profile.unit'] == 'default'
        assert params['vehicle.wheel_diameter_m'] == pytest.approx(0.067183)
    finally:
        _drop_node(node)


def test_node_parameter_override_changes_geometry():
    node = _make_node(['--ros-args', '-r', '__node:=diffdrive_test_override',
                       '-p', 'vehicle.wheel_diameter_m:=0.08'])
    try:
        assert node.core.r == pytest.approx(0.04)
        assert node.core.track == pytest.approx(0.12873)   # 書いていない量は既定のまま
    finally:
        _drop_node(node)


def test_node_reads_unit_profile_from_params_file(tmp_path):
    unit_file = tmp_path / 'unit.yaml'
    unit_file.write_text(UNIT_YAML, encoding='utf-8')
    node = _make_node(['--ros-args', '-r', '__node:=diffdrive_test_file',
                       '--params-file', str(unit_file)])
    try:
        assert node.core.r == pytest.approx(0.04)
        assert node.resolved_profile['profile.unit'] == 'unit-reconcile'
        assert node.resolved_profile['firmware.watchdog_s'] == pytest.approx(0.45)
    finally:
        _drop_node(node)
