import importlib.util
import os

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
LAUNCH = os.path.join(HERE, '..', 'launch', 'so101_unity.launch.py')


def load():
    spec = importlib.util.spec_from_file_location('so101_unity_launch', LAUNCH)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def test_launch_arguments():
    pytest.importorskip('launch_ros')
    mod = load()
    try:
        ld = mod.generate_launch_description()
    except Exception as e:  # so101_description が入っていない環境
        pytest.skip(f'so101_description not available: {e}')
    from launch.actions import DeclareLaunchArgument
    args = {a.name: a.default_value for a in ld.entities if isinstance(a, DeclareLaunchArgument)}
    assert {'use_sim_time', 'include_sim_common', 'start_endpoint', 'ros_tcp_port', 'start_commander'} <= set(args)
    port = args['ros_tcp_port'][0].perform(None) if args['ros_tcp_port'] else None
    assert port == '10001'


def test_sim_common_can_be_disabled():
    pytest.importorskip('launch_ros')
    mod = load()
    from launch import LaunchContext
    from launch.actions import LogInfo
    ctx = LaunchContext()
    ctx.launch_configurations['include_sim_common'] = 'false'
    out = mod._sim_common(ctx)
    assert len(out) == 1 and isinstance(out[0], LogInfo)


def test_sim_common_gets_our_use_sim_time(tmp_path, monkeypatch):
    pytest.importorskip('launch_ros')
    mod = load()
    share = tmp_path / 'share'
    (share / 'launch').mkdir(parents=True)
    (share / 'launch' / mod.SIM_COMMON_LAUNCH).write_text('')
    monkeypatch.setattr(mod, 'get_package_share_directory', lambda name: str(share))
    from launch import LaunchContext
    from launch.actions import IncludeLaunchDescription
    ctx = LaunchContext()
    ctx.launch_configurations['include_sim_common'] = 'true'
    ctx.launch_configurations['use_sim_time'] = 'false'
    out = mod._sim_common(ctx)
    assert len(out) == 1 and isinstance(out[0], IncludeLaunchDescription)
    args = {k[0].perform(ctx) if isinstance(k, (list, tuple)) else k: v for k, v in out[0].launch_arguments}
    assert list(args) == ['use_sim_time']
    val = args['use_sim_time']
    val = ''.join(s.perform(ctx) for s in val) if isinstance(val, (list, tuple)) else val.perform(ctx)
    assert val == 'false'


def test_default_use_sim_time_false_and_no_endpoint():
    pytest.importorskip('launch_ros')
    mod = load()
    try:
        ld = mod.generate_launch_description()
    except Exception as e:
        pytest.skip(f'so101_description not available: {e}')
    from launch.actions import DeclareLaunchArgument
    args = {a.name: a.default_value[0].perform(None) for a in ld.entities if isinstance(a, DeclareLaunchArgument)}
    assert args['use_sim_time'] == 'false'
    assert args['start_endpoint'] == 'false'
    assert args['include_sim_common'] == 'true'


def test_sim_common_missing_is_not_an_error():
    pytest.importorskip('launch_ros')
    mod = load()
    mod.SIM_COMMON_PACKAGE = 'definitely_not_installed_pkg'
    from launch import LaunchContext
    from launch.actions import LogInfo
    ctx = LaunchContext()
    ctx.launch_configurations['include_sim_common'] = 'true'
    out = mod._sim_common(ctx)
    assert len(out) == 1 and isinstance(out[0], LogInfo)
