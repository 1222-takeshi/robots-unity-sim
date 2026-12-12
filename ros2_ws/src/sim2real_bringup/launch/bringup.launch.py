"""sim・mock・real・replay を同じ入口から起動する。robot ごとの launch へ同じ mode を渡すだけ（design.md 2 節）。

  ros2 launch sim2real_bringup bringup.launch.py robot:=so101|diffdrive|pendulum|quadruped|humanoid mode:=sim|mock|real|replay
      [use_sim_time:=true|false] [check:=none|launch|start] [real_enable:=true] [port:=...] [calibration_file:=...]
      [max_velocity_rad_s:=<rad/s>]          (robot:=so101 のとき。mode:=real では必須、I-1)
      [bag:=<bag dir> topics:=/a,/b]            (mode:=replay のとき)

use_sim_time は mode で決まる: sim は false（Unity が /clock を出すまで）、use_sim_time:=true で true にできる。
replay は true だけ。mock・real は false だけ。違う値を渡すと launch ごと失敗する（R-05）。
check:=launch は引数の解決だけ（何も起動しない）。check:=start は起動して公開グラフを graph_out に採り、終了する。
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, GroupAction, IncludeLaunchDescription,
                            LogInfo, OpaqueFunction, RegisterEventHandler, Shutdown, TimerAction)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ROBOTS = ('so101', 'diffdrive', 'pendulum', 'quadruped', 'humanoid')
MODES = ('sim', 'mock', 'real', 'replay')
COMMAND_TOPICS = {
    'so101': ['/joint_commands'],
    'diffdrive': ['/cmd_vel'],
    'pendulum': ['/left_wheel_effort_controller/commands', '/right_wheel_effort_controller/commands'],
    'quadruped': ['/cmd_vel', '/joint_commands'],
    'humanoid': ['/cmd_vel', '/joint_commands'],
}
TRUE = ('true', '1', 'yes')


def _cfg(context, name):
    return LaunchConfiguration(name).perform(context)


def resolve_use_sim_time(mode, requested):
    """mode から use_sim_time を決める。許されない値は ValueError。"""
    req = requested.strip().lower()
    if req not in ('', 'true', 'false'):
        raise ValueError(f'use_sim_time must be true or false, got {requested!r}')
    if mode == 'replay':
        if req == 'false':
            raise ValueError('mode:=replay runs on /clock; use_sim_time:=false is refused')
        return True
    if mode == 'sim':
        return req == 'true'
    if req == 'true':
        raise ValueError(f'mode:={mode} always uses the wall clock; use_sim_time:=true is refused')
    return False


def _include(package, launch_file, args):
    path = os.path.join(get_package_share_directory(package), 'launch', launch_file)
    # forwarding=False: この launch の引数（calibration_file の空の既定値など）が、子の launch の既定値を隠さないようにする
    return GroupAction(scoped=True, forwarding=False, actions=[
        IncludeLaunchDescription(PythonLaunchDescriptionSource(path), launch_arguments=args.items())])


def _robot_launch(robot, mode, context, use_sim_time):
    real_enable = _cfg(context, 'real_enable')
    if robot == 'so101':
        args = {'mode': mode, 'real_enable': real_enable, 'port': _cfg(context, 'port'),
                'max_velocity_rad_s': _cfg(context, 'max_velocity_rad_s'),
                'sim_clock': 'true' if use_sim_time else 'false'}
        cal = _cfg(context, 'calibration_file')
        if cal:
            args['calibration_file'] = cal
        return 'so101_hardware', 'so101.launch.py', args
    return 'sim2real_drivers', f'{robot}.launch.py', {'mode': mode, 'real_enable': real_enable}


def _replay(robot, context):
    from sim2real_bringup import bag_io
    bag = _cfg(context, 'bag')
    if not bag or not os.path.exists(os.path.join(bag, 'metadata.yaml')):
        raise RuntimeError(f'mode:=replay needs bag:=<bag directory with metadata.yaml>, got {bag!r}')
    required = [t for t in _cfg(context, 'topics').split(',') if t]
    missing = bag_io.missing_topics(bag, required)
    if missing:
        raise RuntimeError('topics not in the bag: ' + ', '.join(missing))
    present = bag_io.bag_topics(bag)
    # 過去の指令は /reference/ に退避する。--remap は値を複数取る 1 つのオプション（繰り返すと最後の 1 つしか効かない）
    remap = [f'{t}:=/reference{t}' for t in COMMAND_TOPICS[robot] if t in present]
    # --delay は使わない: Humble の player は待っている間も /clock を進め、再生の開始で 0 に戻す（clock_guard が逆行とみなす）
    play = ExecuteProcess(cmd=['ros2', 'bag', 'play', bag, '--clock', '100']
                          + (['--remap'] + remap if remap else []), output='screen')
    drain = RegisterEventHandler(OnProcessExit(target_action=play, on_exit=[
        LogInfo(msg='replay: bag finished; draining'),
        TimerAction(period=1.0, actions=[Shutdown(reason='replay finished')])]))
    return [play, drain]


def _setup(context, *args, **kwargs):
    robot, mode, check = _cfg(context, 'robot'), _cfg(context, 'mode'), _cfg(context, 'check')
    if robot not in ROBOTS:
        raise RuntimeError(f'robot must be one of {ROBOTS}, got {robot!r}')
    if mode not in MODES:
        raise RuntimeError(f'mode must be one of {MODES}, got {mode!r}')
    if check not in ('none', 'launch', 'start'):
        raise RuntimeError(f'check must be none|launch|start, got {check!r}')
    use_sim_time = resolve_use_sim_time(mode, _cfg(context, 'use_sim_time'))
    package, launch_file, child_args = (None, None, None) if mode == 'replay' else _robot_launch(robot, mode, context, use_sim_time)
    summary = (f'sim2real_bringup: robot={robot} mode={mode} use_sim_time={use_sim_time} '
               + (f'-> {package}/{launch_file} {child_args}' if package else '-> replay'))
    if check == 'launch':
        if package:
            get_package_share_directory(package)   # 見つからなければここで失敗する
        return [LogInfo(msg=summary)]
    actions = [LogInfo(msg=summary)]
    actions += _replay(robot, context) if mode == 'replay' else [_include(package, launch_file, child_args)]
    if use_sim_time:
        actions.append(Node(package='sim2real_bringup', executable='clock_guard', output='screen',
                            parameters=[{'marker_file': _cfg(context, 'clock_marker')}],
                            on_exit=Shutdown(reason='clock_guard exited')))
    if check == 'start':
        actions.append(Node(package='sim2real_bringup', executable='graph_probe', output='screen',
                            parameters=[{'out': _cfg(context, 'graph_out'), 'settle_s': float(_cfg(context, 'settle_s')),
                                         'use_sim_time': False}],
                            on_exit=Shutdown(reason='graph captured')))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot', default_value='so101', description='so101 | diffdrive | pendulum | quadruped | humanoid'),
        DeclareLaunchArgument('mode', default_value='mock', description='sim | mock | real | replay'),
        DeclareLaunchArgument('use_sim_time', default_value='', description='decided by mode; see the module doc'),
        DeclareLaunchArgument('check', default_value='none', description='none | launch | start'),
        DeclareLaunchArgument('real_enable', default_value='false'),
        DeclareLaunchArgument('port', default_value='/dev/ttyACM0'),
        DeclareLaunchArgument('calibration_file', default_value=''),
        DeclareLaunchArgument('max_velocity_rad_s', default_value='', description='so101 only; required for mode:=real'),
        DeclareLaunchArgument('bag', default_value=''),
        DeclareLaunchArgument('topics', default_value='', description='replay: required topics (comma separated)'),
        DeclareLaunchArgument('graph_out', default_value='/tmp/sim2real_graph.json'),
        DeclareLaunchArgument('settle_s', default_value='6.0'),
        DeclareLaunchArgument('clock_marker', default_value=''),
        OpaqueFunction(function=_setup),
    ])
