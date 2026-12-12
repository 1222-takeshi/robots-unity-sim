"""倒立二輪の driver を mode で起動する。sim の Unity アセットは F2 以降（design.md 8 節）なのでまだない。

  ros2 launch sim2real_drivers pendulum.launch.py mode:=mock
real は実機のプロトコルが未確定（実機の OS/distro 未決）なので、設定を検査して終了コード 1 で止まる。
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PACKAGE, EXECUTABLE, ROBOT = 'sim2real_drivers', 'pendulum_driver', 'pendulum'


def _setup(context, *args, **kwargs):
    mode = LaunchConfiguration('mode').perform(context)
    if mode == 'sim':
        raise RuntimeError(f'{ROBOT}: mode:=sim has no Unity asset yet (F2 or later)')
    if mode == 'real':
        raise RuntimeError(f'{ROBOT}: mode:=real is refused: the real transport is not defined yet (実機の OS/distro 未決)')
    if mode not in ('mock', 'real'):
        raise RuntimeError(f'{ROBOT}: mode must be sim|mock|real, got {mode!r}')
    return [Node(package=PACKAGE, executable=EXECUTABLE, output='screen',
                 parameters=[{'transport': 'mock', 'use_sim_time': False,
                              'real_enable': LaunchConfiguration('real_enable').perform(context).lower() == 'true'}])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='mock', description='sim | mock | real'),
        DeclareLaunchArgument('real_enable', default_value='false'),
        OpaqueFunction(function=_setup),
    ])
