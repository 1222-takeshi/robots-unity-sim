"""4脚の driver を mode で起動する（共通入口 sim2real_bringup の robot:=quadruped の接続先）。

実体は quadruped_hardware の launch（ドライバ＋mock の骨格）。
ここでは mode と real_enable をそのまま渡し、任意の引数は指定されたときだけ
引き継ぐ（design.md 2 節: 共通入口は robot ごとの launch へ mode を渡すだけ）。

  ros2 launch sim2real_drivers quadruped.launch.py mode:=mock
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction, IncludeLaunchDescription,
                            OpaqueFunction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.substitutions.substitution_failure import SubstitutionFailure

FORWARDED = ('calibration_file', 'max_velocity_rad_s', 'type_profile', 'unit_profile')


def _cfg(context, name):
    return LaunchConfiguration(name).perform(context)


def _cfg_opt(context, name):
    try:
        return LaunchConfiguration(name).perform(context)
    except SubstitutionFailure:
        return ''


def _setup(context, *args, **kwargs):
    args = {'mode': _cfg(context, 'mode'),
            'real_enable': _cfg(context, 'real_enable')}
    for name in FORWARDED:
        value = _cfg_opt(context, name)
        if value:
            args[name] = value
    path = os.path.join(get_package_share_directory('quadruped_hardware'),
                        'launch', 'quadruped.launch.py')
    # forwarding=False: この launch の引数（空の既定値など）が、子の launch の既定値を隠さないようにする
    return [GroupAction(scoped=True, forwarding=False, actions=[
        IncludeLaunchDescription(PythonLaunchDescriptionSource(path),
                                 launch_arguments=args.items())])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='mock', description='sim | mock | real'),
        DeclareLaunchArgument('real_enable', default_value='false'),
        DeclareLaunchArgument('calibration_file', default_value=''),
        DeclareLaunchArgument('max_velocity_rad_s', default_value=''),
        DeclareLaunchArgument('type_profile', default_value=''),
        DeclareLaunchArgument('unit_profile', default_value=''),
        OpaqueFunction(function=_setup),
    ])
