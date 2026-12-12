"""SO-101 の Unity シミュレーションと ROS 2 をつなぐ launch。

  ros2 launch so101_unity_bringup so101_unity.launch.py [use_sim_time:=true] [start_endpoint:=true] [start_commander:=true ...]

frame_prefix（既定は空）: robot_state_publisher の frame_prefix。アームを別のロボットの
TF ツリーへ載せるときに使う（例: 車両の base_link の下へ arm_ 接頭辞のアームを付ける）。

use_sim_time の既定は false（Unity が /clock を出すまで。出るようになったら use_sim_time:=true と Unity 側の stampSource=PhysicsTime）。
Unity とのやり取りはトピックだけ（/joint_commands、/joint_states）。

起動するもの:
  - robot_state_publisher（so101_description の URDF。/joint_states → /tf）
  - sim_common_bringup/launch/sim_common.launch.py（入っていれば include。include_sim_common:=false で外す。
    引数は use_sim_time だけで、この launch の use_sim_time をそのまま渡す。sim_common 側の既定は true なので必ず渡す）
  - ROS-TCP-Endpoint（start_endpoint:=true のときだけ。compose の ros-jazzy はコンテナの起動時に 10001 番で立ち上げ済みなので、既定は false）
  - so101_joint_commander（start_commander:=true のときだけ。targets_file の列を送る）
"""
import os

from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

SIM_COMMON_PACKAGE = 'sim_common_bringup'
SIM_COMMON_LAUNCH = 'sim_common.launch.py'


def _robot_description():
    urdf = os.path.join(get_package_share_directory('so101_description'), 'urdf', 'so101_new_calib.urdf')
    with open(urdf, 'r') as f:
        return f.read()


def _sim_common(context, *args, **kwargs):
    if LaunchConfiguration('include_sim_common').perform(context).lower() not in ('true', '1', 'yes'):
        return [LogInfo(msg='sim_common_bringup: skipped (include_sim_common:=false)')]
    try:
        share = get_package_share_directory(SIM_COMMON_PACKAGE)
    except PackageNotFoundError:
        return [LogInfo(msg='sim_common_bringup: not installed; continuing without it')]
    path = os.path.join(share, 'launch', SIM_COMMON_LAUNCH)
    if not os.path.exists(path):
        return [LogInfo(msg=f'sim_common_bringup: {path} not found; continuing without it')]
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(path),
        launch_arguments={'use_sim_time': LaunchConfiguration('use_sim_time')}.items())]


def _default_targets():
    try:
        return os.path.join(get_package_share_directory('so101_joint_commander'), 'config', 'targets_poses.yaml')
    except PackageNotFoundError:
        return ''


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false',
                              description='true once Unity publishes /clock (set stampSource=PhysicsTime on the Unity side too)'),
        DeclareLaunchArgument('include_sim_common', default_value='true',
                              description='include sim_common_bringup/launch/sim_common.launch.py if installed'),
        DeclareLaunchArgument('start_endpoint', default_value='false',
                              description='start ROS-TCP-Endpoint here (the ros-jazzy container already runs one)'),
        DeclareLaunchArgument('ros_ip', default_value='0.0.0.0'),
        DeclareLaunchArgument('ros_tcp_port', default_value='10001'),
        DeclareLaunchArgument('start_commander', default_value='false'),
        DeclareLaunchArgument('frame_prefix', default_value='',
                              description='prefix for the arm TF frames (e.g. arm_ when mounted on a vehicle)'),
        DeclareLaunchArgument('targets_file', default_value=_default_targets()),

        Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
             parameters=[{'robot_description': _robot_description(), 'use_sim_time': use_sim_time,
                          'frame_prefix': LaunchConfiguration('frame_prefix')}]),

        OpaqueFunction(function=_sim_common),

        Node(package='ros_tcp_endpoint', executable='default_server_endpoint', output='screen',
             condition=IfCondition(LaunchConfiguration('start_endpoint')),
             parameters=[{'ROS_IP': LaunchConfiguration('ros_ip'),
                          'ROS_TCP_PORT': LaunchConfiguration('ros_tcp_port')}]),

        Node(package='so101_joint_commander', executable='send_joint_targets', output='screen',
             condition=IfCondition(LaunchConfiguration('start_commander')),
             parameters=[{'targets_file': LaunchConfiguration('targets_file'), 'use_sim_time': use_sim_time}]),
    ])
