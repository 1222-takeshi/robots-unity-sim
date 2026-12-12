"""SO-101 の MoveIt 2 を起動する（move_group + 軌道の受け口）。

ドライバは別に起動しておくこと。計画側はドライバの mode を知らない:

  # ターミナル1: ドライバ（mock / sim / real のどれか）
  ros2 launch so101_hardware so101.launch.py mode:=mock
  # ターミナル2: MoveIt
  ros2 launch so101_moveit_config moveit.launch.py

この launch が起動するもの:
  - move_group（計画。URDF は so101_description、SRDF 等はこのパッケージの config）
  - so101_trajectory_bridge（FollowJointTrajectory の受け口。
    /joint_commands と /joint_states でドライバにつながる）

robot_state_publisher はドライバ側の launch（so101.launch.py）が起動するので、
ここでは起動しない（二重に起動すると /joint_states の TF が競合する）。
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


def _load_yaml(package, relpath):
    with open(os.path.join(get_package_share_directory(package), relpath), 'r') as f:
        return yaml.safe_load(f)


def _read(package, relpath):
    with open(os.path.join(get_package_share_directory(package), relpath), 'r') as f:
        return f.read()


def generate_launch_description():
    urdf = _read('so101_description', 'urdf/so101_new_calib.urdf')
    srdf = _read('so101_moveit_config', 'config/so101.srdf')

    move_group_params = [
        {'robot_description': urdf},
        {'robot_description_semantic': srdf},
        {'robot_description_kinematics':
            _load_yaml('so101_moveit_config', 'config/kinematics.yaml')},
        {'robot_description_planning':
            _load_yaml('so101_moveit_config', 'config/joint_limits.yaml')},
        _load_yaml('so101_moveit_config', 'config/moveit_controllers.yaml'),
        # 計画パイプラインは moveit_configs_utils と同じ形で渡す:
        # planning_pipelines（名前の列）＋ パイプライン名の名前空間に設定一式
        {'planning_pipelines': ['ompl'],
         'default_planning_pipeline': 'ompl',
         'ompl': _load_yaml('so101_moveit_config', 'config/ompl_planning.yaml')},
        # 軌道の実行: 受け口側の到達確認に少し余裕を持たせる
        {'trajectory_execution.allowed_goal_duration_margin': 5.0},
        {'trajectory_execution.allowed_execution_duration_scaling': 2.0},
        {'trajectory_execution.execution_duration_monitoring': True},
        {'use_sim_time': False},
    ]

    return LaunchDescription([
        DeclareLaunchArgument(
            'start_bridge', default_value='true',
            description='軌道の受け口（so101_trajectory_bridge）も起動するか'),
        Node(package='moveit_ros_move_group', executable='move_group',
             name='move_group', output='screen', parameters=move_group_params),
        Node(package='so101_trajectory_bridge', executable='trajectory_bridge',
             name='so101_trajectory_bridge', output='screen',
             condition=IfCondition(LaunchConfiguration('start_bridge'))),
    ])
