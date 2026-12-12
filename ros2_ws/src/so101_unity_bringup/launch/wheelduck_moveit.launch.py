"""ホイールダック風統合シーン用の MoveIt 2 起動（move_group + 軌道の受け口）。

so101_moveit_config の moveit.launch.py と同じ構成だが、統合シーンでは
/joint_states の stamp が sim 時刻（/clock）になるため、move_group と受け口にも
use_sim_time を効かせる。moveit.launch.py 側の use_sim_time は false 固定なので、
統合シーンの試行ではこちらを使う。

  ros2 launch so101_unity_bringup wheelduck_moveit.launch.py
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
    use_sim_time = LaunchConfiguration('use_sim_time')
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
        {'planning_pipelines': ['ompl'],
         'default_planning_pipeline': 'ompl',
         'ompl': _load_yaml('so101_moveit_config', 'config/ompl_planning.yaml')},
        {'trajectory_execution.allowed_goal_duration_margin': 5.0},
        {'trajectory_execution.allowed_execution_duration_scaling': 2.0},
        {'trajectory_execution.execution_duration_monitoring': True},
        {'use_sim_time': use_sim_time},
    ]

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument(
            'start_bridge', default_value='true',
            description='軌道の受け口（so101_trajectory_bridge）も起動するか'),
        Node(package='moveit_ros_move_group', executable='move_group',
             name='move_group', output='screen', parameters=move_group_params),
        Node(package='so101_trajectory_bridge', executable='trajectory_bridge',
             name='so101_trajectory_bridge', output='screen',
             parameters=[{'use_sim_time': use_sim_time}],
             condition=IfCondition(LaunchConfiguration('start_bridge'))),
    ])
