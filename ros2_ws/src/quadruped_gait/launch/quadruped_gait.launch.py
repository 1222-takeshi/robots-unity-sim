"""4脚の歩容ノードと姿勢推定ノードを起動する。

  ros2 launch quadruped_gait quadruped_gait.launch.py
  ros2 launch quadruped_gait quadruped_gait.launch.py params_file:=<YAML>

入力は /cmd_vel と /imu、出力は /joint_commands と /posture で、ドライバ
（quadruped_hardware）や sim / mock の供給元とは独立に差し替えられる
（設計メモ §5.2: 歩容・姿勢推定ノードは mode 共通、上側は mode を知らない）。

params_file は歩容パラメータの読み元の YAML（quadruped_gait/params.py）。
未指定なら同梱の config/gait_params.yaml（= 参照実装の値）を使う。
空文字を渡すとファイルを使わず、コード既定値（同じく参照実装の値）と
ROS パラメータだけで決める。
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _cfg(context, name):
    return LaunchConfiguration(name).perform(context)


def _setup(context, *args, **kwargs):
    params_file = _cfg(context, 'params_file')
    gait_params = []
    if params_file:
        gait_params.append({'params_file': params_file})
    return [
        Node(package='quadruped_gait', executable='quadruped_gait_node',
             output='screen', parameters=gait_params),
        Node(package='quadruped_gait', executable='quadruped_posture_node',
             output='screen'),
    ]


def generate_launch_description():
    default_params = os.path.join(get_package_share_directory('quadruped_gait'),
                                  'config', 'gait_params.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=default_params,
                              description='歩容パラメータの YAML（空文字で無効）'),
        OpaqueFunction(function=_setup),
    ])
