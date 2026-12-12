"""ホイールダック風統合シーン（DiffDrive 車両＋SO-101 アーム）の ROS 2 起動。

  ros2 launch so101_unity_bringup wheelduck_integrated.launch.py

統合形での TF と /clock の取り決め:
  - /clock は車両側（Unity の DiffDriveClockPublisher）が一本で出す。
    アーム側は /clock を出さない。ROS 側は use_sim_time:=true で揃え、
    Unity 側の SO-101 関節状態は stampSource=PhysicsTime で同じ時刻軸に載せる。
  - アームの TF は frame_prefix=arm_ で arm_base_link 系にし、車両の base_link と
    名前が衝突しないようにする。車両 base_link との間は搭載位置の静的 TF でつなぐ。
    搭載位置は統合シーンの配置（デッキ上面 z=0.0536、後部 x=-0.048、向きは
    車両左側へ +90 度）から決めた値で、Unity 側の実測と突き合わせて確認する。

MoveIt を使う場合は moveit.launch.py を別に起動する（計画側はこの launch を知らない）。
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# 車両 base_link -> arm_base_link（搭載位置。Unity 側の配置実測に対応）
ARM_MOUNT_X = -0.048
ARM_MOUNT_Y = 0.0
ARM_MOUNT_Z = 0.0536
ARM_MOUNT_YAW = 1.5707963267948966  # +90 度（アームの前方 = 車両の左側）


def generate_launch_description():
    bringup = os.path.join(get_package_share_directory('so101_unity_bringup'),
                           'launch', 'so101_unity.launch.py')
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true',
                              description='Unity publishes /clock in the integrated scene'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(bringup),
            launch_arguments={
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'frame_prefix': 'arm_',
                'include_sim_common': 'true',
                'start_endpoint': 'false',
                'start_commander': 'false',
            }.items()),
        Node(package='tf2_ros', executable='static_transform_publisher',
             name='wheelduck_arm_mount_tf', output='screen',
             # 引数は x y z yaw pitch roll の順（static_transform_publisher の規約）。
             arguments=[str(ARM_MOUNT_X), str(ARM_MOUNT_Y), str(ARM_MOUNT_Z),
                        str(ARM_MOUNT_YAW), '0', '0', 'base_link', 'arm_base_link']),
    ])
