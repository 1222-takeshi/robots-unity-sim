#!/usr/bin/env python3
"""make_bag.py <robot> <bag dir> - replay の確認用の bag を作る（指令の列 + 出力の列、10 s）。"""
import sys

from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Float64MultiArray, String
from tf2_msgs.msg import TFMessage

from sim2real_bringup import bag_io

SEC = 10
# /tf_static に入れる固定変換: (親, 子, 並進 xyz, 回転 xyzw)
STATIC_TF = {
    # so101_new_calib.urdf の gripper_frame_joint（rpy = 0, pi, 0）
    'so101': ('gripper_link', 'gripper_frame_link', (-0.0079, -0.000218121, -0.0981274), (0.0, 1.0, 0.0, 0.0)),
    # ddr.urdf.xacro の laser_joint
    'diffdrive': ('base_link', 'laser_frame', (0.05, 0.0, 0.05), (0.0, 0.0, 0.0, 1.0)),
    # balance_bot.urdf の imu_joint
    'pendulum': ('base_link', 'imu_link', (0.05, 0.0, 0.04), (0.0, 0.0, 0.0, 1.0)),
}


def static_tf(robot):
    parent, child, xyz, quat = STATIC_TF[robot]
    t = TransformStamped(child_frame_id=child)   # header.stamp は 0 のまま
    t.header.frame_id = parent
    v, q = t.transform.translation, t.transform.rotation
    v.x, v.y, v.z = xyz
    q.x, q.y, q.z, q.w = quat
    return TFMessage(transforms=[t])


def build(robot):
    msgs, topics = [], {}
    if robot == 'so101':
        topics = {'/joint_commands': 'sensor_msgs/msg/JointState', '/joint_states': 'sensor_msgs/msg/JointState'}
        names = ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll', 'gripper']
        for k in range(SEC * 10):
            m = JointState(name=names, position=[0.1 * (k % 5)] * 6)
            m.header.stamp.sec, m.header.stamp.nanosec = divmod(k * 100_000_000, 10**9)
            msgs.append(('/joint_commands', int(k * 1e8), m))
        for k in range(SEC * 50):
            m = JointState(name=names, position=[0.01 * (k % 50)] * 6)
            m.header.stamp.sec, m.header.stamp.nanosec = divmod(k * 20_000_000, 10**9)
            msgs.append(('/joint_states', int(k * 2e7), m))
    elif robot == 'diffdrive':
        topics = {'/cmd_vel': 'geometry_msgs/msg/Twist', '/odom': 'nav_msgs/msg/Odometry'}
        for k in range(SEC * 10):
            m = Twist()
            m.linear.x = 0.1 * (k % 4)
            msgs.append(('/cmd_vel', int(k * 1e8), m))
        for k in range(SEC * 50):
            m = Odometry()
            m.header.stamp.sec, m.header.stamp.nanosec = divmod(k * 20_000_000, 10**9)
            m.header.frame_id, m.child_frame_id = 'odom', 'base_link'
            msgs.append(('/odom', int(k * 2e7), m))
    else:
        topics = {'/left_wheel_effort_controller/commands': 'std_msgs/msg/Float64MultiArray',
                  '/right_wheel_effort_controller/commands': 'std_msgs/msg/Float64MultiArray',
                  '/imu': 'sensor_msgs/msg/Imu'}
        for k in range(SEC * 20):
            for side in ('left', 'right'):
                msgs.append((f'/{side}_wheel_effort_controller/commands', int(k * 5e7), Float64MultiArray(data=[0.01 * (k % 5)])))
        for k in range(SEC * 100):
            m = Imu()
            m.header.stamp.sec, m.header.stamp.nanosec = divmod(k * 10_000_000, 10**9)
            m.header.frame_id = 'imu_link'
            msgs.append(('/imu', int(k * 1e7), m))
    # イベント類（全機種共通）
    topics.update({'/tf_static': 'tf2_msgs/msg/TFMessage', '/eval/event': 'std_msgs/msg/String'})
    msgs.append(('/tf_static', 0, static_tf(robot)))
    msgs.append(('/eval/event', 0, String(data='start')))
    msgs.append(('/eval/event', SEC * 1_000_000_000, String(data='end')))
    msgs.sort(key=lambda x: x[1])
    return topics, msgs


if __name__ == '__main__':
    topics, msgs = build(sys.argv[1])
    bag_io.write_bag(sys.argv[2], topics, msgs)
    print(f'{sys.argv[1]}: {len(msgs)} messages -> {sys.argv[2]}')
