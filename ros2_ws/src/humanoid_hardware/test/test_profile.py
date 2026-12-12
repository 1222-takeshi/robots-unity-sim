"""個体プロファイルの解決（設計書 parameter_profiles.md §7.1・§8）。

既存機種（DiffDrive / SO-101 / quadruped）と同じ方式で、同じ入力からは
同じ有効値・同じ正規化ダンプ・同じハッシュが得られることをゴールデン値で
固定する。humanoid の Unity 側ローダは未実装のため、ゴールデンは本テスト
（ROS 側）で先に固定し、Unity 側は実装時に本テストと同じ値に合わせる。

値はいずれも設計値である。幾何と質量配分は H-1 の URDF
（humanoid_description）の設計値が出典で、質量は URDF の inertial を正と
する写しであることは、URDF の inertial 合計との一致でも確認する。
"""
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

from humanoid_hardware import profile
from humanoid_hardware.profile import ProfileError

# 個体プロファイルのフィクスチャ（Unity 側ができた時点で文面まで同一に保つ）。
UNIT_YAML = """\
/**:
  ros__parameters:
    profile:
      robot: humanoid
      unit: unit-reconcile
      schema_version: 1
    body:
      mass_kg: 4.2
    legs:
      left:
        drive:
          hip_pitch:
            stiffness: 9000.0
        servo:
          goal_speed: 2.8
      right:
        geometry:
          shank_m: 0.285
        mass:
          thigh_kg: 2.5
    upper_body:
      waist:
        drive:
          waist_pitch:
            force_limit_nm: 28.0
      arms:
        left:
          mass:
            upper_arm_kg: 1.35
      head:
        servo:
          goal_acc: 25.0
    imu:
      mount:
        forward_m: 0.01
"""

EXPECTED_DEFAULT_DUMP = [
'profile.robot=humanoid',
'profile.unit=default',
'profile.schema_version=1',
'body.mass_kg=4',
'body.hip_positions.left_y_m=0.095',
'body.hip_positions.right_y_m=-0.095',
'body.hip_positions.z_m=-0.02',
'legs.left.geometry.thigh_m=0.28',
'legs.left.geometry.shank_m=0.28',
'legs.left.geometry.sole_drop_m=0.06',
'legs.left.geometry.foot_length_m=0.23',
'legs.left.geometry.foot_width_m=0.095',
'legs.left.mass.hip_yaw_kg=0.4',
'legs.left.mass.hip_roll_kg=0.4',
'legs.left.mass.thigh_kg=2.4',
'legs.left.mass.shank_kg=1.5',
'legs.left.mass.ankle_pitch_kg=0.25',
'legs.left.mass.foot_kg=0.7',
'legs.left.drive.hip_yaw.stiffness=10000',
'legs.left.drive.hip_yaw.damping=100',
'legs.left.drive.hip_yaw.force_limit_nm=40',
'legs.left.drive.hip_yaw.joint_friction=0.05',
'legs.left.drive.hip_yaw.angular_damping=0.05',
'legs.left.drive.hip_yaw.sign=1',
'legs.left.drive.hip_roll.stiffness=10000',
'legs.left.drive.hip_roll.damping=100',
'legs.left.drive.hip_roll.force_limit_nm=40',
'legs.left.drive.hip_roll.joint_friction=0.05',
'legs.left.drive.hip_roll.angular_damping=0.05',
'legs.left.drive.hip_roll.sign=1',
'legs.left.drive.hip_pitch.stiffness=10000',
'legs.left.drive.hip_pitch.damping=100',
'legs.left.drive.hip_pitch.force_limit_nm=45',
'legs.left.drive.hip_pitch.joint_friction=0.05',
'legs.left.drive.hip_pitch.angular_damping=0.05',
'legs.left.drive.hip_pitch.sign=1',
'legs.left.drive.knee_pitch.stiffness=10000',
'legs.left.drive.knee_pitch.damping=100',
'legs.left.drive.knee_pitch.force_limit_nm=45',
'legs.left.drive.knee_pitch.joint_friction=0.05',
'legs.left.drive.knee_pitch.angular_damping=0.05',
'legs.left.drive.knee_pitch.sign=1',
'legs.left.drive.ankle_pitch.stiffness=10000',
'legs.left.drive.ankle_pitch.damping=100',
'legs.left.drive.ankle_pitch.force_limit_nm=15',
'legs.left.drive.ankle_pitch.joint_friction=0.05',
'legs.left.drive.ankle_pitch.angular_damping=0.05',
'legs.left.drive.ankle_pitch.sign=1',
'legs.left.drive.ankle_roll.stiffness=10000',
'legs.left.drive.ankle_roll.damping=100',
'legs.left.drive.ankle_roll.force_limit_nm=12',
'legs.left.drive.ankle_roll.joint_friction=0.05',
'legs.left.drive.ankle_roll.angular_damping=0.05',
'legs.left.drive.ankle_roll.sign=1',
'legs.left.servo.goal_speed=3',
'legs.left.servo.goal_acc=30',
'legs.right.geometry.thigh_m=0.28',
'legs.right.geometry.shank_m=0.28',
'legs.right.geometry.sole_drop_m=0.06',
'legs.right.geometry.foot_length_m=0.23',
'legs.right.geometry.foot_width_m=0.095',
'legs.right.mass.hip_yaw_kg=0.4',
'legs.right.mass.hip_roll_kg=0.4',
'legs.right.mass.thigh_kg=2.4',
'legs.right.mass.shank_kg=1.5',
'legs.right.mass.ankle_pitch_kg=0.25',
'legs.right.mass.foot_kg=0.7',
'legs.right.drive.hip_yaw.stiffness=10000',
'legs.right.drive.hip_yaw.damping=100',
'legs.right.drive.hip_yaw.force_limit_nm=40',
'legs.right.drive.hip_yaw.joint_friction=0.05',
'legs.right.drive.hip_yaw.angular_damping=0.05',
'legs.right.drive.hip_yaw.sign=1',
'legs.right.drive.hip_roll.stiffness=10000',
'legs.right.drive.hip_roll.damping=100',
'legs.right.drive.hip_roll.force_limit_nm=40',
'legs.right.drive.hip_roll.joint_friction=0.05',
'legs.right.drive.hip_roll.angular_damping=0.05',
'legs.right.drive.hip_roll.sign=1',
'legs.right.drive.hip_pitch.stiffness=10000',
'legs.right.drive.hip_pitch.damping=100',
'legs.right.drive.hip_pitch.force_limit_nm=45',
'legs.right.drive.hip_pitch.joint_friction=0.05',
'legs.right.drive.hip_pitch.angular_damping=0.05',
'legs.right.drive.hip_pitch.sign=1',
'legs.right.drive.knee_pitch.stiffness=10000',
'legs.right.drive.knee_pitch.damping=100',
'legs.right.drive.knee_pitch.force_limit_nm=45',
'legs.right.drive.knee_pitch.joint_friction=0.05',
'legs.right.drive.knee_pitch.angular_damping=0.05',
'legs.right.drive.knee_pitch.sign=1',
'legs.right.drive.ankle_pitch.stiffness=10000',
'legs.right.drive.ankle_pitch.damping=100',
'legs.right.drive.ankle_pitch.force_limit_nm=15',
'legs.right.drive.ankle_pitch.joint_friction=0.05',
'legs.right.drive.ankle_pitch.angular_damping=0.05',
'legs.right.drive.ankle_pitch.sign=1',
'legs.right.drive.ankle_roll.stiffness=10000',
'legs.right.drive.ankle_roll.damping=100',
'legs.right.drive.ankle_roll.force_limit_nm=12',
'legs.right.drive.ankle_roll.joint_friction=0.05',
'legs.right.drive.ankle_roll.angular_damping=0.05',
'legs.right.drive.ankle_roll.sign=1',
'legs.right.servo.goal_speed=3',
'legs.right.servo.goal_acc=30',
'upper_body.waist.mass.waist_yaw_kg=0.8',
'upper_body.waist.mass.torso_kg=9',
'upper_body.waist.drive.waist_yaw.stiffness=10000',
'upper_body.waist.drive.waist_yaw.damping=100',
'upper_body.waist.drive.waist_yaw.force_limit_nm=30',
'upper_body.waist.drive.waist_yaw.joint_friction=0.05',
'upper_body.waist.drive.waist_yaw.angular_damping=0.05',
'upper_body.waist.drive.waist_yaw.sign=1',
'upper_body.waist.drive.waist_pitch.stiffness=10000',
'upper_body.waist.drive.waist_pitch.damping=100',
'upper_body.waist.drive.waist_pitch.force_limit_nm=30',
'upper_body.waist.drive.waist_pitch.joint_friction=0.05',
'upper_body.waist.drive.waist_pitch.angular_damping=0.05',
'upper_body.waist.drive.waist_pitch.sign=1',
'upper_body.waist.servo.goal_speed=2.5',
'upper_body.waist.servo.goal_acc=25',
'upper_body.arms.left.geometry.shoulder_y_m=0.2',
'upper_body.arms.left.geometry.shoulder_z_m=0.34',
'upper_body.arms.left.geometry.upper_arm_m=0.26',
'upper_body.arms.left.geometry.forearm_m=0.24',
'upper_body.arms.left.mass.shoulder_pitch_kg=0.3',
'upper_body.arms.left.mass.shoulder_roll_kg=0.3',
'upper_body.arms.left.mass.upper_arm_kg=1.3',
'upper_body.arms.left.mass.forearm_kg=0.9',
'upper_body.arms.left.mass.wrist_pitch_kg=0.2',
'upper_body.arms.left.mass.hand_kg=0.35',
'upper_body.arms.left.drive.shoulder_pitch.stiffness=10000',
'upper_body.arms.left.drive.shoulder_pitch.damping=100',
'upper_body.arms.left.drive.shoulder_pitch.force_limit_nm=12',
'upper_body.arms.left.drive.shoulder_pitch.joint_friction=0.05',
'upper_body.arms.left.drive.shoulder_pitch.angular_damping=0.05',
'upper_body.arms.left.drive.shoulder_pitch.sign=1',
'upper_body.arms.left.drive.shoulder_roll.stiffness=10000',
'upper_body.arms.left.drive.shoulder_roll.damping=100',
'upper_body.arms.left.drive.shoulder_roll.force_limit_nm=12',
'upper_body.arms.left.drive.shoulder_roll.joint_friction=0.05',
'upper_body.arms.left.drive.shoulder_roll.angular_damping=0.05',
'upper_body.arms.left.drive.shoulder_roll.sign=1',
'upper_body.arms.left.drive.shoulder_yaw.stiffness=10000',
'upper_body.arms.left.drive.shoulder_yaw.damping=100',
'upper_body.arms.left.drive.shoulder_yaw.force_limit_nm=8',
'upper_body.arms.left.drive.shoulder_yaw.joint_friction=0.05',
'upper_body.arms.left.drive.shoulder_yaw.angular_damping=0.05',
'upper_body.arms.left.drive.shoulder_yaw.sign=1',
'upper_body.arms.left.drive.elbow_pitch.stiffness=10000',
'upper_body.arms.left.drive.elbow_pitch.damping=100',
'upper_body.arms.left.drive.elbow_pitch.force_limit_nm=10',
'upper_body.arms.left.drive.elbow_pitch.joint_friction=0.05',
'upper_body.arms.left.drive.elbow_pitch.angular_damping=0.05',
'upper_body.arms.left.drive.elbow_pitch.sign=1',
'upper_body.arms.left.drive.wrist_pitch.stiffness=10000',
'upper_body.arms.left.drive.wrist_pitch.damping=100',
'upper_body.arms.left.drive.wrist_pitch.force_limit_nm=4',
'upper_body.arms.left.drive.wrist_pitch.joint_friction=0.05',
'upper_body.arms.left.drive.wrist_pitch.angular_damping=0.05',
'upper_body.arms.left.drive.wrist_pitch.sign=1',
'upper_body.arms.left.drive.wrist_roll.stiffness=10000',
'upper_body.arms.left.drive.wrist_roll.damping=100',
'upper_body.arms.left.drive.wrist_roll.force_limit_nm=3',
'upper_body.arms.left.drive.wrist_roll.joint_friction=0.05',
'upper_body.arms.left.drive.wrist_roll.angular_damping=0.05',
'upper_body.arms.left.drive.wrist_roll.sign=1',
'upper_body.arms.left.servo.goal_speed=4',
'upper_body.arms.left.servo.goal_acc=40',
'upper_body.arms.right.geometry.shoulder_y_m=-0.2',
'upper_body.arms.right.geometry.shoulder_z_m=0.34',
'upper_body.arms.right.geometry.upper_arm_m=0.26',
'upper_body.arms.right.geometry.forearm_m=0.24',
'upper_body.arms.right.mass.shoulder_pitch_kg=0.3',
'upper_body.arms.right.mass.shoulder_roll_kg=0.3',
'upper_body.arms.right.mass.upper_arm_kg=1.3',
'upper_body.arms.right.mass.forearm_kg=0.9',
'upper_body.arms.right.mass.wrist_pitch_kg=0.2',
'upper_body.arms.right.mass.hand_kg=0.35',
'upper_body.arms.right.drive.shoulder_pitch.stiffness=10000',
'upper_body.arms.right.drive.shoulder_pitch.damping=100',
'upper_body.arms.right.drive.shoulder_pitch.force_limit_nm=12',
'upper_body.arms.right.drive.shoulder_pitch.joint_friction=0.05',
'upper_body.arms.right.drive.shoulder_pitch.angular_damping=0.05',
'upper_body.arms.right.drive.shoulder_pitch.sign=1',
'upper_body.arms.right.drive.shoulder_roll.stiffness=10000',
'upper_body.arms.right.drive.shoulder_roll.damping=100',
'upper_body.arms.right.drive.shoulder_roll.force_limit_nm=12',
'upper_body.arms.right.drive.shoulder_roll.joint_friction=0.05',
'upper_body.arms.right.drive.shoulder_roll.angular_damping=0.05',
'upper_body.arms.right.drive.shoulder_roll.sign=1',
'upper_body.arms.right.drive.shoulder_yaw.stiffness=10000',
'upper_body.arms.right.drive.shoulder_yaw.damping=100',
'upper_body.arms.right.drive.shoulder_yaw.force_limit_nm=8',
'upper_body.arms.right.drive.shoulder_yaw.joint_friction=0.05',
'upper_body.arms.right.drive.shoulder_yaw.angular_damping=0.05',
'upper_body.arms.right.drive.shoulder_yaw.sign=1',
'upper_body.arms.right.drive.elbow_pitch.stiffness=10000',
'upper_body.arms.right.drive.elbow_pitch.damping=100',
'upper_body.arms.right.drive.elbow_pitch.force_limit_nm=10',
'upper_body.arms.right.drive.elbow_pitch.joint_friction=0.05',
'upper_body.arms.right.drive.elbow_pitch.angular_damping=0.05',
'upper_body.arms.right.drive.elbow_pitch.sign=1',
'upper_body.arms.right.drive.wrist_pitch.stiffness=10000',
'upper_body.arms.right.drive.wrist_pitch.damping=100',
'upper_body.arms.right.drive.wrist_pitch.force_limit_nm=4',
'upper_body.arms.right.drive.wrist_pitch.joint_friction=0.05',
'upper_body.arms.right.drive.wrist_pitch.angular_damping=0.05',
'upper_body.arms.right.drive.wrist_pitch.sign=1',
'upper_body.arms.right.drive.wrist_roll.stiffness=10000',
'upper_body.arms.right.drive.wrist_roll.damping=100',
'upper_body.arms.right.drive.wrist_roll.force_limit_nm=3',
'upper_body.arms.right.drive.wrist_roll.joint_friction=0.05',
'upper_body.arms.right.drive.wrist_roll.angular_damping=0.05',
'upper_body.arms.right.drive.wrist_roll.sign=1',
'upper_body.arms.right.servo.goal_speed=4',
'upper_body.arms.right.servo.goal_acc=40',
'upper_body.head.mass.neck_kg=0.3',
'upper_body.head.mass.head_kg=2.4',
'upper_body.head.drive.neck_yaw.stiffness=10000',
'upper_body.head.drive.neck_yaw.damping=100',
'upper_body.head.drive.neck_yaw.force_limit_nm=3',
'upper_body.head.drive.neck_yaw.joint_friction=0.05',
'upper_body.head.drive.neck_yaw.angular_damping=0.05',
'upper_body.head.drive.neck_yaw.sign=1',
'upper_body.head.drive.neck_pitch.stiffness=10000',
'upper_body.head.drive.neck_pitch.damping=100',
'upper_body.head.drive.neck_pitch.force_limit_nm=3',
'upper_body.head.drive.neck_pitch.joint_friction=0.05',
'upper_body.head.drive.neck_pitch.angular_damping=0.05',
'upper_body.head.drive.neck_pitch.sign=1',
'upper_body.head.servo.goal_speed=3',
'upper_body.head.servo.goal_acc=30',
'imu.mount.forward_m=0',
'imu.mount.side_m=0',
'imu.mount.up_m=0',
]
EXPECTED_DEFAULT_HASH = 'fa9464a29f56'

EXPECTED_UNIT_DUMP = [
'profile.robot=humanoid',
'profile.unit=unit-reconcile',
'profile.schema_version=1',
'body.mass_kg=4.2',
'body.hip_positions.left_y_m=0.095',
'body.hip_positions.right_y_m=-0.095',
'body.hip_positions.z_m=-0.02',
'legs.left.geometry.thigh_m=0.28',
'legs.left.geometry.shank_m=0.28',
'legs.left.geometry.sole_drop_m=0.06',
'legs.left.geometry.foot_length_m=0.23',
'legs.left.geometry.foot_width_m=0.095',
'legs.left.mass.hip_yaw_kg=0.4',
'legs.left.mass.hip_roll_kg=0.4',
'legs.left.mass.thigh_kg=2.4',
'legs.left.mass.shank_kg=1.5',
'legs.left.mass.ankle_pitch_kg=0.25',
'legs.left.mass.foot_kg=0.7',
'legs.left.drive.hip_yaw.stiffness=10000',
'legs.left.drive.hip_yaw.damping=100',
'legs.left.drive.hip_yaw.force_limit_nm=40',
'legs.left.drive.hip_yaw.joint_friction=0.05',
'legs.left.drive.hip_yaw.angular_damping=0.05',
'legs.left.drive.hip_yaw.sign=1',
'legs.left.drive.hip_roll.stiffness=10000',
'legs.left.drive.hip_roll.damping=100',
'legs.left.drive.hip_roll.force_limit_nm=40',
'legs.left.drive.hip_roll.joint_friction=0.05',
'legs.left.drive.hip_roll.angular_damping=0.05',
'legs.left.drive.hip_roll.sign=1',
'legs.left.drive.hip_pitch.stiffness=9000',
'legs.left.drive.hip_pitch.damping=100',
'legs.left.drive.hip_pitch.force_limit_nm=45',
'legs.left.drive.hip_pitch.joint_friction=0.05',
'legs.left.drive.hip_pitch.angular_damping=0.05',
'legs.left.drive.hip_pitch.sign=1',
'legs.left.drive.knee_pitch.stiffness=10000',
'legs.left.drive.knee_pitch.damping=100',
'legs.left.drive.knee_pitch.force_limit_nm=45',
'legs.left.drive.knee_pitch.joint_friction=0.05',
'legs.left.drive.knee_pitch.angular_damping=0.05',
'legs.left.drive.knee_pitch.sign=1',
'legs.left.drive.ankle_pitch.stiffness=10000',
'legs.left.drive.ankle_pitch.damping=100',
'legs.left.drive.ankle_pitch.force_limit_nm=15',
'legs.left.drive.ankle_pitch.joint_friction=0.05',
'legs.left.drive.ankle_pitch.angular_damping=0.05',
'legs.left.drive.ankle_pitch.sign=1',
'legs.left.drive.ankle_roll.stiffness=10000',
'legs.left.drive.ankle_roll.damping=100',
'legs.left.drive.ankle_roll.force_limit_nm=12',
'legs.left.drive.ankle_roll.joint_friction=0.05',
'legs.left.drive.ankle_roll.angular_damping=0.05',
'legs.left.drive.ankle_roll.sign=1',
'legs.left.servo.goal_speed=2.8',
'legs.left.servo.goal_acc=30',
'legs.right.geometry.thigh_m=0.28',
'legs.right.geometry.shank_m=0.285',
'legs.right.geometry.sole_drop_m=0.06',
'legs.right.geometry.foot_length_m=0.23',
'legs.right.geometry.foot_width_m=0.095',
'legs.right.mass.hip_yaw_kg=0.4',
'legs.right.mass.hip_roll_kg=0.4',
'legs.right.mass.thigh_kg=2.5',
'legs.right.mass.shank_kg=1.5',
'legs.right.mass.ankle_pitch_kg=0.25',
'legs.right.mass.foot_kg=0.7',
'legs.right.drive.hip_yaw.stiffness=10000',
'legs.right.drive.hip_yaw.damping=100',
'legs.right.drive.hip_yaw.force_limit_nm=40',
'legs.right.drive.hip_yaw.joint_friction=0.05',
'legs.right.drive.hip_yaw.angular_damping=0.05',
'legs.right.drive.hip_yaw.sign=1',
'legs.right.drive.hip_roll.stiffness=10000',
'legs.right.drive.hip_roll.damping=100',
'legs.right.drive.hip_roll.force_limit_nm=40',
'legs.right.drive.hip_roll.joint_friction=0.05',
'legs.right.drive.hip_roll.angular_damping=0.05',
'legs.right.drive.hip_roll.sign=1',
'legs.right.drive.hip_pitch.stiffness=10000',
'legs.right.drive.hip_pitch.damping=100',
'legs.right.drive.hip_pitch.force_limit_nm=45',
'legs.right.drive.hip_pitch.joint_friction=0.05',
'legs.right.drive.hip_pitch.angular_damping=0.05',
'legs.right.drive.hip_pitch.sign=1',
'legs.right.drive.knee_pitch.stiffness=10000',
'legs.right.drive.knee_pitch.damping=100',
'legs.right.drive.knee_pitch.force_limit_nm=45',
'legs.right.drive.knee_pitch.joint_friction=0.05',
'legs.right.drive.knee_pitch.angular_damping=0.05',
'legs.right.drive.knee_pitch.sign=1',
'legs.right.drive.ankle_pitch.stiffness=10000',
'legs.right.drive.ankle_pitch.damping=100',
'legs.right.drive.ankle_pitch.force_limit_nm=15',
'legs.right.drive.ankle_pitch.joint_friction=0.05',
'legs.right.drive.ankle_pitch.angular_damping=0.05',
'legs.right.drive.ankle_pitch.sign=1',
'legs.right.drive.ankle_roll.stiffness=10000',
'legs.right.drive.ankle_roll.damping=100',
'legs.right.drive.ankle_roll.force_limit_nm=12',
'legs.right.drive.ankle_roll.joint_friction=0.05',
'legs.right.drive.ankle_roll.angular_damping=0.05',
'legs.right.drive.ankle_roll.sign=1',
'legs.right.servo.goal_speed=3',
'legs.right.servo.goal_acc=30',
'upper_body.waist.mass.waist_yaw_kg=0.8',
'upper_body.waist.mass.torso_kg=9',
'upper_body.waist.drive.waist_yaw.stiffness=10000',
'upper_body.waist.drive.waist_yaw.damping=100',
'upper_body.waist.drive.waist_yaw.force_limit_nm=30',
'upper_body.waist.drive.waist_yaw.joint_friction=0.05',
'upper_body.waist.drive.waist_yaw.angular_damping=0.05',
'upper_body.waist.drive.waist_yaw.sign=1',
'upper_body.waist.drive.waist_pitch.stiffness=10000',
'upper_body.waist.drive.waist_pitch.damping=100',
'upper_body.waist.drive.waist_pitch.force_limit_nm=28',
'upper_body.waist.drive.waist_pitch.joint_friction=0.05',
'upper_body.waist.drive.waist_pitch.angular_damping=0.05',
'upper_body.waist.drive.waist_pitch.sign=1',
'upper_body.waist.servo.goal_speed=2.5',
'upper_body.waist.servo.goal_acc=25',
'upper_body.arms.left.geometry.shoulder_y_m=0.2',
'upper_body.arms.left.geometry.shoulder_z_m=0.34',
'upper_body.arms.left.geometry.upper_arm_m=0.26',
'upper_body.arms.left.geometry.forearm_m=0.24',
'upper_body.arms.left.mass.shoulder_pitch_kg=0.3',
'upper_body.arms.left.mass.shoulder_roll_kg=0.3',
'upper_body.arms.left.mass.upper_arm_kg=1.35',
'upper_body.arms.left.mass.forearm_kg=0.9',
'upper_body.arms.left.mass.wrist_pitch_kg=0.2',
'upper_body.arms.left.mass.hand_kg=0.35',
'upper_body.arms.left.drive.shoulder_pitch.stiffness=10000',
'upper_body.arms.left.drive.shoulder_pitch.damping=100',
'upper_body.arms.left.drive.shoulder_pitch.force_limit_nm=12',
'upper_body.arms.left.drive.shoulder_pitch.joint_friction=0.05',
'upper_body.arms.left.drive.shoulder_pitch.angular_damping=0.05',
'upper_body.arms.left.drive.shoulder_pitch.sign=1',
'upper_body.arms.left.drive.shoulder_roll.stiffness=10000',
'upper_body.arms.left.drive.shoulder_roll.damping=100',
'upper_body.arms.left.drive.shoulder_roll.force_limit_nm=12',
'upper_body.arms.left.drive.shoulder_roll.joint_friction=0.05',
'upper_body.arms.left.drive.shoulder_roll.angular_damping=0.05',
'upper_body.arms.left.drive.shoulder_roll.sign=1',
'upper_body.arms.left.drive.shoulder_yaw.stiffness=10000',
'upper_body.arms.left.drive.shoulder_yaw.damping=100',
'upper_body.arms.left.drive.shoulder_yaw.force_limit_nm=8',
'upper_body.arms.left.drive.shoulder_yaw.joint_friction=0.05',
'upper_body.arms.left.drive.shoulder_yaw.angular_damping=0.05',
'upper_body.arms.left.drive.shoulder_yaw.sign=1',
'upper_body.arms.left.drive.elbow_pitch.stiffness=10000',
'upper_body.arms.left.drive.elbow_pitch.damping=100',
'upper_body.arms.left.drive.elbow_pitch.force_limit_nm=10',
'upper_body.arms.left.drive.elbow_pitch.joint_friction=0.05',
'upper_body.arms.left.drive.elbow_pitch.angular_damping=0.05',
'upper_body.arms.left.drive.elbow_pitch.sign=1',
'upper_body.arms.left.drive.wrist_pitch.stiffness=10000',
'upper_body.arms.left.drive.wrist_pitch.damping=100',
'upper_body.arms.left.drive.wrist_pitch.force_limit_nm=4',
'upper_body.arms.left.drive.wrist_pitch.joint_friction=0.05',
'upper_body.arms.left.drive.wrist_pitch.angular_damping=0.05',
'upper_body.arms.left.drive.wrist_pitch.sign=1',
'upper_body.arms.left.drive.wrist_roll.stiffness=10000',
'upper_body.arms.left.drive.wrist_roll.damping=100',
'upper_body.arms.left.drive.wrist_roll.force_limit_nm=3',
'upper_body.arms.left.drive.wrist_roll.joint_friction=0.05',
'upper_body.arms.left.drive.wrist_roll.angular_damping=0.05',
'upper_body.arms.left.drive.wrist_roll.sign=1',
'upper_body.arms.left.servo.goal_speed=4',
'upper_body.arms.left.servo.goal_acc=40',
'upper_body.arms.right.geometry.shoulder_y_m=-0.2',
'upper_body.arms.right.geometry.shoulder_z_m=0.34',
'upper_body.arms.right.geometry.upper_arm_m=0.26',
'upper_body.arms.right.geometry.forearm_m=0.24',
'upper_body.arms.right.mass.shoulder_pitch_kg=0.3',
'upper_body.arms.right.mass.shoulder_roll_kg=0.3',
'upper_body.arms.right.mass.upper_arm_kg=1.3',
'upper_body.arms.right.mass.forearm_kg=0.9',
'upper_body.arms.right.mass.wrist_pitch_kg=0.2',
'upper_body.arms.right.mass.hand_kg=0.35',
'upper_body.arms.right.drive.shoulder_pitch.stiffness=10000',
'upper_body.arms.right.drive.shoulder_pitch.damping=100',
'upper_body.arms.right.drive.shoulder_pitch.force_limit_nm=12',
'upper_body.arms.right.drive.shoulder_pitch.joint_friction=0.05',
'upper_body.arms.right.drive.shoulder_pitch.angular_damping=0.05',
'upper_body.arms.right.drive.shoulder_pitch.sign=1',
'upper_body.arms.right.drive.shoulder_roll.stiffness=10000',
'upper_body.arms.right.drive.shoulder_roll.damping=100',
'upper_body.arms.right.drive.shoulder_roll.force_limit_nm=12',
'upper_body.arms.right.drive.shoulder_roll.joint_friction=0.05',
'upper_body.arms.right.drive.shoulder_roll.angular_damping=0.05',
'upper_body.arms.right.drive.shoulder_roll.sign=1',
'upper_body.arms.right.drive.shoulder_yaw.stiffness=10000',
'upper_body.arms.right.drive.shoulder_yaw.damping=100',
'upper_body.arms.right.drive.shoulder_yaw.force_limit_nm=8',
'upper_body.arms.right.drive.shoulder_yaw.joint_friction=0.05',
'upper_body.arms.right.drive.shoulder_yaw.angular_damping=0.05',
'upper_body.arms.right.drive.shoulder_yaw.sign=1',
'upper_body.arms.right.drive.elbow_pitch.stiffness=10000',
'upper_body.arms.right.drive.elbow_pitch.damping=100',
'upper_body.arms.right.drive.elbow_pitch.force_limit_nm=10',
'upper_body.arms.right.drive.elbow_pitch.joint_friction=0.05',
'upper_body.arms.right.drive.elbow_pitch.angular_damping=0.05',
'upper_body.arms.right.drive.elbow_pitch.sign=1',
'upper_body.arms.right.drive.wrist_pitch.stiffness=10000',
'upper_body.arms.right.drive.wrist_pitch.damping=100',
'upper_body.arms.right.drive.wrist_pitch.force_limit_nm=4',
'upper_body.arms.right.drive.wrist_pitch.joint_friction=0.05',
'upper_body.arms.right.drive.wrist_pitch.angular_damping=0.05',
'upper_body.arms.right.drive.wrist_pitch.sign=1',
'upper_body.arms.right.drive.wrist_roll.stiffness=10000',
'upper_body.arms.right.drive.wrist_roll.damping=100',
'upper_body.arms.right.drive.wrist_roll.force_limit_nm=3',
'upper_body.arms.right.drive.wrist_roll.joint_friction=0.05',
'upper_body.arms.right.drive.wrist_roll.angular_damping=0.05',
'upper_body.arms.right.drive.wrist_roll.sign=1',
'upper_body.arms.right.servo.goal_speed=4',
'upper_body.arms.right.servo.goal_acc=40',
'upper_body.head.mass.neck_kg=0.3',
'upper_body.head.mass.head_kg=2.4',
'upper_body.head.drive.neck_yaw.stiffness=10000',
'upper_body.head.drive.neck_yaw.damping=100',
'upper_body.head.drive.neck_yaw.force_limit_nm=3',
'upper_body.head.drive.neck_yaw.joint_friction=0.05',
'upper_body.head.drive.neck_yaw.angular_damping=0.05',
'upper_body.head.drive.neck_yaw.sign=1',
'upper_body.head.drive.neck_pitch.stiffness=10000',
'upper_body.head.drive.neck_pitch.damping=100',
'upper_body.head.drive.neck_pitch.force_limit_nm=3',
'upper_body.head.drive.neck_pitch.joint_friction=0.05',
'upper_body.head.drive.neck_pitch.angular_damping=0.05',
'upper_body.head.drive.neck_pitch.sign=1',
'upper_body.head.servo.goal_speed=3',
'upper_body.head.servo.goal_acc=25',
'imu.mount.forward_m=0.01',
'imu.mount.side_m=0',
'imu.mount.up_m=0',
]
EXPECTED_UNIT_HASH = '601c33ea1d0a'


def _type_default_path():
    for parent in Path(__file__).resolve().parents:
        cand = parent / 'profiles' / 'humanoid' / 'default.yaml'
        if cand.is_file():
            return cand
    raise AssertionError('profiles/humanoid/default.yaml が見つかりません')


def _urdf_path():
    for parent in Path(__file__).resolve().parents:
        cand = (parent / 'ros2_ws' / 'src' / 'humanoid_description'
                / 'urdf' / 'humanoid.urdf')
        if cand.is_file():
            return cand
    raise AssertionError('humanoid_description の URDF が見つかりません')


def _unit_root(tmp_path):
    path = tmp_path / 'unit.yaml'
    path.write_text(UNIT_YAML, encoding='utf-8')
    return profile.load_file(path)


def _root_from_text(tmp_path, text):
    path = tmp_path / 'p.yaml'
    path.write_text(text, encoding='utf-8')
    return profile.load_file(path)


def test_no_files_resolves_to_code_defaults():
    resolved, warnings = profile.resolve()
    assert warnings == []
    assert resolved['profile.unit'] == 'default'
    assert profile.canonical_dump(resolved) == EXPECTED_DEFAULT_DUMP
    assert profile.profile_hash(resolved) == EXPECTED_DEFAULT_HASH


def test_type_default_file_matches_code_defaults():
    resolved, warnings = profile.resolve(profile.load_file(_type_default_path()))
    assert warnings == []
    assert resolved == profile.DEFAULTS
    assert profile.canonical_dump(resolved) == EXPECTED_DEFAULT_DUMP
    assert profile.profile_hash(resolved) == EXPECTED_DEFAULT_HASH


def test_unit_profile_overrides_only_specified_keys(tmp_path):
    resolved, warnings = profile.resolve(profile.load_file(_type_default_path()),
                                         _unit_root(tmp_path))
    assert warnings == []
    assert resolved['profile.unit'] == 'unit-reconcile'
    assert resolved['body.mass_kg'] == pytest.approx(4.2)
    assert resolved['legs.left.drive.hip_pitch.stiffness'] == pytest.approx(9000.0)
    assert resolved['legs.left.servo.goal_speed'] == pytest.approx(2.8)
    assert resolved['legs.right.geometry.shank_m'] == pytest.approx(0.285)
    assert resolved['legs.right.mass.thigh_kg'] == pytest.approx(2.5)
    assert (resolved['upper_body.waist.drive.waist_pitch.force_limit_nm']
            == pytest.approx(28.0))
    assert (resolved['upper_body.arms.left.mass.upper_arm_kg']
            == pytest.approx(1.35))
    assert resolved['upper_body.head.servo.goal_acc'] == pytest.approx(25.0)
    assert resolved['imu.mount.forward_m'] == pytest.approx(0.01)
    # 書いていない量は下の層（型式既定＝コード既定）のまま
    assert resolved['legs.right.drive.hip_pitch.stiffness'] == pytest.approx(10000.0)
    assert resolved['legs.left.geometry.shank_m'] == pytest.approx(0.28)
    assert resolved['upper_body.arms.right.mass.upper_arm_kg'] == pytest.approx(1.3)
    assert profile.canonical_dump(resolved) == EXPECTED_UNIT_DUMP
    assert profile.profile_hash(resolved) == EXPECTED_UNIT_HASH


def test_mass_distribution_matches_urdf_inertial():
    # 質量は URDF の inertial が正で、プロファイル側はその写し（補足 §3）。
    # リンク単位の対応と合計の一致で、写しのずれを検出できるようにする。
    root = ET.parse(_urdf_path()).getroot()
    urdf_mass = {}
    for link in root.iter('link'):
        mass = link.find('inertial/mass')
        if mass is not None:
            urdf_mass[link.get('name')] = float(mass.get('value'))
    resolved, _ = profile.resolve(profile.load_file(_type_default_path()))
    pairs = {'base_link': 'body.mass_kg'}
    for side in ('left', 'right'):
        pairs[f'{side}_hip_yaw_link'] = f'legs.{side}.mass.hip_yaw_kg'
        pairs[f'{side}_hip_roll_link'] = f'legs.{side}.mass.hip_roll_kg'
        pairs[f'{side}_thigh_link'] = f'legs.{side}.mass.thigh_kg'
        pairs[f'{side}_shank_link'] = f'legs.{side}.mass.shank_kg'
        pairs[f'{side}_ankle_pitch_link'] = f'legs.{side}.mass.ankle_pitch_kg'
        pairs[f'{side}_foot_link'] = f'legs.{side}.mass.foot_kg'
        pairs[f'{side}_shoulder_pitch_link'] = \
            f'upper_body.arms.{side}.mass.shoulder_pitch_kg'
        pairs[f'{side}_shoulder_roll_link'] = \
            f'upper_body.arms.{side}.mass.shoulder_roll_kg'
        pairs[f'{side}_upper_arm_link'] = f'upper_body.arms.{side}.mass.upper_arm_kg'
        pairs[f'{side}_forearm_link'] = f'upper_body.arms.{side}.mass.forearm_kg'
        pairs[f'{side}_wrist_pitch_link'] = \
            f'upper_body.arms.{side}.mass.wrist_pitch_kg'
        pairs[f'{side}_hand_link'] = f'upper_body.arms.{side}.mass.hand_kg'
    pairs['waist_yaw_link'] = 'upper_body.waist.mass.waist_yaw_kg'
    pairs['torso_link'] = 'upper_body.waist.mass.torso_kg'
    pairs['neck_link'] = 'upper_body.head.mass.neck_kg'
    pairs['head_link'] = 'upper_body.head.mass.head_kg'
    assert set(pairs) == set(urdf_mass)
    for link_name, key in pairs.items():
        assert resolved[key] == pytest.approx(urdf_mass[link_name]), link_name
    profile_total = sum(float(resolved[key]) for key in pairs.values())
    assert profile_total == pytest.approx(sum(urdf_mass.values()))


def test_rejects_robot_mismatch(tmp_path):
    root = _root_from_text(tmp_path, UNIT_YAML.replace('robot: humanoid', 'robot: so101'))
    with pytest.raises(ProfileError, match='profile.robot'):
        profile.resolve(None, root)


def test_rejects_unsupported_schema_version(tmp_path):
    root = _root_from_text(tmp_path, UNIT_YAML.replace('schema_version: 1', 'schema_version: 2'))
    with pytest.raises(ProfileError, match='schema_version'):
        profile.resolve(None, root)


def test_rejects_missing_profile_section(tmp_path):
    root = _root_from_text(tmp_path, '/**:\n  ros__parameters:\n    body:\n'
                                     '      mass_kg: 4.2\n')
    with pytest.raises(ProfileError, match='profile'):
        profile.resolve(None, root)


def test_rejects_layer_missing_unit(tmp_path):
    # profile 節は層ごとに robot / unit / schema_version の3つが必須（既存機種と同一）。
    root = _root_from_text(tmp_path, UNIT_YAML.replace('      unit: unit-reconcile\n', ''))
    with pytest.raises(ProfileError, match='profile.unit'):
        profile.resolve(None, root)


def test_rejects_layer_missing_schema_version(tmp_path):
    root = _root_from_text(tmp_path, UNIT_YAML.replace('      schema_version: 1\n', ''))
    with pytest.raises(ProfileError, match='profile.schema_version'):
        profile.resolve(None, root)


def test_rejects_nonpositive_mass(tmp_path):
    root = _root_from_text(tmp_path, UNIT_YAML.replace('mass_kg: 4.2', 'mass_kg: 0.0'))
    with pytest.raises(ProfileError, match='body.mass_kg'):
        profile.resolve(None, root)


def test_rejects_nonpositive_segment_mass(tmp_path):
    root = _root_from_text(
        tmp_path,
        UNIT_YAML.replace('          thigh_kg: 2.5\n',
                          '          thigh_kg: -0.1\n'))
    with pytest.raises(ProfileError, match='thigh_kg'):
        profile.resolve(None, root)


def test_rejects_invalid_drive_sign(tmp_path):
    root = _root_from_text(
        tmp_path,
        UNIT_YAML.replace('            stiffness: 9000.0\n',
                          '            stiffness: 9000.0\n            sign: 0\n'))
    with pytest.raises(ProfileError, match='sign'):
        profile.resolve(None, root)


def test_unknown_key_warns_and_is_ignored(tmp_path):
    root = _root_from_text(
        tmp_path,
        UNIT_YAML.replace('      mass_kg: 4.2\n',
                          '      mass_kg: 4.2\n      unknown_key: 1.0\n'))
    resolved, warnings = profile.resolve(None, root)
    assert any('unknown_key' in w for w in warnings)
    assert resolved['body.mass_kg'] == pytest.approx(4.2)
