"""歩容ノード: /cmd_vel から歩容を生成し、/joint_commands を出す。

  購読 /cmd_vel (geometry_msgs/Twist)
  出力 /joint_commands (sensor_msgs/JointState, position [rad])

  ros2 run quadruped_gait quadruped_gait_node
  ros2 run quadruped_gait quadruped_gait_node --ros-args -p stride_mm:=30.0

歩容生成そのものは gait.py（mini-quadruped 参照実装の移植）が担い、この
ノードは /cmd_vel との対応づけと ROS の入出力だけを持つ:

  - linear.x の符号 -> direction（+ = 前進、- = 後退）。大きさは使わない
    （参照実装の歩容は stride と周期が固定で、速度の大きさを持たない）。
  - angular.z -> turn。turn_full_scale_rad_s [rad/s] で turn = +1 / -1 に
    なるよう線形に対応づけ、[-1, 1] でクランプする。ROS の angular.z > 0
    （左旋回）と参照実装の turn > 0（左旋回）の符号は一致する。
  - linear.x と angular.z がともに 0（または指令が cmd_timeout_s より
    古い）ときは静止: 全脚の足先を股の真下（中立姿勢）に置く。
  - 周期は rate_hz（既定 50 Hz、設計メモ §4.2）。位相は 1 周期を
    steps_per_cycle 刻みで進める。

関節角の約束は quadruped_description の URDF と同じ
（q_hip_pitch = -a1、q_knee = -a2。a1 / a2 は leg_ik の角度）。
サーボ角への変換と較正はドライバ側（quadruped_hardware）の範囲で、
このノードは関節角 [rad] だけを出す。

歩容パラメータの読み元は params.py（コード既定値 ← params_file の YAML
← ROS パラメータ）。置き場の決定（設計上の判断事項）までは参照実装の値を
そのまま使う。
"""
import math
import sys

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import JointState

from quadruped_gait import params as gait_params
from quadruped_gait.gait import GaitConfig, Leg, leg_joint_angles
from quadruped_gait.leg_ik import inverse_kinematics

JOINT_NAMES = ['fl_hip_pitch', 'fl_knee', 'fr_hip_pitch', 'fr_knee',
               'rl_hip_pitch', 'rl_knee', 'rr_hip_pitch', 'rr_knee']

_DEG_TO_RAD = math.pi / 180.0


def joint_positions_for_phase(cfg, phase):
    """位相に対する8関節の指令 [rad]（JOINT_NAMES の順、URDF の約束）。"""
    positions = []
    for j in range(4):
        a1_deg, a2_deg = leg_joint_angles(phase + cfg.phase_offset[j], cfg, Leg(j))
        positions.append(-a1_deg * _DEG_TO_RAD)
        positions.append(-a2_deg * _DEG_TO_RAD)
    return positions


def neutral_positions(cfg):
    """中立姿勢（全脚の足先が股の真下）の8関節の指令 [rad]。"""
    a1, a2 = inverse_kinematics(0.0, cfg.hip_height, cfg.geo, cfg.elbow_sign)
    positions = []
    for _ in range(4):
        positions.append(-a1)
        positions.append(-a2)
    return positions


class GaitNode(Node):

    def __init__(self):
        super().__init__('quadruped_gait')
        self.declare_parameter('params_file', '')
        self.declare_parameter('rate_hz', 50.0)
        self.declare_parameter('cmd_timeout_s', 0.5)
        self.declare_parameter('turn_full_scale_rad_s', 1.0)
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('commands_topic', '/joint_commands')

        # 歩容パラメータ: params_file があればその値を、無ければ参照実装の
        # 既定値を既定値として宣言し、ROS パラメータの上書きを受ける。
        values = gait_params.default_values()
        params_file = self.get_parameter('params_file').value
        if params_file:
            values = gait_params.values_from_config(
                gait_params.load_config_file(params_file))
        for key in gait_params.FIELDS:
            self.declare_parameter(key, values[key])
        resolved = {key: self.get_parameter(key).value
                    for key in gait_params.FIELDS}
        try:
            self.config = gait_params.config_from_values(resolved)
        except ValueError as e:
            raise ValueError(f'quadruped_gait: {e}') from e
        self._work = GaitConfig()   # direction / turn を毎周期差し替える作業用
        self._copy_static(self.config, self._work)

        rate_hz = self.get_parameter('rate_hz').value
        if not rate_hz > 0:
            raise ValueError('rate_hz must be > 0')
        self.cmd_timeout_s = float(self.get_parameter('cmd_timeout_s').value)
        self.turn_full_scale = float(self.get_parameter('turn_full_scale_rad_s').value)
        if not self.turn_full_scale > 0:
            raise ValueError('turn_full_scale_rad_s must be > 0')

        self._cmd = None            # (linear_x, angular_z)
        self._cmd_time = None       # 受信時刻（ROS クロック、秒）
        self._step = 0
        self.pub = self.create_publisher(
            JointState, self.get_parameter('commands_topic').value, 10)
        self.create_subscription(
            Twist, self.get_parameter('cmd_vel_topic').value, self._on_cmd_vel, 10)
        self.create_timer(1.0 / rate_hz, self._tick)
        self.get_logger().info(
            f'gait ready: {rate_hz:.0f} Hz, stride {self.config.stride:.0f} mm, '
            f'steps/cycle {self.config.steps_per_cycle}, '
            f'params_file={params_file or "(defaults)"}')

    @staticmethod
    def _copy_static(src, dst):
        dst.geo = src.geo
        dst.hip_height = src.hip_height
        dst.stride = src.stride
        dst.step_height = src.step_height
        dst.duty = src.duty
        dst.steps_per_cycle = src.steps_per_cycle
        dst.elbow_sign = src.elbow_sign
        dst.phase_offset = list(src.phase_offset)

    def _on_cmd_vel(self, msg):
        self._cmd = (float(msg.linear.x), float(msg.angular.z))
        self._cmd_time = self.get_clock().now().nanoseconds * 1e-9

    def _active_cmd(self):
        """有効な (linear_x, angular_z)。未受信・鮮度切れ・非有限は静止。"""
        if self._cmd is None or self._cmd_time is None:
            return (0.0, 0.0)
        now = self.get_clock().now().nanoseconds * 1e-9
        if now - self._cmd_time > self.cmd_timeout_s:
            return (0.0, 0.0)
        linear_x, angular_z = self._cmd
        if not (math.isfinite(linear_x) and math.isfinite(angular_z)):
            return (0.0, 0.0)
        return (linear_x, angular_z)

    def _tick(self):
        linear_x, angular_z = self._active_cmd()
        moving = (linear_x != 0.0 or angular_z != 0.0)
        try:
            if moving:
                self._work.direction = 1.0 if linear_x >= 0.0 else -1.0
                turn = angular_z / self.turn_full_scale
                self._work.turn = max(-1.0, min(1.0, turn))
                phase = self._step / self._work.steps_per_cycle
                positions = joint_positions_for_phase(self._work, phase)
            else:
                positions = neutral_positions(self.config)
        except ValueError as e:
            # 到達不能な足先目標（パラメータの差し替えで股高が脚長を超えた等）。
            # 指令を出さず、位相も進めない。
            self.get_logger().error(
                f'gait target unreachable with current parameters: {e}',
                throttle_duration_sec=1.0)
            return
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(JOINT_NAMES)
        msg.position = positions
        self.pub.publish(msg)
        if moving:
            self._step = (self._step + 1) % self._work.steps_per_cycle


def main(args=None):
    rclpy.init(args=args)
    node = None
    rc = 0
    try:
        node = GaitNode()
        rclpy.spin(node)
    except (ValueError, OSError) as e:
        print(f'quadruped_gait_node: {e}', file=sys.stderr)
        rc = 1
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return rc


if __name__ == '__main__':
    sys.exit(main())
