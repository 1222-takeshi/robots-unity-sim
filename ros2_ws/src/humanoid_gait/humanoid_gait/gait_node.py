"""歩容ノード: /cmd_vel から歩容を生成し、/joint_commands を出す（骨格）。

  購読 /cmd_vel (geometry_msgs/Twist)
  出力 /joint_commands (sensor_msgs/JointState, position [rad])

  ros2 run humanoid_gait humanoid_gait_node
  ros2 run humanoid_gait humanoid_gait_node --ros-args -p steps_per_cycle:=80

歩容生成そのものは gait.py の差し込み点が担い、このノードは /cmd_vel と
の対応づけと ROS の入出力だけを持つ:

  - /cmd_vel は 4脚・車両と共通の移動の入口。linear.x と angular.z の
    少なくとも一方が 0 でない（かつ鮮度内・有限）ときを「移動指令あり」
    とし、位相を進めながら gait.joint_positions_for_phase() の指令を出す。
    大きさ・符号と歩容（歩幅・速度・旋回）の対応づけは生成アルゴリズム
    側の論点で、骨格では持たない。
  - 指令がない・鮮度切れ（cmd_timeout_s 超過）・非有限のときは安全状態
    （gait.safe_state_positions()。内容は差し替え点で、判断事項のため
    未決定。骨格では中立姿勢）を出し、位相は進めない。
  - 周期は rate_hz（既定 50 Hz、土台設計 §4.2 の sim 側の初期案）。
    位相は 1 周期を steps_per_cycle 刻みで進める。

出力は両脚の12関節のみ（gait.JOINT_NAMES、humanoid_description の URDF
の並び）。上半身（腰・腕・頭）は歩容生成の範囲外で、このノードは指令を
出さない。関節角は URDF の約束どおり [rad] で、サーボ角への変換と較正は
ドライバ側（humanoid_hardware）の範囲とする。

歩容パラメータの読み元は params.py（コード既定値 ← params_file の YAML
← ROS パラメータ）。置き場の決定（設計上の判断事項）まではコード既定値を
そのまま使う。
"""
import math
import sys

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import JointState

from humanoid_gait import params as gait_params
from humanoid_gait.gait import (JOINT_NAMES, joint_positions_for_phase,
                                safe_state_positions)


class GaitNode(Node):

    def __init__(self):
        super().__init__('humanoid_gait')
        self.declare_parameter('params_file', '')
        self.declare_parameter('rate_hz', 50.0)
        self.declare_parameter('cmd_timeout_s', 0.5)
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('commands_topic', '/joint_commands')

        # 歩容パラメータ: params_file があればその値を、無ければコード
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
            raise ValueError(f'humanoid_gait: {e}') from e

        rate_hz = self.get_parameter('rate_hz').value
        if not rate_hz > 0:
            raise ValueError('rate_hz must be > 0')
        self.cmd_timeout_s = float(self.get_parameter('cmd_timeout_s').value)

        self._cmd = None            # (linear_x, angular_z)
        self._cmd_time = None       # 受信時刻（ROS クロック、秒）
        self._step = 0
        self.pub = self.create_publisher(
            JointState, self.get_parameter('commands_topic').value, 10)
        self.create_subscription(
            Twist, self.get_parameter('cmd_vel_topic').value, self._on_cmd_vel, 10)
        self.create_timer(1.0 / rate_hz, self._tick)
        self.get_logger().info(
            f'gait skeleton ready: {rate_hz:.0f} Hz, '
            f'steps/cycle {self.config.steps_per_cycle}, '
            f'params_file={params_file or "(defaults)"}')

    def _on_cmd_vel(self, msg):
        self._cmd = (float(msg.linear.x), float(msg.angular.z))
        self._cmd_time = self.get_clock().now().nanoseconds * 1e-9

    def _active_cmd(self):
        """有効な (linear_x, angular_z)。未受信・鮮度切れ・非有限は None。"""
        if self._cmd is None or self._cmd_time is None:
            return None
        now = self.get_clock().now().nanoseconds * 1e-9
        if now - self._cmd_time > self.cmd_timeout_s:
            return None
        linear_x, angular_z = self._cmd
        if not (math.isfinite(linear_x) and math.isfinite(angular_z)):
            return None
        return (linear_x, angular_z)

    def _tick(self):
        cmd = self._active_cmd()
        moving = cmd is not None and (cmd[0] != 0.0 or cmd[1] != 0.0)
        if moving:
            phase = self._step / self.config.steps_per_cycle
            positions = joint_positions_for_phase(self.config, phase)
        else:
            # 安全状態（内容は差し替え点。gait.safe_state_positions 参照）。
            positions = safe_state_positions(self.config)
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(JOINT_NAMES)
        msg.position = positions
        self.pub.publish(msg)
        if moving:
            self._step = (self._step + 1) % self.config.steps_per_cycle


def main(args=None):
    rclpy.init(args=args)
    node = None
    rc = 0
    try:
        node = GaitNode()
        rclpy.spin(node)
    except (ValueError, OSError) as e:
        print(f'humanoid_gait_node: {e}', file=sys.stderr)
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
