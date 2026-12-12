"""姿勢推定ノード: /imu から pitch / roll を推定し、/posture へ出す。

  購読 /imu (sensor_msgs/Imu、SensorDataQoS)
  出力 /posture (geometry_msgs/Vector3Stamped、x = roll・y = pitch [rad])

  ros2 run quadruped_gait quadruped_posture_node

推定そのものは posture.py（mini-quadruped 参照実装の相補フィルタの移植）
が担い、このノードは単位と時刻の対応づけだけを持つ:

  - 加速度は [m/s^2] から [g] へ（gravity_m_s2 で割る）。
  - ジャイロは [rad/s] から [deg/s] へ。参照実装の約束どおり
    pitch 率 = +gy、roll 率 = +gx（センサ軸が胴体軸に一致する前提。
    quadruped_description の imu_link は base_link と同軸）。
  - dt は /imu の header.stamp の差分。stamp が無い・単調でない・
    1 秒を超える場合は nominal_dt_s（既定 0.02 s = 50 Hz、参照実装の
    更新周期）を使う。
  - 出力の符号は参照実装の定義（pitch > 0 で機首下げ、roll > 0 で
    左側が上）のままで、ROS の RPY（x = roll、y = pitch）の並びと
    一致する。yaw は推定しないため 0。

推定値 [deg] は実機の姿勢ログ（`P <pitch_deg> R <roll_deg>`、
mini-quadruped の posture_log_stats.py が読む形式）の pitch / roll と
同じ量になる。
"""
import math
import sys

import rclpy
from geometry_msgs.msg import Vector3Stamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu

from quadruped_gait.posture import ComplementaryFilter

_RAD_TO_DEG = 180.0 / math.pi
_DEG_TO_RAD = math.pi / 180.0


class PostureNode(Node):

    def __init__(self):
        super().__init__('quadruped_posture')
        self.declare_parameter('imu_topic', '/imu')
        self.declare_parameter('posture_topic', '/posture')
        self.declare_parameter('alpha', 0.98)
        self.declare_parameter('nominal_dt_s', 0.02)
        self.declare_parameter('gravity_m_s2', 9.80665)
        self.nominal_dt_s = float(self.get_parameter('nominal_dt_s').value)
        if not self.nominal_dt_s > 0:
            raise ValueError('nominal_dt_s must be > 0')
        self.gravity = float(self.get_parameter('gravity_m_s2').value)
        if not self.gravity > 0:
            raise ValueError('gravity_m_s2 must be > 0')
        self.filter = ComplementaryFilter(float(self.get_parameter('alpha').value))
        self._last_stamp_s = None
        self.pub = self.create_publisher(
            Vector3Stamped, self.get_parameter('posture_topic').value, 10)
        self.create_subscription(
            Imu, self.get_parameter('imu_topic').value, self._on_imu,
            qos_profile_sensor_data)
        self.get_logger().info(
            f'posture ready: alpha {self.get_parameter("alpha").value}, '
            f'nominal dt {self.nominal_dt_s} s')

    def _dt_s(self, stamp):
        t = stamp.sec + stamp.nanosec * 1e-9
        if t == 0.0:
            return self.nominal_dt_s   # stamp 未設定: 名目周期で進める
        last = self._last_stamp_s
        self._last_stamp_s = t
        if last is None:
            return self.nominal_dt_s
        dt = t - last
        if dt <= 0.0 or dt > 1.0:
            return self.nominal_dt_s
        return dt

    def _on_imu(self, msg):
        dt = self._dt_s(msg.header.stamp)
        a = msg.linear_acceleration
        w = msg.angular_velocity
        self.filter.update(a.x / self.gravity, a.y / self.gravity,
                           a.z / self.gravity,
                           w.y * _RAD_TO_DEG, w.x * _RAD_TO_DEG, dt)
        out = Vector3Stamped()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = msg.header.frame_id or 'base_link'
        out.vector.x = self.filter.roll_deg() * _DEG_TO_RAD
        out.vector.y = self.filter.pitch_deg() * _DEG_TO_RAD
        out.vector.z = 0.0
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = None
    rc = 0
    try:
        node = PostureNode()
        rclpy.spin(node)
    except (ValueError, OSError) as e:
        print(f'quadruped_posture_node: {e}', file=sys.stderr)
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
