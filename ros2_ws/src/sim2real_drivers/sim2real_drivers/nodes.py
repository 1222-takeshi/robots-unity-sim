"""2 輪車両・倒立二輪の driver node（rclpy）。ROS に依存するのはこのファイルだけ。

  ros2 run sim2real_drivers diffdrive_driver --ros-args -p transport:=mock
  ros2 run sim2real_drivers pendulum_driver  --ros-args -p transport:=mock

公開する QoS は全トピック reliable・volatile・depth 10（design.md 4 節）。
終了コード: 0 正常、1 起動できない（real の設定不足、real のプロトコル未定義）。
"""
import math
import sys

import rclpy
from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Imu, JointState, LaserScan
from std_msgs.msg import Float64MultiArray
from tf2_msgs.msg import TFMessage

from sim2real_drivers import profile
from sim2real_drivers.diffdrive import DiffDriveCore, MockWheelBus
from sim2real_drivers.pendulum import MockPendulumBus, PendulumCore
from sim2real_drivers.safety import ConfigError

PUBLIC_QOS = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE,
                        history=HistoryPolicy.KEEP_LAST, depth=10)


def _quat_yaw(yaw):
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def _quat_pitch(pitch):
    return 0.0, math.sin(pitch / 2.0), 0.0, math.cos(pitch / 2.0)


def _tf(stamp, parent, child, x, y, quat):
    t = TransformStamped()
    t.header.stamp, t.header.frame_id, t.child_frame_id = stamp, parent, child
    t.transform.translation.x, t.transform.translation.y = x, y
    q = t.transform.rotation
    q.x, q.y, q.z, q.w = quat
    return t


class _DriverBase(Node):

    def _common_params(self, rate, tau, dead):
        self.declare_parameter('transport', 'mock')
        self.declare_parameter('real_enable', False)
        self.declare_parameter('calibrated', False)
        self.declare_parameter('rate_hz', rate)
        self.declare_parameter('mock_tau_s', tau)
        self.declare_parameter('mock_dead_s', dead)
        self.declare_parameter('mock_noise', 0.0)
        self.declare_parameter('command_timeout_s', -1.0)   # 負なら機種の既定
        if self.get_parameter('transport').value not in ('mock', 'serial'):
            raise ConfigError("transport must be mock or serial")

    def _now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9


class DiffDriveNode(_DriverBase):

    def __init__(self):
        super().__init__('diffdrive_driver')
        self._common_params(50.0, 0.1, 0.05)
        # 個体プロファイル（docs/sim2real/parameter_profiles.md §7.1）: schema のキーを
        # ドット名のパラメータとしてそのまま宣言する。コード既定値は型式既定ファイル
        # （profiles/diffdrive/default.yaml）と同値で、幾何は実測値。launch が型式既定と
        # 個体プロファイルを parameters=[...] の順で重ね、実行時上書きが最後に勝つ。
        for name, default in profile.DEFAULTS.items():
            self.declare_parameter(name, default)
        self.declare_parameter('max_linear', 0.5)
        self.declare_parameter('max_angular', 3.0)
        g = self.get_parameter
        resolved = {name: g(name).value for name in profile.DEFAULTS}
        try:
            profile.check_identity(resolved)
            profile.validate_resolved(resolved)
        except profile.ProfileError as e:
            raise ConfigError(str(e)) from e
        self.resolved_profile = resolved
        wheel_radius, track = profile.geometry_of(resolved)
        real = g('transport').value == 'serial'
        timeout = g('command_timeout_s').value
        kw = {} if timeout < 0 else {'timeout_s': timeout}
        bus = MockWheelBus(g('mock_tau_s').value, g('mock_dead_s').value, g('mock_noise').value)
        self.core = DiffDriveCore(bus, wheel_radius, track, max_linear=g('max_linear').value,
                                  max_angular=g('max_angular').value, real=real, real_enable=g('real_enable').value,
                                  calibrated=g('calibrated').value, **kw)
        self.t0 = self._now_s()
        self.odom = self.create_publisher(Odometry, '/odom', PUBLIC_QOS)
        self.joints = self.create_publisher(JointState, '/joint_states', PUBLIC_QOS)
        self.imu = self.create_publisher(Imu, '/imu', PUBLIC_QOS)
        self.scan = self.create_publisher(LaserScan, '/scan', PUBLIC_QOS)
        self.tf = self.create_publisher(TFMessage, '/tf', PUBLIC_QOS)
        self.create_subscription(Twist, '/cmd_vel', self._on_cmd, 10)
        self.create_timer(1.0 / g('rate_hz').value, self._tick)
        self.create_timer(0.1, self._scan)   # 機器の周期（仮: 10 Hz）
        # 解決済みの有効値とプロファイルの識別情報を残す（§7.1。sim と実機で同じ
        # 個体プロファイルを使ったことを後から照合できるようにする）
        self.get_logger().info(
            f'diffdrive profile resolved: unit={resolved["profile.unit"]} '
            f'hash={profile.profile_hash(resolved)}\n'
            + '\n'.join(profile.canonical_dump(resolved)))
        self.get_logger().info('diffdrive_driver ready (mock)')

    def _on_cmd(self, msg):
        _, ignored, _ = self.core.command(['linear_x', 'angular_z'], [msg.linear.x, msg.angular.z])
        if ignored:
            self.get_logger().warn('ignored non-finite cmd_vel', throttle_duration_sec=1.0)

    def _tick(self):
        s = self.core.tick(self._now_s() - self.t0)
        stamp = self.get_clock().now().to_msg()
        o = Odometry()
        o.header.stamp, o.header.frame_id, o.child_frame_id = stamp, 'odom', 'base_link'
        o.pose.pose.position.x, o.pose.pose.position.y = s['x'], s['y']
        q = o.pose.pose.orientation
        q.x, q.y, q.z, q.w = _quat_yaw(s['yaw'])
        o.twist.twist.linear.x, o.twist.twist.angular.z = s['vx'], s['wz']
        self.odom.publish(o)
        j = JointState()
        j.header.stamp = stamp
        j.name = ['left_wheel_joint', 'right_wheel_joint']
        j.position = [s['wl_pos'], s['wr_pos']]
        j.velocity = [s['wl_vel'], s['wr_vel']]
        self.joints.publish(j)
        m = Imu()
        m.header.stamp, m.header.frame_id = stamp, 'imu_link'
        m.orientation.w = 1.0
        m.angular_velocity.z = s['wz']
        m.linear_acceleration.z = 9.80665
        self.imu.publish(m)
        self.tf.publish(TFMessage(transforms=[_tf(stamp, 'odom', 'base_link', s['x'], s['y'], _quat_yaw(s['yaw']))]))

    def _scan(self):
        m = LaserScan()
        m.header.stamp, m.header.frame_id = self.get_clock().now().to_msg(), 'laser_frame'
        m.angle_min, m.angle_max, m.angle_increment = -math.pi, math.pi, 2 * math.pi / 360
        m.range_min, m.range_max = 0.1, 10.0
        m.ranges = [5.0] * 360   # mock の合成値: 全方向 5 m
        self.scan.publish(m)


class PendulumNode(_DriverBase):

    def __init__(self):
        super().__init__('pendulum_driver')
        self._common_params(100.0, 0.02, 0.01)
        self.declare_parameter('max_effort', 1.0)
        self.declare_parameter('initial_pitch', 0.0)
        g = self.get_parameter
        real = g('transport').value == 'serial'
        timeout = g('command_timeout_s').value
        kw = {} if timeout < 0 else {'timeout_s': timeout}
        bus = MockPendulumBus(g('mock_tau_s').value, g('mock_dead_s').value,
                              noise_std=g('mock_noise').value, initial_pitch=g('initial_pitch').value)
        self.core = PendulumCore(bus, max_effort=g('max_effort').value, real=real, calibrated=g('calibrated').value, **kw)
        self.t0 = self._now_s()
        self.imu = self.create_publisher(Imu, '/imu', PUBLIC_QOS)
        self.joints = self.create_publisher(JointState, '/joint_states', PUBLIC_QOS)
        self.tf = self.create_publisher(TFMessage, '/tf', PUBLIC_QOS)
        self.create_subscription(Float64MultiArray, '/left_wheel_effort_controller/commands', lambda m: self._on_cmd('left', m), 10)
        self.create_subscription(Float64MultiArray, '/right_wheel_effort_controller/commands', lambda m: self._on_cmd('right', m), 10)
        self.create_timer(1.0 / g('rate_hz').value, self._tick)
        self.get_logger().info('pendulum_driver ready (mock)')

    def _on_cmd(self, key, msg):
        if not msg.data:
            return
        _, ignored, _ = self.core.command([key], [msg.data[0]])
        if ignored:
            self.get_logger().warn('ignored non-finite effort', throttle_duration_sec=1.0)

    def _tick(self):
        s = self.core.tick(self._now_s() - self.t0)
        stamp = self.get_clock().now().to_msg()
        m = Imu()
        m.header.stamp, m.header.frame_id = stamp, 'imu_link'
        q = m.orientation
        q.x, q.y, q.z, q.w = _quat_pitch(s['pitch'])
        m.angular_velocity.y = s['rate']
        m.linear_acceleration.x, m.linear_acceleration.z = s['ax'], s['az']
        self.imu.publish(m)
        j = JointState()
        j.header.stamp = stamp
        j.name = ['left_wheel_joint', 'right_wheel_joint']
        j.position = [s['wl_pos'], s['wr_pos']]
        j.velocity = [s['wl'], s['wr']]
        j.effort = [s['el'], s['er']]
        self.joints.publish(j)
        self.tf.publish(TFMessage(transforms=[_tf(stamp, 'base_footprint', 'base_link', 0.0, 0.0, _quat_pitch(s['pitch']))]))


def _run(cls, args=None):
    rclpy.init(args=args)
    node, rc = None, 0
    try:
        node = cls()
        rclpy.spin(node)
    except (ConfigError, ValueError) as e:
        print(f'{cls.__name__}: {e}', file=sys.stderr)
        rc = 1
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return rc


def diffdrive_main(args=None):
    return _run(DiffDriveNode, args)


def pendulum_main(args=None):
    return _run(PendulumNode, args)
