"""4脚の実機（または mock）を、シミュレーションと同じトピックで動かすノード。

  購読 /joint_commands (sensor_msgs/JointState, position [rad])
  出力 /joint_states (position [rad], velocity [rad/s])

  ros2 run quadruped_hardware quadruped_driver --ros-args -p transport:=mock
  ros2 run quadruped_hardware quadruped_driver --ros-args -p transport:=real \
      -p real_enable:=true -p max_velocity_rad_s:=1.0 \
      -p calibration_file:=<較正済みの YAML>

終了コード: 0 正常、1 起動できない・続けられない（較正が未完了、real_enable が
ない、速度上限の明示がない、I/O 異常を検出した、など）。

transport:=real は骨格では起動条件の検査までで、ホストから PCA9685 への接続
形態が未定義のため接続自体は行わない（README 参照）。/joint_states の意味は
バスで違う: mock はモデルの真値、実機はドライバ内モデルによる推定になる
（MG90S は位置を読み戻せない。driver.py の冒頭参照）。
指令の header.stamp が command_timeout_s より古いものと、stamp の無い指令は
捨てる（鮮度を確かめられないため）。
/imu は骨格では出さない（実機の MPU-6050 と姿勢推定は歩容・姿勢推定ノード
側の範囲。設計メモ §4.2・§5.2）。
"""
import math
import os
import sys

import rclpy
from rclpy.exceptions import ParameterUninitializedException
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState

from quadruped_hardware import calibration, profile
from quadruped_hardware.driver import IoStallError, OutOfRangeError, QuadrupedDriver
from quadruped_hardware.mock import MockBus


MOCK_MAX_VELOCITY_RAD_S = 2.0   # mock だけの既定値。実機は明示しないと起動しない


def default_calibration():
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory('quadruped_hardware'),
                            'config', 'calibration_template.yaml')
    except Exception:   # colcon を通さないとき（ソースツリーから直接動かす）
        return os.path.join(os.path.dirname(os.path.abspath(__file__)), '..',
                            'config', 'calibration_template.yaml')


def build_bus(transport, joints, meta, params):
    """transport 名からバスを作る。実機は、較正済みで real_enable が true のときだけ進む。"""
    if transport == 'mock':
        return MockBus(joints,
                       tau_s=params['mock_tau_s'],
                       dead_time_s=params['mock_dead_time_s'])
    if transport == 'real':
        if not params['real_enable']:
            raise ValueError('real hardware needs real_enable:=true')
        if not meta['calibrated']:
            raise ValueError(
                "calibration file has 'calibrated: false'; calibrate first")
        if params['max_velocity_rad_s'] is None:   # 既定値で実機を動かさない（R-06(b)）
            raise ValueError('real hardware needs an explicit max_velocity_rad_s (rad/s)')
        raise ValueError(
            'quadruped real transport is not defined yet: the host-to-PCA9685 '
            'path is undecided, so this skeleton checks the startup '
            'conditions only (see quadruped_hardware README)')
    raise ValueError(f'transport must be mock or real, got {transport!r}')


class DriverNode(Node):

    def __init__(self, bus_factory=build_bus):
        super().__init__('quadruped_driver')
        self.declare_parameter('transport', 'mock')
        self.declare_parameter('calibration_file', default_calibration())
        self.declare_parameter('real_enable', False)
        self.declare_parameter('rate_hz', 50.0)
        # 未設定を区別する。mock だけ既定値 2.0
        self.declare_parameter('max_velocity_rad_s', Parameter.Type.DOUBLE)
        self.declare_parameter('command_timeout_s', 0.5)
        self.declare_parameter('commands_topic', '/joint_commands')
        self.declare_parameter('states_topic', '/joint_states')
        self.declare_parameter('mock_tau_s', 0.05)
        self.declare_parameter('mock_dead_time_s', 0.0)
        # 個体プロファイル（docs/sim2real/parameter_profiles.md §6・§7.1）: schema の
        # キーをドット名のパラメータとしてそのまま宣言する。コード既定値は型式既定
        # ファイル（profiles/quadruped/default.yaml）と同値。launch が型式既定と
        # 個体プロファイルを parameters=[...] の順で重ね、実行時上書きが最後に勝つ。
        for name, default in profile.DEFAULTS.items():
            self.declare_parameter(name, default)
        p = {k: self.get_parameter(k).value for k in (
            'transport', 'calibration_file', 'real_enable', 'rate_hz',
            'command_timeout_s', 'mock_tau_s', 'mock_dead_time_s')}
        try:
            p['max_velocity_rad_s'] = self.get_parameter('max_velocity_rad_s').value
        except ParameterUninitializedException:
            p['max_velocity_rad_s'] = None
        if not p['rate_hz'] > 0:
            raise ValueError('rate_hz must be > 0')
        resolved = {name: self.get_parameter(name).value
                    for name in profile.DEFAULTS}
        try:
            profile.check_identity(resolved)
            profile.validate_resolved(resolved)
        except profile.ProfileError as e:
            raise ValueError(str(e)) from e
        self.resolved_profile = resolved
        joints, meta = calibration.load(p['calibration_file'])
        if p['transport'] == 'mock':
            self.get_logger().info('transport: mock (no hardware)')
        bus = bus_factory(p['transport'], joints, meta, p)   # real は起動条件を検査してから拒否する
        if p['max_velocity_rad_s'] is None:
            p['max_velocity_rad_s'] = MOCK_MAX_VELOCITY_RAD_S
        self.driver = QuadrupedDriver(
            bus, joints, max_velocity_rad_s=p['max_velocity_rad_s'],
            command_timeout_s=p['command_timeout_s'],
            nominal_dt_s=1.0 / p['rate_hz'])
        try:
            self.driver.start()
        except Exception:
            self.driver.bus.close()
            raise
        self.names = [j.name for j in joints]
        self.pub = self.create_publisher(
            JointState, self.get_parameter('states_topic').value, 10)
        self.create_subscription(
            JointState, self.get_parameter('commands_topic').value,
            self._on_command, 10)
        self.warned_unknown = set()
        self.create_timer(1.0 / p['rate_hz'], self._tick)
        self.get_logger().info(
            f'driver ready: {len(joints)} joints, {p["rate_hz"]:.0f} Hz, '
            f'max {p["max_velocity_rad_s"]} rad/s, '
            f'state source: {bus.state_kind}')
        # 解決済みの有効値とプロファイルの識別情報を残す（§7.1。sim と実機で同じ
        # 個体プロファイルを使ったことを後から照合できるようにする）。較正 YAML とは
        # 対で管理するため（§6.3）、実際に使った calibration_file と状態の意味
        # （state_kind）も同じ行に残し、記録の meta と評価で区別できるようにする。
        self.get_logger().info(
            f'quadruped profile resolved: unit={resolved["profile.unit"]} '
            f'calibration_file={p["calibration_file"]} '
            f'state_kind={bus.state_kind} '
            f'hash={profile.profile_hash(resolved)}\n'
            + '\n'.join(profile.canonical_dump(resolved)))

    def _stamp_age_s(self, stamp):
        """指令の header.stamp の古さ（秒）。stamp が 0（未設定）なら inf を返す:
        鮮度を確かめられない指令は、期限より古いものとして捨てるため。"""
        t = stamp.sec + stamp.nanosec * 1e-9
        if t == 0.0:
            return math.inf
        return self.get_clock().now().nanoseconds * 1e-9 - t

    def _on_command(self, msg):
        age = self._stamp_age_s(msg.header.stamp)
        _, ignored = self.driver.command(
            list(msg.name), list(msg.position), stamp_age_s=age)
        if age > self.driver.command_timeout_s:
            self.get_logger().warn(
                f'discarded a command with a stale stamp (age {age:.2f} s, '
                f'limit {self.driver.command_timeout_s} s)',
                throttle_duration_sec=1.0)
            return
        for n in ignored:
            if n not in self.warned_unknown:
                self.warned_unknown.add(n)
                self.get_logger().warn(
                    f'ignored command for {n!r} '
                    '(unknown joint or non-finite value)')

    def _tick(self):
        state = self.driver.step()
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(self.names)
        msg.position = [state[n][0] for n in self.names]
        msg.velocity = [state[n][1] for n in self.names]
        self.pub.publish(msg)

    def shutdown(self):
        self.driver.shutdown()


def main(args=None):
    rclpy.init(args=args)
    node = None
    rc = 0
    try:
        node = DriverNode()
        rclpy.spin(node)
    except (IoStallError, OutOfRangeError, ValueError, OSError) as e:
        print(f'quadruped_driver: {e}', file=sys.stderr)
        rc = 1
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.shutdown()   # 出力を切る
            print('quadruped_driver: output off, bus closed', file=sys.stderr)
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return rc


if __name__ == '__main__':
    sys.exit(main())
