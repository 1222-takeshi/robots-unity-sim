"""SO-101 の実機（または mock）を、シミュレーションと同じトピックで動かすノード。

  購読 /joint_commands (sensor_msgs/JointState, position [rad])
  出力 /joint_states (position [rad], velocity [rad/s])

  ros2 run so101_hardware so101_driver --ros-args -p transport:=mock
  ros2 run so101_hardware so101_driver --ros-args -p transport:=serial \
      -p port:=/dev/ttyACM0 -p real_enable:=true -p max_velocity_rad_s:=1.0 \
      -p calibration_file:=<較正済みの YAML>

終了コード: 0 正常、1 起動できない・続けられない（応答しない ID、較正が未完了、real_enable がない、ポートを開けない、
現在位置が較正の範囲外でトルクを入れられない、I/O の停止を検出した、停止期限の根拠文書がないなど）。
通信が途切れた関節は /joint_states から外す（残りの関節だけ配信する）。
I/O が周期の 2 倍を超えて止まったら（読み書きのハング、全サーボの無応答）、driver が IoStallError を出し、終了コード 1 で終わる。
指令の header.stamp が command_timeout_s より古いものと、stamp の無い指令は捨てる（鮮度を確かめられないため）。
"""
import math
import os
import sys

import rclpy
from rclpy.exceptions import ParameterUninitializedException
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState

from so101_hardware import calibration, profile
from so101_hardware.driver import (ArmDriver, IoStallError, MissingServoError,
                                    OutOfRangeError, check_velocity)
from so101_hardware.mock import MockTransport
from so101_hardware.sts3215 import STS3215Bus


MOCK_MAX_VELOCITY_RAD_S = 2.0   # mock だけの既定値。実機は明示しないと起動しない


def default_calibration():
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory('so101_hardware'),
                            'config', 'calibration_template.yaml')
    except Exception:   # colcon を通さないとき（ソースツリーから直接動かす）
        return os.path.join(os.path.dirname(os.path.abspath(__file__)), '..',
                            'config', 'calibration_template.yaml')


def default_stop_deadline_rationale():
    """停止期限の根拠文書の標準の置き場所（リポジトリの docs/so101/stop_deadline.md）を探す。

    パッケージの share・モジュールの置き場所・カレントディレクトリから上向きに探す。
    見つからなければ None。この文書が無ければ実機は起動しない（R-06(f)）。
    """
    starts = []
    try:
        from ament_index_python.packages import get_package_share_directory
        starts.append(get_package_share_directory('so101_hardware'))
    except Exception:   # colcon を通さないとき
        pass
    starts.append(os.path.dirname(os.path.abspath(__file__)))
    starts.append(os.getcwd())
    for start in starts:
        d = start
        for _ in range(10):
            cand = os.path.join(d, 'docs', 'so101', 'stop_deadline.md')
            if os.path.isfile(cand):
                return cand
            parent = os.path.dirname(d)
            if parent == d:
                break
            d = parent
    return None


def check_stop_deadline_rationale(params):
    """実機の前提: 停止期限の根拠文書があること（R-06(f)）。

    パラメータで場所を指定でき、未指定なら標準の置き場所を探す。
    文書が無い・空なら ValueError（理由に根拠文書の名前を出し、終了コード 1 になる）。
    """
    path = params['stop_deadline_rationale_file'] or default_stop_deadline_rationale()
    if path is None or not os.path.isfile(path) or os.path.getsize(path) == 0:
        raise ValueError(
            'real hardware needs the stop-deadline rationale document '
            '(docs/so101/stop_deadline.md, or '
            '-p stop_deadline_rationale_file:=<path>): '
            'a command timeout without a written rationale must not move '
            'the arm (R-06(f))')


def build_bus(transport, joints, meta, params):
    """transport 名からバスを作る。実機は、較正済みで real_enable が true のときだけ開く。"""
    if transport == 'mock':
        mock = MockTransport(
            ids=[j.servo_id for j in joints],
            start_ticks={j.servo_id: j.offset_ticks for j in joints},
            tau_s=params['mock_tau_s'], latency_s=params['mock_latency_s'],
            noise_ticks=params['mock_noise_ticks'],
            drop_prob=params['mock_drop_prob'],
            missing_ids=params['mock_missing_ids'])
        return STS3215Bus(mock,
                          goal_speed=params.get(
                              'goal_speed', profile.DEFAULTS['servo.goal_speed']),
                          goal_acc=params.get(
                              'goal_acc', profile.DEFAULTS['servo.goal_acc']))
    if transport == 'serial':
        if not params['real_enable']:
            raise ValueError('real hardware needs real_enable:=true')
        if not meta['calibrated']:
            raise ValueError(
                "calibration file has 'calibrated: false'; calibrate first "
                '(docs/so101/real_hardware.md)')
        if params['max_velocity_rad_s'] is None:   # 既定値で実機を動かさない（R-06(b)）
            raise ValueError('real hardware needs an explicit max_velocity_rad_s (rad/s)')
        check_stop_deadline_rationale(params)   # 根拠文書のない停止期限では動かさない（R-06(f))
        from so101_hardware.serial_transport import SerialTransport   # pyserial はここで初めて使う
        baud = params['baudrate'] if params['baudrate'] > 0 else meta['baudrate']
        return STS3215Bus(SerialTransport(params['port'], baud),
                          goal_speed=params.get(
                              'goal_speed', profile.DEFAULTS['servo.goal_speed']),
                          goal_acc=params.get(
                              'goal_acc', profile.DEFAULTS['servo.goal_acc']))
    raise ValueError(f'transport must be mock or serial, got {transport!r}')


class DriverNode(Node):

    def __init__(self, bus_factory=build_bus):
        super().__init__('so101_driver')
        self.declare_parameter('transport', 'mock')
        self.declare_parameter('calibration_file', default_calibration())
        self.declare_parameter('port', '/dev/ttyACM0')
        self.declare_parameter('baudrate', -1)
        self.declare_parameter('real_enable', False)
        self.declare_parameter('rate_hz', 50.0)
        # 未設定を区別する。mock だけ既定値 2.0
        self.declare_parameter('max_velocity_rad_s', Parameter.Type.DOUBLE)
        self.declare_parameter('command_timeout_s', 0.5)
        # 空なら標準の置き場所（docs/so101/stop_deadline.md）
        self.declare_parameter('stop_deadline_rationale_file', '')
        self.declare_parameter('commands_topic', '/joint_commands')
        self.declare_parameter('states_topic', '/joint_states')
        self.declare_parameter('mock_tau_s', 0.05)
        self.declare_parameter('mock_latency_s', 0.0)
        self.declare_parameter('mock_noise_ticks', 0.0)
        self.declare_parameter('mock_drop_prob', 0.0)
        self.declare_parameter('mock_missing_ids', [0])   # 0 は「なし」（空リストは型が決まらないため）
        # 個体プロファイル（docs/sim2real/parameter_profiles.md §6・§7.1）: schema の
        # キーをドット名のパラメータとしてそのまま宣言する。コード既定値は型式既定
        # ファイル（profiles/so101/default.yaml）と同値で、drive は Unity の
        # SO101DriveConfig.asset、servo は sts3215.py の既定が正。launch が型式既定と
        # 個体プロファイルを parameters=[...] の順で重ね、実行時上書きが最後に勝つ。
        for name, default in profile.DEFAULTS.items():
            self.declare_parameter(name, default)
        p = {k: self.get_parameter(k).value for k in (
            'transport', 'calibration_file', 'port', 'baudrate', 'real_enable',
            'rate_hz', 'command_timeout_s', 'stop_deadline_rationale_file',
            'mock_tau_s', 'mock_latency_s', 'mock_noise_ticks', 'mock_drop_prob')}
        p['mock_missing_ids'] = [
            int(i) for i in self.get_parameter('mock_missing_ids').value
            if int(i) > 0]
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
        p['goal_speed'], p['goal_acc'] = profile.servo_of(resolved)
        joints, meta = calibration.load(p['calibration_file'])
        if p['transport'] == 'mock':
            self.get_logger().info('transport: mock (no hardware)')
        if p['max_velocity_rad_s'] is not None:
            check_velocity(p['max_velocity_rad_s'], 1.0 / p['rate_hz'])
        bus = build_bus(p['transport'], joints, meta, p)   # serial は max_velocity_rad_s が無ければここで拒否
        if p['max_velocity_rad_s'] is None:
            p['max_velocity_rad_s'] = MOCK_MAX_VELOCITY_RAD_S
        self.driver = ArmDriver(
            bus, joints, max_velocity_rad_s=p['max_velocity_rad_s'],
            command_timeout_s=p['command_timeout_s'],
            nominal_dt_s=1.0 / p['rate_hz'])
        try:
            self.driver.start()   # 応答しない ID があれば MissingServoError
        except Exception:
            self.driver.bus.close()
            raise
        self.names = [j.name for j in joints]
        self.pub = self.create_publisher(JointState, self.get_parameter('states_topic').value, 10)
        self.create_subscription(
            JointState, self.get_parameter('commands_topic').value,
            self._on_command, 10)
        self.warned_unknown = set()
        self.stale_limit = max(1, int(p['command_timeout_s'] * p['rate_hz']))
        self.create_timer(1.0 / p['rate_hz'], self._tick)
        self.get_logger().info(
            f'driver ready: {len(joints)} servos, {p["rate_hz"]:.0f} Hz, '
            f'max {p["max_velocity_rad_s"]} rad/s')
        # 解決済みの有効値とプロファイルの識別情報を残す（§7.1。sim と実機で同じ
        # 個体プロファイルを使ったことを後から照合できるようにする）。較正 YAML とは
        # 対で管理するため（§6.3）、実際に使った calibration_file も同じ行に残す。
        self.get_logger().info(
            f'so101 profile resolved: unit={resolved["profile.unit"]} '
            f'calibration_file={p["calibration_file"]} '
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
        if self.driver.hold_fault:
            return
        age = self._stamp_age_s(msg.header.stamp)
        _, ignored = self.driver.command(list(msg.name), list(msg.position), stamp_age_s=age)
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
        if self.driver.hold_fault:
            self.get_logger().error(self.driver.hold_fault, once=True)
        late = [n for n in self.names if self.driver.stale[n] > self.stale_limit]
        if late:
            self.get_logger().error('no reply from: ' + ', '.join(late), throttle_duration_sec=1.0)
        state = self.driver.fresh_state(state)   # 読めなかった関節は外す（前回値を新しい時刻で配信しない）
        names = [n for n in self.names if n in state]
        if not names:
            return
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = names
        msg.position = [state[n][0] for n in names]
        msg.velocity = [state[n][1] for n in names]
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
    except (MissingServoError, OutOfRangeError, IoStallError, ValueError, OSError) as e:
        print(f'so101_driver: {e}', file=sys.stderr)
        rc = 1
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.shutdown()   # トルクを切る
            print('so101_driver: torque off, bus closed', file=sys.stderr)
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return rc


if __name__ == '__main__':
    sys.exit(main())
