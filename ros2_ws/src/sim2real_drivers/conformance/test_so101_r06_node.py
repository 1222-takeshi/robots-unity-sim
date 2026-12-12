"""R-06: so101_driver node をプロセスとして起動し、pty の擬似バスにつなぐ試験（transport=serial の本物のコード）。"""
import os
import subprocess
import time

import pytest
import rclpy
from sensor_msgs.msg import JointState

from helpers import IDS
from pty_servo import PtyServo
from so101_hardware import protocol

NAMES = ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll', 'gripper']


@pytest.fixture(scope='module')
def ros():
    rclpy.init()
    node = rclpy.create_node('r06_probe')
    yield node
    node.destroy_node()
    rclpy.shutdown()


def calibration(tmp_path, calibrated=True):
    from ament_index_python.packages import get_package_share_directory
    src = os.path.join(get_package_share_directory('so101_hardware'), 'config', 'calibration_template.yaml')
    text = open(src).read().replace('calibrated: false', 'calibrated: true' if calibrated else 'calibrated: false')
    p = tmp_path / 'cal.yaml'
    p.write_text(text)
    return str(p)


class Rig:

    def __init__(self, tmp_path, ros, calibrated=True, extra=(), real_enable=True):
        self.servo = PtyServo(IDS)
        self.ros = ros
        self.pub = ros.create_publisher(JointState, '/joint_commands', 10)
        args = ['ros2', 'run', 'so101_hardware', 'so101_driver', '--ros-args', '-p', 'transport:=serial', '-p', f'port:={self.servo.path}',
                '-p', f'calibration_file:={calibration(tmp_path, calibrated)}'] + (['-p', 'real_enable:=true'] if real_enable else []) + list(extra)
        self.proc = subprocess.Popen(args, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)

    def wait_ready(self, seconds=4.0):
        t0 = time.monotonic()
        while time.monotonic() - t0 < seconds:
            if self.proc.poll() is not None:
                return False
            if any(p for _, p in self.servo.requests):
                if self.servo.requests and time.monotonic() - t0 > 1.5:
                    return True
            time.sleep(0.05)
        return self.proc.poll() is None

    def send(self, positions, stamp_age_s=0.0):
        m = JointState()
        m.name = NAMES
        m.position = list(positions)
        now = self.ros.get_clock().now().nanoseconds - int(stamp_age_s * 1e9)
        m.header.stamp.sec, m.header.stamp.nanosec = divmod(now, 10**9)
        self.pub.publish(m)

    @staticmethod
    def _is_torque_off_write(p):
        try:
            _, inst, params = protocol.parse_instruction(p)
        except protocol.ProtocolError:
            return False
        if inst != protocol.INST_SYNC_WRITE or params[0] != protocol.REG_TORQUE_ENABLE:
            return False
        body = params[2:]
        return all(body[k + 1] == 0 for k in range(0, len(body), 2))

    def torque_off_writes_after(self, t0):
        return sum(1 for t, p in self.servo.requests if t >= t0 and self._is_torque_off_write(p))

    def first_torque_off_time_after(self, t0):
        times = [t for t, p in self.servo.requests if t >= t0 and self._is_torque_off_write(p)]
        return min(times) if times else None

    def close(self):
        if self.proc.poll() is None:
            self.proc.terminate()
            try:
                self.proc.wait(5)
            except subprocess.TimeoutExpired:
                self.proc.kill()
        self.servo.close()


@pytest.fixture
def rig(tmp_path, ros):
    made = []

    def make(**kw):
        r = Rig(tmp_path, ros, **kw)
        made.append(r)
        return r
    yield make
    for r in made:
        r.close()


def test_r06a_torque_off_until_command_then_torque_on_from_current_position(rig):
    r = rig(extra=['-p', 'max_velocity_rad_s:=2.0'])
    assert r.wait_ready()
    assert all(r.servo.mock.torque(i) == 0 for i in IDS)
    t0 = time.monotonic()
    for _ in range(25):
        r.send([0.3] * 6)
        time.sleep(0.02)
    time.sleep(0.3)
    assert all(r.servo.mock.torque(i) == 1 for i in IDS)


def test_r06a_io_failure_stops_the_node_with_exit_1_and_no_resume(rig):
    r = rig(extra=['-p', 'max_velocity_rad_s:=2.0'])
    assert r.wait_ready()
    for _ in range(10):
        r.send([0.1] * 6)
        time.sleep(0.02)
    r.servo.close_master()
    try:
        rc = r.proc.wait(8)
    except subprocess.TimeoutExpired:
        pytest.fail('node kept running after the bus disappeared')
    assert rc == 1


def test_r06b_calibrated_false_does_not_start(rig):
    r = rig(calibrated=False)
    assert r.proc.wait(8) == 1


def test_r06b_velocity_limit_not_configured_does_not_start(rig):
    """max_velocity_rad_s を設定しないで real を起動 → 終了コード 1（基準: 位置・速度の上限が 1 つでも無ければ起動しない）。"""
    r = rig()
    time.sleep(4.0)
    assert r.proc.poll() == 1, 'the node started without an explicit max_velocity_rad_s (it has a default of 2.0)'


def test_r06b_velocity_limit_zero_does_not_start(rig):
    r = rig(extra=['-p', 'max_velocity_rad_s:=0.0'])
    assert r.proc.wait(8) == 1


def test_r06c_command_with_stale_stamp_is_discarded(rig):
    """stamp が期限(0.5 s)より古い指令は破棄される → トルクは入らない。"""
    r = rig(extra=['-p', 'max_velocity_rad_s:=2.0'])
    assert r.wait_ready()
    for _ in range(25):
        r.send([0.3] * 6, stamp_age_s=2.0)
        time.sleep(0.02)
    time.sleep(0.3)
    assert all(r.servo.mock.torque(i) == 0 for i in IDS), 'a command stamped 2 s ago turned the torque on'


def test_r06d_io_hang_longer_than_two_periods_sends_torque_off_within_100ms(rig):
    """読み書きが周期の 2 倍(40 ms)を超えるハング → 100 ms 以内にトルク OFF の指令。"""
    r = rig(extra=['-p', 'max_velocity_rad_s:=2.0'])
    assert r.wait_ready()
    for _ in range(25):
        r.send([0.3] * 6)
        time.sleep(0.02)
    assert all(r.servo.mock.torque(i) == 1 for i in IDS)
    t0 = time.monotonic()
    r.servo.faults['silent_until'] = t0 + 30.0      # 無応答（ハングのまね）
    deadline = t0 + 0.040 + 0.100
    while time.monotonic() < deadline + 0.5:
        if r.first_torque_off_time_after(t0) is not None:
            break
        r.send([0.3] * 6)
        time.sleep(0.02)
    first_off = r.first_torque_off_time_after(t0)
    assert first_off is not None, 'no torque-off command within 640 ms of the hang'
    assert first_off <= deadline, (
        f'first torque-off command was recorded {(first_off - t0) * 1000:.0f} ms after the hang started; '
        f'the deadline is 140 ms (hang of 2 periods = 40 ms, plus 100 ms)')


def test_r06f_real_enable_is_refused_without_a_stop_deadline_rationale_document(rig, tmp_path):
    # 前提の置き換え: リポジトリに根拠文書（docs/so101/stop_deadline.md）が実在する現状では
    # 「文書が存在しない」前提は成り立たないため、パラメータで存在しないパスを明示して前提を作る。
    # 基準（根拠が無ければ実機起動を拒否する）は変えていない。
    missing = str(tmp_path / 'no_such_stop_deadline.md')
    assert not os.path.exists(missing), 'precondition: the rationale path used here does not exist'
    r = rig(extra=['-p', 'max_velocity_rad_s:=2.0', '-p', f'stop_deadline_rationale_file:={missing}'])
    time.sleep(4.0)
    assert r.proc.poll() == 1, 'real_enable:=true was accepted although the stop-deadline rationale document is missing'
    # 終了コード 1 だけでは別の理由（pty との接続の競合など）でも成り立つので、理由が根拠文書であることを見る
    err = r.proc.stderr.read().lower()
    assert 'stop_deadline' in err or 'rationale' in err, 'exit 1 was not caused by the missing rationale document'
