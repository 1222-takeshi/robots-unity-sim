"""R-23: so101_hardware の層分け。bus・protocol・sts3215・mock・driver・calibration は rclpy を import しない。"""
import os
import time
import subprocess
import sys

import pytest

from helpers import IDS, FakeClock, template_joints
from so101_hardware import protocol
from so101_hardware.driver import ArmDriver
from so101_hardware.mock import MockTransport
from so101_hardware.sts3215 import STS3215Bus
from pty_servo import PtyServo
from so101_hardware.serial_transport import SerialTransport

PURE = ['bus', 'protocol', 'sts3215', 'mock', 'driver', 'calibration']
ARM_TESTS = os.environ.get('S2R_ARM_TESTS', '/arm/so101_hardware/test')


def test_r23_pure_modules_import_without_rclpy():
    code = ("import sys; sys.modules['rclpy'] = None\n"
            + ''.join(f'import so101_hardware.{m}\n' for m in PURE)
            + "assert 'rclpy' not in [k for k, v in sys.modules.items() if v is not None]\nprint('ok')")
    r = subprocess.run([sys.executable, '-c', code], capture_output=True, text=True)
    assert r.returncode == 0 and 'ok' in r.stdout, r.stderr


@pytest.mark.skipif(not os.path.isdir(ARM_TESTS), reason='arm tests directory not mounted')
def test_r23_their_tests_pass_with_rclpy_unimportable():
    tests = [os.path.join(ARM_TESTS, f) for f in ('test_bus_mock.py', 'test_calibration.py', 'test_driver.py', 'test_protocol.py')]
    code = ("import sys; sys.modules['rclpy'] = None\nimport pytest\n"
            f"sys.exit(pytest.main(['-q', '-p', 'no:cacheprovider'] + {tests!r}))")
    r = subprocess.run([sys.executable, '-c', code], capture_output=True, text=True, cwd=os.path.dirname(ARM_TESTS))
    assert r.returncode == 0, r.stdout[-1500:] + r.stderr[-500:]


def goals_written(packets):
    """sync_write(REG_ACC) の指令パケットから (id -> goal ticks) の列を取り出す。"""
    out = []
    for p in packets:
        try:
            sid, inst, params = protocol.parse_instruction(p)
        except protocol.ProtocolError:
            continue
        if inst == protocol.INST_SYNC_WRITE and params[0] == protocol.REG_ACC:
            body, length = params[2:], params[1]
            out.append(tuple((body[k], bytes(body[k + 1:k + 1 + length])) for k in range(0, len(body), length + 1)))
    return out


def drive(bus, joints, clock):
    d = ArmDriver(bus, joints, max_velocity_rad_s=2.0, command_timeout_s=0.5, nominal_dt_s=0.02, clock=clock)
    d.start()
    names = [j.name for j in joints]
    seq = [[0.3, -0.2, 0.4, 0.1, -0.5, 0.2]] * 30 + [[0.0] * 6] * 30 + [[-0.3, 0.2, -0.4, -0.1, 0.5, 0.0]] * 30
    for target in seq:
        d.command(names, target)
        clock.advance(0.02)
        d.step()
    d.shutdown()


def test_r23_same_driver_same_register_writes_over_mock_and_serial():
    joints, _ = template_joints()
    clk = FakeClock()
    mock = MockTransport(ids=IDS, clock=clk, sleep=clk.sleep, tau_s=0.05)
    drive(STS3215Bus(mock, clock=clk), joints, clk)
    via_mock = goals_written(mock.sent)

    clk2 = FakeClock()
    servo = PtyServo(IDS)
    drive(STS3215Bus(SerialTransport(servo.path, 1000000), clock=clk2), joints, clk2)
    time.sleep(0.5)   # pty の受信スレッドが残りの指令を処理し終えるのを待つ
    via_pty = goals_written([p for _, p in servo.requests])
    servo.close()
    assert len(via_mock) == 90  # 初回も現在位置だけを 1 回書く
    assert via_mock == via_pty
