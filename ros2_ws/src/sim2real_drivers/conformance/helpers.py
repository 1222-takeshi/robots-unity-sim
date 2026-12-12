import math

from so101_hardware import calibration, protocol
from so101_hardware.mock import MockTransport
from so101_hardware.sts3215 import STS3215Bus

IDS = [1, 2, 3, 4, 5, 6]
RAD_PER_TICK = 2 * math.pi / 4096


class FakeClock:
    """時間を手で進める。sleep も時計を進める（mock の待ちが実時間を使わない）。"""

    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t

    def sleep(self, s):
        self.t += s

    def advance(self, s):
        self.t += s


def template_joints():
    from ament_index_python.packages import get_package_share_directory
    import os
    path = os.path.join(get_package_share_directory('so101_hardware'), 'config', 'calibration_template.yaml')
    return calibration.load(path)


def mock_bus(clock=None, **kw):
    clock = clock or FakeClock()
    mock = MockTransport(ids=IDS, clock=clock, sleep=clock.sleep, **kw)
    return STS3215Bus(mock, clock=clock), mock, clock


def read_register(mock, servo_id, address, length):
    """raw の READ 指令を mock に送り、応答のパラメータを返す（ドライバと同じ符号化・復号）。"""
    mock.write(protocol.read(servo_id, address, length))
    data = mock.read(protocol.status_length(length), 0.1)
    return protocol.parse_status(data, expect_id=servo_id)[2]
