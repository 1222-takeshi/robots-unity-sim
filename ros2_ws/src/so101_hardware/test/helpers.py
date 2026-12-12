import os

from so101_hardware import calibration
from so101_hardware.mock import MockTransport
from so101_hardware.sts3215 import STS3215Bus

IDS = [1, 2, 3, 4, 5, 6]

TEMPLATE = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..',
                        'config', 'calibration_template.yaml')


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


def joints():
    return calibration.load(TEMPLATE)[0]


def make_bus(clock=None, **mock_kwargs):
    clock = clock or FakeClock()
    mock = MockTransport(ids=IDS, clock=clock, sleep=clock.sleep, **mock_kwargs)
    # mock ではサーボの上限（goal 0 = サーボの最大）を明示して使う。実機向けの既定値は sts3215 側で控えめな値になっている
    return STS3215Bus(mock, clock=clock, goal_speed=0, goal_acc=0), mock, clock
