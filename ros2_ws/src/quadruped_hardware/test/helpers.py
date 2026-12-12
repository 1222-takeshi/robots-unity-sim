import os

from quadruped_hardware import calibration
from quadruped_hardware.mock import MockBus

TEMPLATE = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..',
                        'config', 'calibration_template.yaml')

NAMES = ['fl_hip_pitch', 'fl_knee', 'fr_hip_pitch', 'fr_knee',
         'rl_hip_pitch', 'rl_knee', 'rr_hip_pitch', 'rr_knee']


class FakeClock:
    """時間を手で進める。"""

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
    return MockBus(joints(), clock=clock, **mock_kwargs), clock
