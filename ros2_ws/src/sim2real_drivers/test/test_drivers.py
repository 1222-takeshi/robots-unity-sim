"""2 輪車両・倒立二輪の driver 部品の安全（R-06 c, e）と real の拒否（R-06 b, f）。"""
import math

import pytest

from sim2real_drivers.diffdrive import DiffDriveCore, MockWheelBus
from sim2real_drivers.pendulum import MockPendulumBus, PendulumCore
from sim2real_drivers.safety import ConfigError


class Clock:
    t = 0.0

    def __call__(self):
        return self.t


def drive(core, clk, seconds, cmd, names, step=0.02):
    out = None
    for _ in range(int(seconds / step)):
        clk.t += step
        if cmd is not None:
            core.command(names, cmd)
        out = core.tick(clk.t)
    return out


def test_diffdrive_stops_after_300ms_when_publisher_stops():
    clk = Clock()
    core = DiffDriveCore(MockWheelBus(0.05, 0.0), clock=clk)
    s = drive(core, clk, 1.0, [0.3, 0.0], ['linear_x', 'angular_z'])
    assert s['vx'] == pytest.approx(0.3, abs=0.01)
    s = drive(core, clk, 0.34 + 0.02, None, [])        # 期限 300 ms + 1 周期
    assert core.guard.expired() and core.guard.current()['linear_x'] == 0.0
    s = drive(core, clk, 1.0, None, [])
    assert abs(s['vx']) < 0.01


def test_diffdrive_nan_and_unknown_do_not_refresh_deadline():
    clk = Clock()
    core = DiffDriveCore(MockWheelBus(0.05, 0.0), clock=clk)
    drive(core, clk, 0.5, [0.2, 0.0], ['linear_x', 'angular_z'])
    for _ in range(30):                                  # 無効な値だけが来続ける
        clk.t += 0.02
        core.command(['linear_x', 'nope'], [float('nan'), 1.0])
        core.tick(clk.t)
    assert core.guard.expired()


def test_diffdrive_clamps_speed():
    clk = Clock()
    core = DiffDriveCore(MockWheelBus(0.05, 0.0), clock=clk, max_linear=0.5)
    s = drive(core, clk, 1.5, [5.0, 0.0], ['linear_x', 'angular_z'])
    assert s['vx'] == pytest.approx(0.5, abs=0.01)


def test_pendulum_effort_zero_after_200ms():
    clk = Clock()
    core = PendulumCore(MockPendulumBus(0.02, 0.0), clock=clk, max_effort=1.0)
    drive(core, clk, 0.5, [0.3, 0.3], ['left', 'right'], step=0.01)
    assert core.guard.current()['left'] == 0.3
    drive(core, clk, 0.21 + 0.01, None, [], step=0.01)
    assert core.guard.expired() and core.guard.current() == {'left': 0.0, 'right': 0.0}


def test_pendulum_clamps_effort_and_drops_nonfinite():
    clk = Clock()
    core = PendulumCore(MockPendulumBus(0.02, 0.0), clock=clk, max_effort=0.5)
    core.command(['left', 'right'], [2.0, float('inf')])
    assert core.guard.values['left'] == 0.5 and core.guard.values['right'] == 0.0


def test_real_is_refused_with_config_error():
    with pytest.raises(ConfigError):
        DiffDriveCore(MockWheelBus(), real=True, real_enable=True, calibrated=False)
    with pytest.raises(ConfigError, match='not defined'):
        DiffDriveCore(MockWheelBus(), real=True, real_enable=True, calibrated=True)
    with pytest.raises(ConfigError):
        PendulumCore(MockPendulumBus(), real=True, calibrated=False)
    with pytest.raises(ConfigError, match='not defined'):
        PendulumCore(MockPendulumBus(), real=True, calibrated=True)


def test_mock_pendulum_falls_without_command_and_imu_follows_pitch():
    clk = Clock()
    core = PendulumCore(MockPendulumBus(0.02, 0.0, initial_pitch=0.05), clock=clk)
    s = drive(core, clk, 1.0, None, [], step=0.01)
    assert s['pitch'] > 0.05                              # 指令なし(effort 0)なら倒れる
    assert math.isclose(s['ax'], 9.80665 * math.sin(s['pitch']))
