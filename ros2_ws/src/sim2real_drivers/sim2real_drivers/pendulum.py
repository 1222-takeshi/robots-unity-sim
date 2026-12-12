"""倒立二輪の driver 部品（ROS に依存しない）。車輪の effort 指令を受けて /imu と車輪の状態を出す。

実機（XL330 ×2 電流制御、MPU-6050）の通信は未確定なので transport は mock だけ。
mock の車体は線形化した倒立振子 pitch'' = a·pitch − b·(effort_l + effort_r)（a, b は仮値）。
安全: 指令の鮮度（200 ms）で effort 0、effort の上限で切り詰め、NaN/Inf は捨てる。
"""
import math
import random
import time

from sim2real_drivers.models import FirstOrderDelay
from sim2real_drivers.safety import CommandGuard, Gate, ConfigError, require_limits

KEYS = ('left', 'right')
DEFAULT_TIMEOUT_S = 0.2
GRAVITY = 9.80665


class MockPendulumBus:

    def __init__(self, tau_s=0.02, dead_s=0.01, a=30.0, b=8.0, noise_std=0.0, initial_pitch=0.0, wheel_inertia=0.01, seed=0):
        self.left = FirstOrderDelay(tau_s, dead_s)
        self.right = FirstOrderDelay(tau_s, dead_s)
        self.a, self.b, self.noise, self.j = a, b, noise_std, wheel_inertia
        self.pitch, self.rate = initial_pitch, 0.0
        self.wl = self.wr = 0.0
        self.t = None
        self.rng = random.Random(seed)

    def write(self, t, el, er):
        self.left.update(t, el)
        self.right.update(t, er)

    def read(self, t):
        el, er = self.left.read(t), self.right.read(t)
        if self.t is not None:
            dt = t - self.t
            acc = self.a * self.pitch - self.b * (el + er)
            self.rate += acc * dt
            self.pitch += self.rate * dt
            self.pitch = max(-1.5, min(1.5, self.pitch))
            self.wl += el / self.j * dt
            self.wr += er / self.j * dt
        self.t = t
        n = self.rng.gauss if self.noise else (lambda *_: 0.0)
        return {'pitch': self.pitch + n(0, self.noise), 'rate': self.rate + n(0, self.noise), 'el': el, 'er': er,
                'wl': self.wl, 'wr': self.wr}


class PendulumCore:

    def __init__(self, bus, timeout_s=DEFAULT_TIMEOUT_S, max_effort=1.0, clock=time.monotonic,
                 real=False, calibrated=False):
        if real:
            require_limits(KEYS, max_velocity={k: max_effort for k in KEYS}, calibrated=calibrated, need_position=False)
            raise ConfigError('pendulum real transport is not defined yet (real OS/distro undecided)')
        self.bus, self.max_effort = bus, max_effort
        self.guard = CommandGuard(KEYS, timeout_s, 0.0, clock, {k: (-max_effort, max_effort) for k in KEYS})
        self.gate = Gate(True)
        self.wl_pos = self.wr_pos = 0.0
        self.last_t = None

    def command(self, names, values, stamp_age_s=None):
        accepted, ignored, why = self.guard.command(names, values, stamp_age_s)
        if accepted:
            self.gate.on_valid_command()
        return accepted, ignored, why

    def tick(self, t):
        cmd = self.guard.current() if self.gate.output_allowed else {k: 0.0 for k in KEYS}
        self.bus.write(t, cmd['left'], cmd['right'])
        s = self.bus.read(t)
        dt = 0.0 if self.last_t is None else t - self.last_t
        self.last_t = t
        self.wl_pos += s['wl'] * dt
        self.wr_pos += s['wr'] * dt
        s = dict(s)
        s.update(wl_pos=self.wl_pos, wr_pos=self.wr_pos,
                 ax=GRAVITY * math.sin(s['pitch']), az=GRAVITY * math.cos(s['pitch']))
        return s
