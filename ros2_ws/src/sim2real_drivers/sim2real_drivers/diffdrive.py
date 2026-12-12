"""2 輪車両の driver 部品（ROS に依存しない）。/cmd_vel を受けて odom と車輪の状態を出す。

実機（Pico + L9110S、PWM 開ループ、エンコーダ未実装: OQ-05〜07）のプロトコルは未確定なので、
transport は mock だけ。車輪径・車輪間距離の既定は型式既定プロファイルの実測値
（docs/sim2real/parameter_profiles.md）。通常は DiffDriveNode がプロファイルの解決値を渡す。
安全: 指令の鮮度（300 ms）で速度 0、速度の上限で切り詰め、NaN/Inf は捨てる。
"""
import math
import time

from sim2real_drivers.models import FirstOrderDelay
from sim2real_drivers.safety import CommandGuard, Gate, ConfigError, require_limits

KEYS = ('linear_x', 'angular_z')
DEFAULT_TIMEOUT_S = 0.3


class MockWheelBus:
    """車輪の速度指令（rad/s）を受け、動きのモデル（むだ時間 + 一次遅れ + 雑音）を通した車輪速度を返す。"""

    def __init__(self, tau_s=0.1, dead_s=0.05, noise_std=0.0, seed=0):
        self.left = FirstOrderDelay(tau_s, dead_s, noise_std=noise_std, seed=seed)
        self.right = FirstOrderDelay(tau_s, dead_s, noise_std=noise_std, seed=seed + 1)

    def write(self, t, wl, wr):
        self.left.update(t, wl)
        self.right.update(t, wr)

    def read(self, t):
        return self.left.read(t), self.right.read(t)


class DiffDriveCore:

    def __init__(self, bus, wheel_radius=0.0335915, track=0.12873, timeout_s=DEFAULT_TIMEOUT_S, max_linear=0.5,
                 max_angular=3.0, clock=time.monotonic, real=False, real_enable=False, calibrated=False):
        if real:
            # 実機のプロトコルは未確定: ここに来るのは設定の検査まで
            require_limits(KEYS, max_velocity={'linear_x': max_linear, 'angular_z': max_angular}, calibrated=calibrated,
                           need_position=False)
            raise ConfigError('diff-drive real transport is not defined yet (OQ-05..07)')
        self.bus, self.r, self.track = bus, wheel_radius, track
        self.guard = CommandGuard(KEYS, timeout_s, 0.0, clock,
                                  {'linear_x': (-max_linear, max_linear), 'angular_z': (-max_angular, max_angular)})
        self.gate = Gate(True)
        self.x = self.y = self.yaw = 0.0
        self.wl_pos = self.wr_pos = 0.0
        self.last_t = None
        self.vx = self.wz = 0.0

    def command(self, names, values, stamp_age_s=None):
        accepted, ignored, why = self.guard.command(names, values, stamp_age_s)
        if accepted:
            self.gate.on_valid_command()
        return accepted, ignored, why

    def tick(self, t):
        """時刻 t（s）での状態。t は単調増加。"""
        cmd = self.guard.current() if self.gate.output_allowed else {k: 0.0 for k in KEYS}
        wl = (cmd['linear_x'] - cmd['angular_z'] * self.track / 2.0) / self.r
        wr = (cmd['linear_x'] + cmd['angular_z'] * self.track / 2.0) / self.r
        self.bus.write(t, wl, wr)
        al, ar = self.bus.read(t)
        dt = 0.0 if self.last_t is None else t - self.last_t
        self.last_t = t
        self.vx = (al + ar) * self.r / 2.0
        self.wz = (ar - al) * self.r / self.track
        self.x += self.vx * math.cos(self.yaw) * dt
        self.y += self.vx * math.sin(self.yaw) * dt
        self.yaw += self.wz * dt
        self.wl_pos += al * dt
        self.wr_pos += ar * dt
        return {'x': self.x, 'y': self.y, 'yaw': self.yaw, 'vx': self.vx, 'wz': self.wz,
                'wl_pos': self.wl_pos, 'wr_pos': self.wr_pos, 'wl_vel': al, 'wr_vel': ar}
