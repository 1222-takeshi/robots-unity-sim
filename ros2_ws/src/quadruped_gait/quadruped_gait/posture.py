"""加速度計とジャイロからの姿勢（pitch / roll）推定。mini-quadruped の
参照実装 `software/posture.hpp` / `posture.cpp` の移植
（docs/POSTURE.md 参照）。

胴体座標系: x 前方、y 左、z 上。加速度計は比力 [g] を読むため、水平静止
ではおよそ (0, 0, +1) になる。

角度の符号（胴体軸まわりの右手則）:
  pitch > 0: 機首下げ（+y まわりの回転）
  roll  > 0: 左側が上（+x まわりの回転）

ジャイロの角速度も同じ符号で、センサ軸が胴体に一致していれば
gyro_pitch_rate = +gy、gyro_roll_rate = +gx [deg/s]。
"""
import math
from collections import namedtuple

_RAD_TO_DEG = 180.0 / math.pi

Tilt = namedtuple('Tilt', ['pitch_deg', 'roll_deg'])


def accel_tilt(ax, ay, az):
    """加速度1サンプル [g] からの傾斜。重力が支配的なときに有効:
      pitch = atan2(-ax, sqrt(ay^2 + az^2)),  roll = atan2(ay, az)
    """
    return Tilt(
        math.atan2(-ax, math.sqrt(ay * ay + az * az)) * _RAD_TO_DEG,
        math.atan2(ay, az) * _RAD_TO_DEG)


class ComplementaryFilter:
    """相補フィルタ。各軸で
      angle = alpha * (angle + rate * dt) + (1 - alpha) * accel_angle
    を計算する。推定は 0 / 0 から始まる。時定数は
    alpha * dt / (1 - alpha) で、alpha = 0.98・dt = 20 ms では約 1 s。
    角速度は軸ごとに積分し（小角度近似）、roll は ±180 deg で
    ラップしない。
    """

    def __init__(self, alpha=0.98):
        self._alpha = float(alpha)
        self._pitch_deg = 0.0
        self._roll_deg = 0.0

    def update(self, ax, ay, az, gyro_pitch_rate_dps, gyro_roll_rate_dps, dt_s):
        accel = accel_tilt(ax, ay, az)
        self._pitch_deg = (self._alpha * (self._pitch_deg + gyro_pitch_rate_dps * dt_s)
                           + (1.0 - self._alpha) * accel.pitch_deg)
        self._roll_deg = (self._alpha * (self._roll_deg + gyro_roll_rate_dps * dt_s)
                          + (1.0 - self._alpha) * accel.roll_deg)

    def pitch_deg(self):
        return self._pitch_deg

    def roll_deg(self):
        return self._roll_deg
