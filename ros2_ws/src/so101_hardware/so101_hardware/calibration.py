"""関節の較正（ticks 0〜4095 ⇔ rad）。YAML から読む。

rad = direction * (ticks - offset_ticks) * 2π / 4096
ticks = offset_ticks + direction * rad * 4096 / 2π
offset_ticks は rad = 0 のときの ticks。direction は +1 / -1（URDF の回転方向とサーボの回転方向が逆なら -1）。
min_rad / max_rad は送る目標の範囲（URDF の limit 以内にする）。
"""
import math
from dataclasses import dataclass
from functools import cached_property

import yaml

from so101_hardware import protocol

RAD_PER_TICK = 2.0 * math.pi / protocol.TICKS_PER_REV


@dataclass(frozen=True)
class JointCalibration:
    name: str
    servo_id: int
    offset_ticks: int
    direction: int
    min_rad: float
    max_rad: float

    def to_rad(self, ticks):
        return self.direction * (ticks - self.offset_ticks) * RAD_PER_TICK

    def speed_to_rad_s(self, ticks_per_s):
        return self.direction * ticks_per_s * RAD_PER_TICK

    @cached_property
    def tick_bounds(self):
        """復号しても較正範囲に入る整数区間。端点の浮動小数点往復によるずれも照合する。"""
        a, b = sorted(self.offset_ticks + self.direction * r / RAD_PER_TICK
                      for r in (self.min_rad, self.max_rad))
        # 整数端が除外されないよう隣も調べる。採否は元の rad 範囲だけで決める。
        last = protocol.TICKS_PER_REV - 1
        lo = max(0, math.ceil(max(0, a)) - 1)
        hi = min(last, math.floor(min(last, b)) + 1)
        while lo <= hi and not self.min_rad <= self.to_rad(lo) <= self.max_rad:
            lo += 1
        while lo <= hi and not self.min_rad <= self.to_rad(hi) <= self.max_rad:
            hi -= 1
        if lo > hi:
            raise ValueError(f'{self.name}: no integer tick in calibrated register range')
        return lo, hi

    def to_ticks(self, rad, clamp=True):
        """最近接の整数を較正区間に収める。clamp=False はレジスタ範囲だけに制限する。"""
        lo, hi = self.tick_bounds if clamp else (0, protocol.TICKS_PER_REV - 1)
        ticks = self.offset_ticks + self.direction * rad / RAD_PER_TICK
        return round(min(max(ticks, lo), hi))

    def contains(self, rad, tol_rad=0.02):
        """範囲 [min_rad, max_rad] の中か（読み値の量子化と雑音のため tol_rad の余裕を見る）。"""
        return self.min_rad - tol_rad <= rad <= self.max_rad + tol_rad

    def clamp(self, rad):
        return min(max(rad, self.min_rad), self.max_rad)


def parse(data):
    """YAML を読んだ dict から [JointCalibration]（YAML の並び）を返す。形が違えば ValueError。

    形:  baudrate: 1000000
         calibrated: false        # true にするまで、実機のバスは開かない（mock は開ける）
         joints:
           - {name: shoulder_pan, id: 1, offset_ticks: 2048, direction: 1,
              min_rad: -1.9, max_rad: 1.9}
    """
    if (not isinstance(data, dict) or not isinstance(data.get('joints'), list)
            or not data['joints']):
        raise ValueError("calibration needs a non-empty 'joints' list")
    out, names, ids = [], set(), set()
    for i, j in enumerate(data['joints']):
        try:
            cal = JointCalibration(
                name=str(j['name']), servo_id=int(j['id']),
                offset_ticks=int(j['offset_ticks']),
                direction=int(j['direction']), min_rad=float(j['min_rad']),
                max_rad=float(j['max_rad']))
        except (KeyError, TypeError, ValueError) as e:
            raise ValueError(f'joint {i}: {e!r}') from e
        if not 1 <= cal.servo_id <= protocol.MAX_ID:
            raise ValueError(f'{cal.name}: id must be 1..{protocol.MAX_ID}')
        if cal.direction not in (-1, 1):
            raise ValueError(f'{cal.name}: direction must be 1 or -1')
        if not 0 <= cal.offset_ticks < protocol.TICKS_PER_REV:
            raise ValueError(f'{cal.name}: offset_ticks must be 0..{protocol.TICKS_PER_REV - 1}')
        if not (math.isfinite(cal.min_rad) and math.isfinite(cal.max_rad)
                and cal.min_rad < cal.max_rad):
            raise ValueError(f'{cal.name}: need finite min_rad < max_rad')
        if cal.name in names or cal.servo_id in ids:
            raise ValueError(f'{cal.name}: duplicate name or id')
        _ = cal.tick_bounds  # バスを開く前に空区間を拒否する
        names.add(cal.name)
        ids.add(cal.servo_id)
        out.append(cal)
    return out


def load(path):
    """(joints, meta) を返す。meta = {'baudrate': int, 'calibrated': bool}。"""
    with open(path, 'r') as f:
        data = yaml.safe_load(f)
    joints = parse(data)
    calibrated = data.get('calibrated', False)
    if not isinstance(calibrated, bool):
        raise ValueError("'calibrated' must be a YAML boolean")
    return joints, {'baudrate': int(data.get('baudrate', 1000000)),
                    'calibrated': calibrated}
