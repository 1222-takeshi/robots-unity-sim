"""2リンク脚の逆運動学（股ピッチ＋膝）。mini-quadruped の参照実装
`software/leg_ik.hpp` / `leg_ik.cpp` の移植。

座標と角度の約束（脚の矢状面内）:
  - 原点は股関節。x = 前方（+）、z = 下方（+）
  - a1（股ピッチ）: 真下方向から測った上リンクの角度。前傾が +
  - a2（膝）: 上リンクに対する下リンクの角度。
    elbow_sign = +1（既定）では膝が後ろを向く
  - 単位: 内部はラジアン、長さは mm

順運動学:
  x = L1*sin(a1) + L2*sin(a1+a2)
  z = L1*cos(a1) + L2*cos(a1+a2)

参照実装は到達不能な目標に std::invalid_argument を投げる。移植では
Python の ValueError を等価な例外として使う。
"""
import math


class LegGeometry:
    """1脚のリンク長 [mm]。"""

    def __init__(self, l1=50.0, l2=60.0):
        self.l1 = float(l1)
        self.l2 = float(l2)

    def max_reach(self):
        return self.l1 + self.l2

    def min_reach(self):
        return self.l1 - self.l2 if self.l1 > self.l2 else self.l2 - self.l1


def forward_kinematics(a1, a2, geo):
    """関節角 [rad] -> 足先位置 (x, z) [mm]。"""
    x = geo.l1 * math.sin(a1) + geo.l2 * math.sin(a1 + a2)
    z = geo.l1 * math.cos(a1) + geo.l2 * math.cos(a1 + a2)
    return (x, z)


def inverse_kinematics(x, z, geo, elbow_sign=+1):
    """足先位置 (x, z) [mm] -> 関節角 (a1, a2) [rad]。

    elbow_sign = +1: 膝が後ろ向き（既定）、-1: 膝が前向き。
    到達不能な目標と不正な elbow_sign には ValueError を投げる
    （参照実装の std::invalid_argument に対応）。
    """
    if elbow_sign != +1 and elbow_sign != -1:
        raise ValueError('elbow_sign must be +1 or -1')

    r2 = x * x + z * z
    r = math.sqrt(r2)
    if r > geo.max_reach():
        raise ValueError('unreachable: target beyond max reach')
    if r < geo.min_reach():
        raise ValueError('unreachable: target inside min reach')
    if r < 1e-9:
        raise ValueError('unreachable: target at hip origin')

    cos_a2 = (r2 - geo.l1 * geo.l1 - geo.l2 * geo.l2) / (2.0 * geo.l1 * geo.l2)
    cos_a2 = max(-1.0, min(1.0, cos_a2))  # 数値誤差のクランプ
    a2 = elbow_sign * math.acos(cos_a2)

    # a1: 原点から足先への向き（真下から測る）から、膝のオフセット項を引く。
    a1 = math.atan2(x, z) - math.atan2(geo.l2 * math.sin(a2),
                                      geo.l1 + geo.l2 * math.cos(a2))
    return (a1, a2)
