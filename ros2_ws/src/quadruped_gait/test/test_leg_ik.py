"""leg_ik の検証。mini-quadruped の参照実装の検証テスト
（software/tests/test_main.cpp の [IK]）の流用。
許容差は参照実装の数値チェックのまま（IK 往復 1e-9）。
"""
import math

import pytest

from quadruped_gait.leg_ik import (LegGeometry, forward_kinematics,
                                   inverse_kinematics)

IK_TOL = 1e-9
DEG_TO_RAD = math.pi / 180.0


def test_fk_ik_roundtrip_both_elbows():
    geo = LegGeometry(50.0, 60.0)
    for elbow_sign in (+1, -1):
        max_err = 0.0
        for a1_deg in range(-60, 61, 15):
            for a2_deg in range(10, 121, 10):
                signed_a2 = -a2_deg if elbow_sign < 0 else a2_deg
                a1 = a1_deg * DEG_TO_RAD
                a2 = signed_a2 * DEG_TO_RAD
                x, z = forward_kinematics(a1, a2, geo)
                b1, b2 = inverse_kinematics(x, z, geo, elbow_sign)
                max_err = max(max_err, abs(b1 - a1), abs(b2 - a2))
        assert max_err <= IK_TOL, f'elbow_sign={elbow_sign:+d}: max err {max_err:.2e} rad'


def test_ik_fk_roundtrip_both_elbows():
    geo = LegGeometry(50.0, 60.0)
    for elbow_sign in (+1, -1):
        max_err = 0.0
        for xi in range(-60, 61, 10):
            for z in (40.0, 60.0, 80.0, 95.0, 105.0):
                x = float(xi)
                r = math.hypot(x, z)
                if r > geo.max_reach() or r < geo.min_reach():
                    continue
                a1, a2 = inverse_kinematics(x, z, geo, elbow_sign)
                x2, z2 = forward_kinematics(a1, a2, geo)
                max_err = max(max_err, abs(x2 - x), abs(z2 - z))
        assert max_err <= IK_TOL, f'elbow_sign={elbow_sign:+d}: max err {max_err:.2e} mm'


def test_knee_back_configuration():
    geo = LegGeometry(50.0, 60.0)
    a1, a2 = inverse_kinematics(0.0, 95.0, geo, +1)
    knee_x = geo.l1 * math.sin(a1)
    assert a2 > 0.0 and knee_x < 0.0


def test_unreachable_targets_raise():
    geo = LegGeometry(50.0, 60.0)
    targets = [(0.0, geo.max_reach() + 1.0), (200.0, 0.0), (0.0, 0.0)]
    for x, z in targets:
        with pytest.raises(ValueError):
            inverse_kinematics(x, z, geo)


def test_geometry_parameters_honored():
    other = LegGeometry(35.0, 45.0)
    x, z = forward_kinematics(0.3, 0.8, other)
    a1, a2 = inverse_kinematics(x, z, other)
    assert abs(a1 - 0.3) <= IK_TOL and abs(a2 - 0.8) <= IK_TOL
