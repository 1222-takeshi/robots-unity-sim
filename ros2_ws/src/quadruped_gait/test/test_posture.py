"""姿勢推定の検証。mini-quadruped の参照実装の検証テスト
（software/tests/test_main.cpp の [7]）の流用。
許容差は参照実装の数値チェックのまま（傾斜 3 deg、収束 0.1 deg 等）。
"""
import math

from quadruped_gait.posture import ComplementaryFilter, accel_tilt

TILT_TOL_DEG = 3.0
DT = 0.02
DEG_TO_RAD = math.pi / 180.0


def test_static_tilt_recovery():
    for deg in (0.0, 15.0, -15.0, 30.0, -30.0):
        s = math.sin(deg * DEG_TO_RAD)
        c = math.cos(deg * DEG_TO_RAD)
        p = accel_tilt(-s, 0.0, c)
        assert abs(p.pitch_deg - deg) <= TILT_TOL_DEG
        assert abs(p.roll_deg - 0.0) <= TILT_TOL_DEG
        r = accel_tilt(0.0, s, c)
        assert abs(r.roll_deg - deg) <= TILT_TOL_DEG
        assert abs(r.pitch_deg - 0.0) <= TILT_TOL_DEG


def test_filter_converges_from_wrong_estimate():
    f = ComplementaryFilter()
    for _ in range(500):
        f.update(0.5, -0.4330, 0.75, 0, 0, DT)
    target = accel_tilt(-0.2588, 0.3304, 0.9077)
    wrong = (abs(f.pitch_deg() - target.pitch_deg) > 20.0
             and abs(f.roll_deg() - target.roll_deg) > 20.0)
    for _ in range(500):
        f.update(-0.2588, 0.3304, 0.9077, 0, 0, DT)
    assert wrong
    assert abs(f.pitch_deg() - target.pitch_deg) <= 0.1
    assert abs(f.roll_deg() - target.roll_deg) <= 0.1


def test_gyro_integration_alpha_1():
    for rate in (10.0, -10.0):
        p = ComplementaryFilter(1.0)
        r = ComplementaryFilter(1.0)
        for _ in range(50):
            p.update(0.0, 0.0, 1.0, rate, 0.0, DT)
            r.update(0.0, 0.0, 1.0, 0.0, rate, DT)
        assert abs(p.pitch_deg() - rate) <= 1e-9
        assert abs(p.roll_deg() - 0.0) <= 1e-9
        assert abs(r.roll_deg() - rate) <= 1e-9
        assert abs(r.pitch_deg() - 0.0) <= 1e-9


def test_gyro_signs_agree_with_accel():
    a = 20.0 * DEG_TO_RAD
    p = accel_tilt(-math.sin(a), 0.0, math.cos(a))
    r = accel_tilt(0.0, math.sin(a), math.cos(a))
    f = ComplementaryFilter(1.0)
    for _ in range(50):
        f.update(0.0, 0.0, 1.0, 20.0, 20.0, DT)
    assert abs(p.pitch_deg - 20.0) <= 1e-9
    assert abs(r.roll_deg - 20.0) <= 1e-9
    assert abs(f.pitch_deg() - p.pitch_deg) <= 1e-9
    assert abs(f.roll_deg() - r.roll_deg) <= 1e-9


def test_default_alpha_is_098():
    f = ComplementaryFilter()
    f.update(-0.5, 0.0, 0.8660254, 0.0, 0.0, DT)
    assert abs(f.pitch_deg() - 0.6) <= 1e-3
