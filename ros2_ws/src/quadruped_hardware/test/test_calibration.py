import copy
import math

import pytest
import yaml

from quadruped_hardware import calibration
from helpers import TEMPLATE, joints

# 変換の期待値は実機ファームウェア（quadruped_nano.ino）の式から:
#   servo_deg = 90 + direction * deg(rad) + offset、pulse 500 µs = 0°、2500 µs = 180°
#   counts = round(pulse_us * 4096 * 50 / 1_000_000)
CENTER_COUNTS = 307    # 1500 µs（90°）
KNEE_CENTER_COUNTS = 250    # 膝は knee_offset -25° が効いて 65° → 約 1222 µs
ONE_COUNT_RAD = math.radians(180.0 / 2000.0 * (20000.0 / 4096.0))   # 1 カウントぶんの角度


def test_template_has_the_firmware_channel_assignment():
    js = joints()
    assert [j.name for j in js] == [
        'fl_hip_pitch', 'fl_knee', 'fr_hip_pitch', 'fr_knee',
        'rl_hip_pitch', 'rl_knee', 'rr_hip_pitch', 'rr_knee']
    assert [j.channel for j in js] == [0, 1, 2, 3, 4, 5, 6, 7]   # 股 0/2/4/6、膝 1/3/5/7


def test_template_is_not_calibrated():
    _, meta = calibration.load(TEMPLATE)
    assert meta['calibrated'] is False


def test_center_counts():
    js = {j.name: j for j in joints()}
    assert js['fl_hip_pitch'].to_counts(0.0) == CENTER_COUNTS
    assert js['fl_knee'].to_counts(0.0) == KNEE_CENTER_COUNTS   # knee_offset_deg が膝だけに効く
    assert js['fl_hip_pitch'].offset_deg == 0.0
    assert js['fl_knee'].offset_deg == -25.0


def test_round_trip_within_one_count():
    for j in joints():
        for rad in (-1.0, -0.3, 0.0, 0.25, 0.9):
            if j.min_rad <= rad <= j.max_rad:
                assert j.to_rad(j.to_counts(rad)) == pytest.approx(rad, abs=ONE_COUNT_RAD)


def test_direction_reverses_the_conversion():
    data = yaml.safe_load(open(TEMPLATE))
    data['joints'][0]['direction'] = -1
    j = calibration.parse(data)[0]
    assert j.to_counts(0.5) < CENTER_COUNTS
    assert j.to_rad(j.to_counts(0.5)) == pytest.approx(0.5, abs=ONE_COUNT_RAD)


def test_clamp_and_contains():
    j = joints()[0]
    assert j.clamp(10.0) == j.max_rad
    assert j.to_counts(10.0) == j.to_counts(j.max_rad)
    assert j.contains(0.0) and not j.contains(3.0)


def test_parse_rejects_duplicate_channel_and_bad_direction():
    data = yaml.safe_load(open(TEMPLATE))
    dup = copy.deepcopy(data)
    dup['joints'][1]['channel'] = 0
    with pytest.raises(ValueError):
        calibration.parse(dup)
    bad = copy.deepcopy(data)
    bad['joints'][0]['direction'] = 2
    with pytest.raises(ValueError):
        calibration.parse(bad)
    empty = copy.deepcopy(data)
    empty['joints'] = []
    with pytest.raises(ValueError):
        calibration.parse(empty)
