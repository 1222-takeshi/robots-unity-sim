import math

import pytest
import yaml

from so101_hardware import calibration
from helpers import TEMPLATE, joints


def test_template_loads_and_is_marked_uncalibrated():
    js, meta = calibration.load(TEMPLATE)
    assert [j.name for j in js] == [
        'shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex',
        'wrist_roll', 'gripper']
    assert [j.servo_id for j in js] == [1, 2, 3, 4, 5, 6]
    assert meta == {'baudrate': 1000000, 'calibrated': False}
    assert 'テンプレート' in open(TEMPLATE).read().splitlines()[0]


def test_ticks_rad_conversion():
    j = joints()[0]
    assert j.to_rad(2048) == 0.0
    assert j.to_rad(3072) == pytest.approx(math.pi / 2)
    assert j.to_ticks(math.pi / 2) == 3072
    assert j.to_ticks(0.0) == 2048


def test_direction_and_offset():
    j = calibration.JointCalibration('x', 1, 1000, -1, -3.0, 3.0)
    assert j.to_rad(1000 + 1024) == pytest.approx(-math.pi / 2)
    assert j.to_ticks(-math.pi / 2) == 2024
    assert j.to_ticks(j.to_rad(1500)) == 1500


def test_to_ticks_clamps_to_range_and_to_ticks_bounds():
    j = calibration.JointCalibration('x', 1, 2048, 1, -0.5, 0.5)
    assert j.to_ticks(10.0) == j.to_ticks(0.5) and j.to_ticks(-10.0) == j.to_ticks(-0.5)
    wide = calibration.JointCalibration('x', 1, 1000, 1, -6.0, 6.0)
    assert wide.to_ticks(-6.0) == 0 and wide.to_ticks(6.0) == 4095  # 1000 + 6*651.9 > 4095


def _base():
    return yaml.safe_load(open(TEMPLATE))


@pytest.fixture
def calibration_file(tmp_path):
    template = open(TEMPLATE).read()
    flag = 'calibrated: false\n'
    assert flag.rstrip('\n') in template.splitlines()
    path = tmp_path / 'calibration.yaml'

    def write(value):
        replacement = '' if value is None else f'calibrated: {value}\n'
        path.write_text(template.replace(flag, replacement, 1))
        return path

    return write


@pytest.mark.parametrize(('value', 'expected'), [
    ('true', True), ('false', False), (None, False),
])
def test_load_accepts_boolean_or_omitted_calibrated(calibration_file, value, expected):
    _, meta = calibration.load(calibration_file(value))
    assert meta['calibrated'] is expected


@pytest.mark.parametrize('value', ['"false"', '"true"', '1', '0', 'null'])
def test_load_rejects_non_boolean_calibrated(calibration_file, value):
    with pytest.raises(ValueError, match='calibrated'):
        calibration.load(calibration_file(value))


@pytest.mark.parametrize('mutate', [
    lambda d: d.update(joints=[]),
    lambda d: d.pop('joints'),
    lambda d: d['joints'][0].update(id=0),
    lambda d: d['joints'][0].update(id=300),
    lambda d: d['joints'][0].update(direction=2),
    lambda d: d['joints'][0].update(offset_ticks=5000),
    lambda d: d['joints'][0].update(min_rad=1.0, max_rad=-1.0),
    lambda d: d['joints'][0].update(min_rad=float('nan')),
    lambda d: d['joints'][1].update(id=1),                 # ID の重複
    lambda d: d['joints'][1].update(name='shoulder_pan'),  # 名前の重複
    lambda d: d['joints'][0].pop('offset_ticks'),
])
def test_invalid_calibration_is_rejected(mutate):
    d = _base()
    mutate(d)
    with pytest.raises(ValueError):
        calibration.parse(d)
