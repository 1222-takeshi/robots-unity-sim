import math
import os

import pytest
import yaml

from so101_joint_commander import joints

HERE = os.path.dirname(os.path.abspath(__file__))
CONFIG = os.path.join(HERE, '..', 'config')

URDF_SNIPPET = """<?xml version="1.0"?>
<robot name="t">
  <joint name="shoulder_pan" type="revolute"><limit lower="-1.91986" upper="1.91986" effort="10" velocity="10"/></joint>
  <joint name="fixed_one" type="fixed"/>
  <joint name="gripper" type="revolute"><limit lower="-0.174533" upper="1.74533" effort="10" velocity="10"/></joint>
</robot>
"""


def test_table_matches_joint_csv_degrees():
    deg = {n: tuple(round(math.degrees(v), 2) for v in lim) for n, lim in joints.DEFAULT_LIMITS.items()}
    assert deg['shoulder_pan'] == (-110.0, 110.0)
    assert deg['elbow_flex'] == (-96.83, 96.83)
    assert deg['wrist_roll'] == (-157.21, 162.79)
    assert deg['gripper'] == (-10.0, 100.0)
    assert set(joints.DEFAULT_LIMITS) == set(joints.JOINT_NAMES)


def test_clamp():
    assert joints.clamp('shoulder_pan', 0.5) == (0.5, False)
    assert joints.clamp('shoulder_pan', 3.0) == (1.91986, True)
    assert joints.clamp('wrist_roll', -3.0) == (-2.74385, True)
    with pytest.raises(KeyError):
        joints.clamp('nope', 0.0)


def test_normalize_list_and_dict():
    t = joints.normalize_target([0, 0.1, 0.2, 0.3, 0.4, 0.5])
    assert t['gripper'] == 0.5
    t = joints.normalize_target({'elbow_flex': 1})
    assert t == {'elbow_flex': 1.0}
    t = joints.normalize_target([0.2, 0.3], ['gripper', 'shoulder_pan'])
    assert joints.ordered(t) == (['shoulder_pan', 'gripper'], [0.3, 0.2])


@pytest.mark.parametrize('bad', [
    [],
    {},
    [0.0] * 5,
    {'foo': 0.0},
    {'gripper': float('nan')},
    {'gripper': float('inf')},
])
def test_normalize_rejects(bad):
    with pytest.raises(ValueError):
        joints.normalize_target(bad)


def test_clamp_target_reports_names():
    out, clamped = joints.clamp_target({'gripper': 2.0, 'elbow_flex': 0.1})
    assert out == {'gripper': 1.74533, 'elbow_flex': 0.1}
    assert clamped == ['gripper']


def test_load_limits_from_urdf(tmp_path):
    p = tmp_path / 'r.urdf'
    p.write_text(URDF_SNIPPET)
    lim = joints.load_limits_from_urdf(str(p))
    assert lim == {'shoulder_pan': (-1.91986, 1.91986), 'gripper': (-0.174533, 1.74533)}


def test_sequence_validation():
    steps = joints.load_sequence({'hold_s': 1.5, 'steps': [{'positions': {'gripper': 0.2}}]})
    assert steps[0]['hold_s'] == 1.5 and steps[0]['raw'] is False
    with pytest.raises(ValueError):
        joints.load_sequence({'steps': []})
    with pytest.raises(ValueError):
        joints.load_sequence({'steps': [{'positions': {'gripper': 0.2}, 'hold_s': 0}]})
    with pytest.raises(ValueError):
        joints.load_sequence([1, 2])


@pytest.mark.parametrize('hold', [float('inf'), float('-inf'), float('nan'), -1.0])
def test_non_finite_or_negative_hold_is_rejected(hold):
    with pytest.raises(ValueError, match='hold_s'):
        joints.load_sequence({'steps': [{'positions': {'gripper': 0.2}, 'hold_s': hold}]})
    with pytest.raises(ValueError, match='hold_s'):
        joints.load_sequence({'hold_s': hold, 'steps': [{'positions': {'gripper': 0.2}}]})


@pytest.mark.parametrize('name', ['targets_steps.yaml', 'targets_poses.yaml', 'targets_hold.yaml', 'targets_limits.yaml', 'targets_names.yaml'])
def test_shipped_sequences_load(name):
    with open(os.path.join(CONFIG, name)) as f:
        steps = joints.load_sequence(yaml.safe_load(f))
    for s in steps:
        if s['raw']:
            continue
        _, clamped = joints.clamp_target(s['positions'])
        assert clamped == [], f"{s['name']} is outside the joint limits"


def test_unknown_names_only_with_raw_names():
    with pytest.raises(ValueError):
        joints.normalize_target({'foo': 1.0, 'gripper': 0.1})
    t = joints.normalize_target({'foo': 1.0, 'gripper': 0.1}, allow_unknown=True)
    assert t == {'foo': 1.0, 'gripper': 0.1}
    out, clamped = joints.clamp_target({'foo': 9.0, 'gripper': 9.0})
    assert out == {'foo': 9.0, 'gripper': 1.74533} and clamped == ['gripper']
    names, pos = joints.ordered({'foo': 1.0, 'gripper': 0.1, 'elbow_flex': 0.2})
    assert names == ['elbow_flex', 'gripper', 'foo']


def test_ordered_keep_order():
    names, pos = joints.ordered({'gripper': 0.3, 'shoulder_pan': 0.1}, keep_order=True)
    assert names == ['gripper', 'shoulder_pan'] and pos == [0.3, 0.1]
    names, _ = joints.ordered({'gripper': 0.3, 'shoulder_pan': 0.1})
    assert names == ['shoulder_pan', 'gripper']


def test_duplicate_joint_names_rejected():
    with pytest.raises(ValueError):
        joints.normalize_target([0.1, 0.2], ['gripper', 'gripper'])


def test_sequence_profile_and_options():
    steps = joints.load_sequence({'criteria_profile': 'hold', 'steps': [
        {'positions': {'foo': 1.0}, 'raw_names': True, 'keep_order': True}]})
    assert steps[0]['profile'] == 'hold' and steps[0]['raw_names'] and steps[0]['keep_order']
    assert joints.load_sequence({'steps': [{'positions': {'gripper': 0.1}}]})[0]['profile'] == 'step'
    with pytest.raises(ValueError):
        joints.load_sequence({'criteria_profile': 'E9', 'steps': [{'positions': {'gripper': 0.1}}]})
    with pytest.raises(ValueError):
        joints.load_sequence({'steps': [{'positions': {}}]})
    with pytest.raises(ValueError):   # raw_names なしで知らない名前
        joints.load_sequence({'steps': [{'positions': {'foo': 1.0}}]})


def test_resolve_limits(tmp_path):
    p = tmp_path / 'r.urdf'
    body = ''.join(f'<joint name="{n}" type="revolute"><limit lower="{lo}" upper="{hi}" effort="1" velocity="1"/></joint>'
                   for n, (lo, hi) in joints.DEFAULT_LIMITS.items())
    p.write_text(f'<robot name="t">{body}</robot>')
    lim, warns = joints.resolve_limits(str(p))
    assert lim == joints.DEFAULT_LIMITS and warns == []
    p.write_text('<robot name="t"><joint name="gripper" type="revolute"><limit lower="0" upper="1"/></joint></robot>')
    with pytest.raises(ValueError):
        joints.resolve_limits(str(p))
    lim, warns = joints.resolve_limits('')
    assert lim == joints.DEFAULT_LIMITS and 'not found' in warns[0]


def test_resolve_limits_warns_and_uses_urdf_when_table_differs(tmp_path):
    p = tmp_path / 'r.urdf'
    limits = dict(joints.DEFAULT_LIMITS)
    limits['elbow_flex'] = (-1.5, 1.5)   # 表（±1.69）と食い違う
    body = ''.join(f'<joint name="{n}" type="revolute"><limit lower="{lo}" upper="{hi}" effort="1" velocity="1"/></joint>'
                   for n, (lo, hi) in limits.items())
    p.write_text(f'<robot name="t">{body}</robot>')
    lim, warns = joints.resolve_limits(str(p))
    assert lim['elbow_flex'] == (-1.5, 1.5)          # URDF が優先
    assert lim['gripper'] == joints.DEFAULT_LIMITS['gripper']
    assert len(warns) == 1 and warns[0].startswith('elbow_flex:') and 'differ' in warns[0]
    # 1e-6 以内の違いは警告しない
    limits['elbow_flex'] = (-1.69 + 1e-8, 1.69)
    body = ''.join(f'<joint name="{n}" type="revolute"><limit lower="{lo}" upper="{hi}" effort="1" velocity="1"/></joint>'
                   for n, (lo, hi) in limits.items())
    p.write_text(f'<robot name="t">{body}</robot>')
    assert joints.resolve_limits(str(p))[1] == []


def test_clock_start_watch():
    w = joints.ClockStartWatch(10.0)
    assert w.update(0, 100.0) is False         # 最初の観測
    assert w.update(0, 109.9) is False         # 時計が止まっているが、まだ時間内
    assert w.update(0, 110.0) is True          # 進まないまま 10 s
    w = joints.ClockStartWatch(10.0)
    w.update(0, 100.0)
    assert w.update(5_000_000, 101.0) is False  # 進んだ
    assert w.update(5_000_000, 500.0) is False  # その後に止まっても（一時停止）異常にしない
    assert joints.ClockStartWatch(0).update(0, 0.0) is False
    off = joints.ClockStartWatch(0)
    off.update(0, 0.0)
    assert off.update(0, 1e9) is False          # timeout 0 は無効


def test_limits_sequence_covers_both_sides():
    with open(os.path.join(CONFIG, 'targets_limits.yaml')) as f:
        steps = joints.load_sequence(yaml.safe_load(f))
    raw = [s for s in steps if s['raw']]
    assert len(raw) == 12
    for j in joints.JOINT_NAMES:
        lo, hi = joints.DEFAULT_LIMITS[j]
        vals = [s['positions'][j] for s in raw if j in s['positions'] and s['positions'][j] not in (0.0,)]
        assert any(abs(v - (hi + 0.2)) < 1e-4 for v in vals) and any(abs(v - (lo - 0.2)) < 1e-4 for v in vals)


def test_names_sequence_has_unknown_and_reversed_order():
    with open(os.path.join(CONFIG, 'targets_names.yaml')) as f:
        steps = joints.load_sequence(yaml.safe_load(f))
    assert any('foo' in s['positions'] and s['raw_names'] for s in steps)
    rev = steps[0]
    names, _ = joints.ordered(rev['positions'], rev['keep_order'])
    assert names == list(reversed(joints.JOINT_NAMES))


def test_load_sequence_ignores_the_criteria_key():
    steps = joints.load_sequence({'criteria': {'coverage_max_gap_s': 0.2}, 'steps': [{'positions': {'gripper': 0.1}}]})
    assert len(steps) == 1
