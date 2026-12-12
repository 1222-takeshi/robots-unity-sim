"""合成データで1タスク1状態と明示設定に基づく集計を確かめる。"""

from copy import deepcopy

import pytest

from so101_rl_env.recovery_harvest_summary import (
    summarize_recovery_harvest)

PAIRS = [{'target_color': 'c1', 'zone_color': 'c2'},
         {'target_color': 'c2', 'zone_color': 'c1'}]


def _frames():
    return [{'segment': 's1', 'slots': 2, 'subtypes': ['a', 'b']},
            {'segment': 's2', 'slots': 1, 'subtypes': ['x']}]


def _row(index, **patch):
    row = {'task_id': f't{index}', 'segment': 's1', 'subtype': 'a',
           'target_color': 'c1', 'zone_color': 'c2', 'placement': 'p1',
           'harvest_step': index, 'disposition': 'adopted',
           'drop_reason': None, 'episode_id': f'e{index}'}
    row.update(patch)
    return row


def _run(rows, frames=None, pairs=PAIRS, placements=('p1', 'p2'),
         reasons=('teacher', 'invalid')):
    return summarize_recovery_harvest(
        _frames() if frames is None else frames, pairs, placements,
        reasons, rows)


def test_counts_shortage_zero_cells_and_drops_stay_in_segment():
    rows = [_row(0),
            _row(1, subtype='b', placement='p2',
                 disposition='dropped', drop_reason='teacher',
                 episode_id=None),
            _row(2, harvest_step=None, disposition='dropped',
                 drop_reason='invalid', episode_id=None)]
    before = deepcopy(rows)
    first, second = _run(iter(rows))
    assert (first['classified'], first['harvested'], first['adopted'],
            first['dropped'], first['shortage']) == (3, 2, 1, 2, 1)
    assert first['by_subtype']['b'] == {
        'classified': 1, 'adopted': 0, 'dropped': 1}
    assert first['by_placement']['p2']['dropped'] == 1
    assert first['by_color_pair'][0]['classified'] == 3
    assert first['dropped_by_reason'] == {'teacher': 1, 'invalid': 1}
    assert first['by_color_pair'][1] == dict(
        PAIRS[1], classified=0, adopted=0, dropped=0)
    # s1 の不足は s2 の枠で埋まらず、空区間もゼロで残る。
    assert (second['classified'], second['shortage']) == (0, 1)
    assert second['by_subtype']['x']['classified'] == 0
    assert rows == before


@pytest.mark.parametrize('rows', [
    [_row(0), _row(0, harvest_step=9, episode_id='other')],
    [_row(0), _row(1, episode_id='e0')],
    [_row(0, segment='unknown')],
    [_row(0, subtype='x')],  # 他区間のサブ種別
    [_row(0, zone_color='c1')],
    [_row(0, placement='unknown')],
    [_row(0, harvest_step=None)],
    [_row(0, harvest_step=True)],
    [_row(0, drop_reason='teacher')],
    [_row(0, disposition='dropped', episode_id=None)],
    [_row(0, disposition='dropped', drop_reason='unknown',
          episode_id=None)],
    [_row(0, disposition='dropped', drop_reason=['teacher'],
          episode_id=None)],
    [_row(0, disposition='dropped', drop_reason='teacher')],
    [_row(0, disposition='pending')],
    [_row(0, disposition=['adopted'])],
    [_row(0), _row(0, segment='s2', subtype='x', episode_id='o')],
    [_row(0, extra=1)],
    [_row(0), _row(1), _row(2)],  # 枠2を超える採用
])
def test_inconsistent_records_are_rejected(rows):
    with pytest.raises(ValueError):
        _run(rows)


@pytest.mark.parametrize('patch', [
    {'frames': []},
    {'frames': _frames() + _frames()[:1]},
    {'frames': [{'segment': 's1', 'slots': True, 'subtypes': ['a']}]},
    {'frames': [{'segment': 's1', 'slots': 1, 'subtypes': ['a', 'a']}]},
    {'frames': [{'segment': 's1', 'slots': 1, 'subtypes': {'a'}}]},
    {'pairs': PAIRS + PAIRS[:1]},
    {'pairs': []},
    {'placements': ('p1', 'p1')},
    {'reasons': ()},
])
def test_explicit_configuration_is_validated(patch):
    with pytest.raises(ValueError):
        _run([], **patch)


def test_no_defaults_for_configuration():
    with pytest.raises(TypeError):
        summarize_recovery_harvest(_frames(), PAIRS, ('p1',), ('r',))
