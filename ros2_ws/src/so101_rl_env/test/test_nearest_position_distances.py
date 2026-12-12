"""最近傍距離分布を、実出典・登録値を含まない合成位置で検証する。"""

import json

import pytest

from so101_rl_env.exclusion_manifest import excluded_position_keys
from so101_rl_env.nearest_position_distances import nearest_distance_report


def _report(query=None, reference=None, **overrides):
    settings = {'query_label': '合成の問い合わせ',
                'reference_label': '合成の参照',
                'axes': (0, 1, 2), 'metric': 'euclidean'}
    settings.update(overrides)
    return nearest_distance_report(
        [[0.0, 0.0, 0.0]] if query is None else query,
        [[0.3, 0.4, 0.0]] if reference is None else reference, **settings)


def test_distances_rows_and_summary():
    report = _report([[0.0, 0.0, 0.0], [1.0, 0.0, 0.0]],
                     [[0.3, 0.4, 0.0], [1.0, 0.0, 0.0]])
    # 行は入力順、生の距離はソート済みでも返す。分位点や合否は無い。
    assert [r['distance'] for r in report['rows']] == pytest.approx(
        [0.5, 0.0])
    assert report['rows'][0]['nearest_reference'] == [0.3, 0.4, 0.0]
    assert report['sorted_distances'] == pytest.approx([0.0, 0.5])
    assert (report['min_distance'], report['max_distance'],
            report['mean_distance']) == pytest.approx((0.0, 0.5, 0.25))
    assert report['zero_distance_rows'] == report['identical_key_rows'] == 1
    assert not {'passed', 'threshold', 'quantiles'} & set(report)
    assert json.loads(json.dumps(report, allow_nan=False)) == report
    assert _report(reference=[[1.0, 2.0, 2.0]])['sorted_distances'] == [3.0]


def test_axes_are_explicit_and_zero_is_not_identity():
    # 水平だけなら高さ違いは距離 0 だが、3 成分キーは同一ではない。
    report = _report(reference=[[0.0, 0.0, 5.0], [0.3, 0.4, 0.0]],
                     axes=(1, 0))
    assert report['axes'] == [0, 1]
    assert report['sorted_distances'] == [0.0]
    assert report['zero_distance_rows'] == 1
    assert report['identical_key_rows'] == 0
    assert _report(reference=[[0.0, 0.0, 5.0]],
                   axes=(2,))['sorted_distances'] == [5.0]


def test_duplicate_rows_are_kept_and_counted():
    report = _report([[0.0, 0.0, 0.0]] * 2, [[0.3, 0.4, 0.0]] * 3)
    assert (report['query_rows'], report['query_positions'],
            report['reference_rows'],
            report['reference_positions']) == (2, 1, 3, 1)
    assert report['sorted_distances'] == pytest.approx([0.5, 0.5])
    # 平均は一意位置単位（1.5）ではなく重複込みの行単位。
    rows = _report([[0.0, 0.0, 0.0]] * 2 + [[3.0, 0.0, 0.0]],
                   [[0.0, 0.0, 0.0]])
    assert rows['mean_distance'] == 1.0


def test_tie_does_not_depend_on_reference_order():
    for reference in ([[1.0, 0.0, 0.0], [-1.0, 0.0, 0.0]],
                      [[-1.0, 0.0, 0.0], [1.0, 0.0, 0.0]]):
        row = _report(reference=reference)['rows'][0]
        assert row['nearest_reference'] == [-1.0, 0.0, 0.0]
        assert row['tied_reference_positions'] == 2
    # 部分軸で代表が同一キーでなくても、同一キーの事実は行に残る。
    row = _report(reference=[[0.0, 0.0, -1.0], [0.0, 0.0, 0.0]],
                  axes=(0, 1))['rows'][0]
    assert row['nearest_reference'] == [0.0, 0.0, -1.0]
    assert row['identical_key'] is True
    assert row['tied_reference_positions'] == 2


def test_positions_use_the_existing_rounded_key():
    # 小数 9 桁丸めで同一キーになる位置は、距離も同一性も 0 件側にそろう。
    report = _report([[0.1000000004, 0.0, 0.0]], [[0.1, 0.0, 0.0]])
    assert report['sorted_distances'] == [0.0]
    assert report['identical_key_rows'] == 1
    assert report['coordinates'] == 'position_key'
    assert report['rows'][0]['position'] == [0.1, 0.0, 0.0]
    # -0.0 と 0.0 で指紋は揺れず、集合が変われば指紋も変わる。
    assert (_report([[-0.0, 0.0, 0.0]])['query_sha256']
            == _report()['query_sha256'] != _report(
                [[1.0, 0.0, 0.0]])['query_sha256'])
    # 丸めで溢れない範囲の大きな距離でも平均を出せる。
    big = _report([[1e299, 0.0, 0.0]] * 2, [[0.0, 0.0, 0.0]])
    assert big['mean_distance'] == 1e299


def test_reference_can_come_from_an_exclusion_manifest():
    keys = excluded_position_keys({'schema_version': 1, 'positions': [
        {'position': [0.3, 0.4, 0.0]}, {'position': [2.0, 0.0, 0.0]}]})
    report = _report(reference=[list(k) for k in sorted(keys)])
    assert report['reference_positions'] == 2
    assert report['sorted_distances'] == pytest.approx([0.5])


@pytest.mark.parametrize('missing', ['query_label', 'reference_label',
                                     'axes', 'metric'])
def test_no_implicit_settings(missing):
    settings = {'query_label': 'q', 'reference_label': 'r',
                'axes': (0, 1, 2), 'metric': 'euclidean'}
    del settings[missing]
    with pytest.raises(TypeError):
        nearest_distance_report([[0.0, 0.0, 0.0]], [[1.0, 0.0, 0.0]],
                                **settings)


@pytest.mark.parametrize('query,reference,overrides', [
    ([], None, {}),
    (None, [], {}),
    ('位置', None, {}),
    ([[0.0, 0.0]], None, {}),
    ([[0.0, 0.0, float('nan')]], None, {}),
    ([[0.0, 0.0, float('inf')]], None, {}),
    ([[True, 0.0, 0.0]], None, {}),
    ([[1e308, 0.0, 0.0]], [[-1e308, 0.0, 0.0]], {}),
    ([[1.5e308, 1.5e308, 0.0]], [[0.0, 0.0, 0.0]], {}),
    (None, '位置', {}),
    (None, [[0.0, 0.0]], {}),
    (None, [[0.0, 0.0, float('nan')]], {}),
    (None, [[True, 0.0, 0.0]], {}),
    (None, None, {'axes': ()}),
    (None, None, {'axes': (0, 0)}),
    (None, None, {'axes': (3,)}),
    (None, None, {'axes': (-1,)}),
    (None, None, {'axes': (True,)}),
    (None, None, {'axes': '01'}),
    (None, None, {'metric': 'manhattan'}),
    (None, None, {'metric': None}),
    (None, None, {'query_label': ' '}),
    (None, None, {'reference_label': None}),
])
def test_invalid_inputs_are_rejected(query, reference, overrides):
    with pytest.raises(ValueError):
        _report(query, reference, **overrides)
