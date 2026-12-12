"""照合済み位置の最近傍報告を、合成ファイルだけで検証する。"""

import hashlib
import inspect
import json
import math

import pytest

from so101_rl_env import discarded_tasks as dt
from so101_rl_env import final_position_check as fc
from so101_rl_env import position_reservations as pr
from so101_rl_env import verified_nearest_positions as vn
from so101_rl_env.exclusion_manifest import build_exclusion_manifest
from so101_rl_env.nearest_position_distances import nearest_distance_report

A, B, C = [0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 2.0, 0.0]
D, E, T = [0.0, 0.0, 3.0], [1.0, 0.0, 5.0], [9.0, 9.0, 9.0]


class _StrSubclass(str):
    pass


def _write(path, data):
    path.write_text(json.dumps(data), encoding='utf-8')
    return path


def _fixture(tmp_path, first=(A, B, B)):
    """出典 3 件（1 件は 0 行）・墓標台帳・予約 2 用途の呼び出し引数。"""
    paths, sources = {}, []
    for index, (name, positions) in enumerate(
            (('甲', first), ('乙', (B, C)), ('空', ()))):
        paths[name] = _write(
            tmp_path / f'source{index}.json',
            {'tasks': [{'block_pos': p} for p in positions]})
        sources.append({
            'source_id': name, 'path': paths[name], 'expected_key': 'tasks',
            'expected_sha256': hashlib.sha256(
                paths[name].read_bytes()).hexdigest(),
            'expected_rows': len(positions)})
    paths['墓標'] = tmp_path / 'discarded.json'
    dt.record_tasks(paths['墓標'], [
        {'task_id': 't', 'block_pos': T, 'origin': '合成', 'purpose': '確認'}])
    sources.append(dt.ledger_source(paths['墓標'], '墓標'))
    manifest = build_exclusion_manifest(sources)
    reservations = tmp_path / 'reservations.json'
    pr.reserve(reservations, [
        {'reservation_id': rid, 'purpose': purpose, 'group_id': group,
         'block_pos': position} for rid, purpose, group, position in (
             ('d', '用途一', 'd', D), ('e1', '用途二', '盤面', E),
             ('e2', '用途二', '盤面', E))], set())
    return {
        'manifest_path': _write(tmp_path / 'manifest.json', manifest),
        'reservations_path': reservations,
        'source_paths': paths,
        'discarded_source_id': '墓標',
        'disjoint_source_pairs': [('甲', '墓標')],
        'expected_counts': {
            'excluded_positions': len(manifest['positions']),
            'discarded_rows': 1,
            'reservation_rows': 3, 'reservation_positions': 2,
            'reservation_rows_by_purpose': {'用途一': 1, '用途二': 2},
            'reservation_positions_by_purpose': {'用途一': 1, '用途二': 1}},
        'query_label': '問い合わせ', 'reference_label': '参照',
        'query_source_ids': ['甲'], 'query_reservation_purposes': [],
        'reference_source_ids': ['乙'],
        'reference_reservation_purposes': ['用途一'],
        'axes': (0, 1, 2), 'metric': 'euclidean'}


def _report(arguments, **overrides):
    return vn.verified_nearest_position_report(**{**arguments, **overrides})


def _final_check(arguments):
    return fc.verify_final_positions(**{key: arguments[key] for key in (
        'manifest_path', 'reservations_path', 'source_paths',
        'discarded_source_id', 'disjoint_source_pairs', 'expected_counts')})


def test_report_links_verified_files_to_nearest_distances(tmp_path):
    arguments = _fixture(tmp_path)
    result = _report(arguments)
    assert set(result) == {'schema_version', 'final_check', 'query',
                           'reference', 'nearest'}
    assert result['schema_version'] == 1
    assert result['final_check'] == _final_check(arguments)
    assert result['query'] == {
        'label': '問い合わせ',
        'sources': [{'source_id': '甲', 'rows': 3, 'positions': 2}],
        'reservation_purposes': [], 'positions': 2, 'position_keys': [A, B]}
    assert result['reference'] == {
        'label': '参照',
        'sources': [{'source_id': '乙', 'rows': 2, 'positions': 2}],
        'reservation_purposes': [
            {'purpose': '用途一', 'rows': 1, 'positions': 1}],
        'positions': 3, 'position_keys': [D, C, B]}
    assert result['nearest'] == nearest_distance_report(
        [A, B], [D, C, B], query_label='問い合わせ', reference_label='参照',
        axes=(0, 1, 2), metric='euclidean')
    assert result['nearest']['sorted_distances'] == [0.0, 1.0]
    assert json.loads(json.dumps(result, allow_nan=False)) == result


def test_duplicate_rows_count_only_in_components(tmp_path):
    result = _report(
        _fixture(tmp_path), query_source_ids=[],
        query_reservation_purposes=['用途二'],
        reference_source_ids=['甲'], reference_reservation_purposes=[])
    assert result['query']['reservation_purposes'] == [
        {'purpose': '用途二', 'rows': 2, 'positions': 1}]
    assert result['reference']['sources'] == [
        {'source_id': '甲', 'rows': 3, 'positions': 2}]
    assert result['nearest']['query_rows'] == 1
    assert result['nearest']['reference_rows'] == 2
    assert result['nearest']['sorted_distances'] == [5.0]


def test_union_dedupes_positions_shared_within_a_side(tmp_path):
    result = _report(
        _fixture(tmp_path), query_source_ids=[],
        query_reservation_purposes=['用途二'],
        reference_source_ids=['甲', '乙'], reference_reservation_purposes=[])
    assert [s['positions'] for s in result['reference']['sources']] == [2, 2]
    assert result['reference']['positions'] == 3
    assert result['reference']['position_keys'] == [A, C, B]
    assert result['nearest']['reference_rows'] == 3


def test_position_shared_across_sides_is_observed(tmp_path):
    result = _report(_fixture(tmp_path), reference_reservation_purposes=[])
    assert result['nearest']['zero_distance_rows'] == 1
    assert result['nearest']['identical_key_rows'] == 1
    assert result['nearest']['rows'][1]['position'] == B
    assert result['nearest']['rows'][1]['identical_key'] is True


def test_unselected_components_are_excluded(tmp_path):
    result = _report(_fixture(tmp_path), reference_source_ids=[])
    # 乙の C、用途二の E、墓標の T はどちらの側にも現れない。
    assert result['query']['position_keys'] == [A, B]
    assert result['reference']['position_keys'] == [D]
    assert result['nearest']['reference_rows'] == 1


def test_discarded_source_is_used_only_when_selected(tmp_path):
    result = _report(_fixture(tmp_path), reference_source_ids=['墓標'],
                     reference_reservation_purposes=[])
    assert result['reference']['position_keys'] == [T]


def test_selection_order_and_empty_source_are_kept(tmp_path):
    result = _report(
        _fixture(tmp_path), query_source_ids=('乙', '空', '甲'),
        reference_source_ids=(),
        reference_reservation_purposes=('用途二', '用途一'))
    assert [s['source_id'] for s in result['query']['sources']] == [
        '乙', '空', '甲']
    assert result['query']['sources'][1] == {
        'source_id': '空', 'rows': 0, 'positions': 0}
    assert [p['purpose'] for p in
            result['reference']['reservation_purposes']] == ['用途二', '用途一']
    assert result['query']['position_keys'] == [A, C, B]
    assert result['reference']['position_keys'] == [D, E]


@pytest.mark.parametrize('overrides', [
    {'query_source_ids': ['空']},
    {'reference_source_ids': ['空'], 'reference_reservation_purposes': []},
])
def test_rejects_side_without_positions(tmp_path, overrides):
    with pytest.raises(ValueError, match='位置がありません'):
        _report(_fixture(tmp_path), **overrides)


@pytest.mark.parametrize('overrides, message', [
    ({'query_source_ids': ['無い']}, '未知の選択'),
    ({'reference_reservation_purposes': ['無い']}, '未知の選択'),
    ({'query_source_ids': ['甲', '甲']}, '重複のない'),
    ({'reference_reservation_purposes': ['用途一', '用途一']}, '重複のない'),
    ({'reference_source_ids': ['甲']}, '同じ出典'),
    ({'query_reservation_purposes': ['用途一']}, '同じ予約用途'),
    ({'query_source_ids': []}, '少なくとも一つ'),
    ({'reference_source_ids': [], 'reference_reservation_purposes': []},
     '少なくとも一つ'),
    ({'query_source_ids': '甲'}, 'query_source_ids'),
    ({'query_source_ids': {'甲'}}, 'query_source_ids'),
    ({'query_reservation_purposes': None}, 'query_reservation_purposes'),
    ({'reference_source_ids': [1]}, 'reference_source_ids'),
    ({'reference_source_ids': [['乙']]}, 'reference_source_ids'),
    ({'reference_reservation_purposes': ['']},
     'reference_reservation_purposes'),
    ({'query_source_ids': [_StrSubclass('甲')]}, 'query_source_ids'),
    ({'query_reservation_purposes': (_StrSubclass('用途二'),)},
     'query_reservation_purposes'),
    ({'reference_source_ids': [_StrSubclass('乙')]}, 'reference_source_ids'),
    ({'reference_reservation_purposes': [_StrSubclass('用途一')]},
     'reference_reservation_purposes'),
])
def test_rejects_invalid_selection(tmp_path, overrides, message):
    with pytest.raises(ValueError, match=message):
        _report(_fixture(tmp_path), **overrides)


def test_final_check_is_called_once_with_given_arguments(
        tmp_path, monkeypatch):
    arguments, calls = _fixture(tmp_path), []

    def spy(*args, **kwargs):
        calls.append((args, kwargs))
        return fc.verify_final_positions(*args, **kwargs)

    monkeypatch.setattr(vn, 'verify_final_positions', spy)
    _report(arguments)
    assert calls == [(
        (arguments['manifest_path'], arguments['reservations_path']),
        {key: arguments[key] for key in (
            'source_paths', 'discarded_source_id', 'disjoint_source_pairs',
            'expected_counts')})]


def test_final_check_rejections_propagate(tmp_path):
    arguments = _fixture(tmp_path)
    counts = {**arguments['expected_counts'], 'reservation_rows': 2}
    with pytest.raises(ValueError, match='件数が期待と一致しません'):
        _report(arguments, expected_counts=counts)
    # 選択していない出典同士の排他違反でも、照合全体が拒否される。
    with pytest.raises(ValueError, match='共有しています'):
        _report(arguments, disjoint_source_pairs=[('甲', '乙')])
    path = arguments['reservations_path']
    data = json.loads(path.read_text(encoding='utf-8'))
    data['tasks'][0]['block_pos'] = C
    _write(path, data)
    with pytest.raises(ValueError, match='除外対象と衝突'):
        _report(arguments)


@pytest.mark.parametrize('target, name', [
    ('manifest_path', 'manifest'), ('reservations_path', 'reservations')])
def test_rejects_file_changed_after_verification(
        tmp_path, monkeypatch, target, name):
    arguments = _fixture(tmp_path)

    def verify_then_change(*args, **kwargs):
        summary = fc.verify_final_positions(*args, **kwargs)
        # 内容として有効なままでも、バイト列が変われば拒否する。
        with arguments[target].open('a', encoding='utf-8') as out:
            out.write('\n')
        return summary

    monkeypatch.setattr(vn, 'verify_final_positions', verify_then_change)
    with pytest.raises(ValueError, match=f'{name}: 最終照合後に指紋'):
        _report(arguments)


@pytest.mark.parametrize('target', ['manifest_path', 'reservations_path'])
def test_positions_come_from_the_hash_checked_bytes(
        tmp_path, monkeypatch, target):
    arguments = _fixture(tmp_path)
    path = arguments[target]
    if target == 'manifest_path':
        other = tmp_path / 'other'
        other.mkdir()
        replacement = _fixture(other, first=(A, C))[target].read_bytes()
    else:
        data = json.loads(path.read_text(encoding='utf-8'))
        data['tasks'][0]['block_pos'] = [0.0, 0.0, 7.0]
        replacement = json.dumps(data).encode('utf-8')
    original, replaced = path.read_bytes(), []
    assert replacement != original

    def read_then_replace(read_path, name):
        content = fc._read(read_path, name)
        if read_path == path:
            path.write_bytes(replacement)
            replaced.append(name)
        return content

    # 照合モジュール内の読み込みは変えず、照合後の読み直しだけを差し替える。
    monkeypatch.setattr(vn, '_read', read_then_replace)
    result = _report(arguments)
    assert replaced and path.read_bytes() == replacement
    assert result['query']['position_keys'] == [A, B]
    assert result['reference']['position_keys'] == [D, C, B]


def test_selections_changed_during_verification_are_ignored(
        tmp_path, monkeypatch):
    arguments = _fixture(tmp_path)
    names = ('query_source_ids', 'query_reservation_purposes',
             'reference_source_ids', 'reference_reservation_purposes')
    expected = _report(arguments)

    def verify_then_mutate(*args, **kwargs):
        summary = fc.verify_final_positions(*args, **kwargs)
        for name in names:
            arguments[name][:] = ['無い', '無い']
        return summary

    monkeypatch.setattr(vn, 'verify_final_positions', verify_then_mutate)
    assert _report(arguments) == expected
    assert all(arguments[name] == ['無い', '無い'] for name in names)


def test_sources_are_not_read_again_after_verification(tmp_path, monkeypatch):
    arguments = _fixture(tmp_path)

    def verify_then_remove(*args, **kwargs):
        summary = fc.verify_final_positions(*args, **kwargs)
        for path in arguments['source_paths'].values():
            path.unlink()
        return summary

    monkeypatch.setattr(vn, 'verify_final_positions', verify_then_remove)
    assert _report(arguments)['query']['position_keys'] == [A, B]


def test_labels_axes_and_metric_are_passed_through(tmp_path):
    arguments = _fixture(tmp_path)
    only_d = {'reference_source_ids': []}
    full = _report(arguments, **only_d)['nearest']
    assert full['sorted_distances'] == pytest.approx([3.0, math.sqrt(10)])
    flat = _report(arguments, axes=(0, 1), query_label='別名',
                   reference_label='別の参照', **only_d)
    assert flat['nearest']['sorted_distances'] == [0.0, 1.0]
    assert flat['nearest']['identical_key_rows'] == 0
    assert flat['nearest']['axes'] == [0, 1]
    assert (flat['query']['label'], flat['reference']['label']) == (
        flat['nearest']['query_label'], flat['nearest']['reference_label']
    ) == ('別名', '別の参照')


@pytest.mark.parametrize('overrides, message', [
    ({'metric': 'manhattan'}, 'euclidean'),
    ({'axes': ()}, 'axes'),
    ({'query_label': ' '}, 'query_label'),
])
def test_nearest_report_rejections_propagate(tmp_path, overrides, message):
    with pytest.raises(ValueError, match=message):
        _report(_fixture(tmp_path), **overrides)


def test_position_keys_normalize_negative_zero(tmp_path):
    result = _report(_fixture(tmp_path, first=([-0.0, 0.0, 0.0], B)))
    assert result['query']['position_keys'] == [A, B]
    assert math.copysign(1.0, result['query']['position_keys'][0][0]) == 1.0


def test_every_argument_is_required():
    parameters = inspect.signature(
        vn.verified_nearest_position_report).parameters
    assert all(p.default is p.empty for p in parameters.values())
    assert [name for name, p in parameters.items()
            if p.kind is p.KEYWORD_ONLY] == [
        'source_paths', 'discarded_source_id', 'disjoint_source_pairs',
        'expected_counts', 'query_label', 'reference_label',
        'query_source_ids', 'query_reservation_purposes',
        'reference_source_ids', 'reference_reservation_purposes', 'axes',
        'metric']
