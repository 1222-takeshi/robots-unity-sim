"""実行や描画をせず、合成した保存済み記録と画像を比較する。"""

import hashlib
import inspect
import json

import pytest

from so101_rl_env import runner_identity_storage as storage
from so101_rl_env.rollout_image_store import save_rollout_images
from so101_rl_env.rollout_record import load_record, save_record
from so101_rl_env.run_manifest import canonical_json_bytes
from so101_rl_env.runner_identity_report import runner_identity_report


def _state(steps=0):
    return dict(q=[0, 0, 0, 0, 0, 0.79], object_pos=[0.25, 0.05, 0.02],
                grasp_offset=[0.001, 0, 0], attached=False, lift_achieved=False,
                released=False, steps=steps, lift_streak=0)


def _save(root, name, payloads, task_id='task-001', images=None):
    images = images if images is not None else [(ref, None) for ref in payloads]
    steps = [
        dict(step=index, observation_image_ref=observation, post_action_image_ref=post_action,
             distance_before_m=0.125, distance_after_m=0.125,
             action_before_gate=[0, 0, 0, 0, 0, 0.03], applied_action=[0, 0, 0, 0, 0, 0.03],
             gate_suppressed=False, discarded_chunk_actions=0, grasp_event=False,
             release_event=False, attachment_transition='unchanged',
             state_after=_state(index + 1), terminated=False, truncated=index == len(images) - 1)
        for index, (observation, post_action) in enumerate(images)
    ]
    record = dict(
        schema_version=1, task_id=task_id, task_fingerprint='a' * 64,
        object_provenance={'sha256': 'c' * 64}, provenance={'seed': 7},
        gate_profile=dict(profile_label='暫定プロファイル', close_gate_radius_m=0.04,
                          gate_discard_chunk=False),
        initial_state=_state(), steps=steps, first_attachment_step=None,
        terminal=dict(success=False, failure_stage='grasp', steps=len(steps), lift_achieved=False,
                      object_pos=[0.25, 0.05, 0.02], placed_distance_m=None))
    entry = dict(record_path=root / f'{name}.json', image_directory=root / f'{name}-images')
    save_record(entry['record_path'], record)
    save_rollout_images(entry['image_directory'], record, payloads)
    return entry


def _walk(value):
    yield value
    if isinstance(value, dict):
        for key, item in value.items():
            yield key
            yield from _walk(item)
    elif isinstance(value, (list, tuple)):
        for item in value:
            yield from _walk(item)


def _report(recovery, evaluation, expected=('task-001',), keys=('seed',)):
    return storage.report_stored_runner_identity(
        recovery, evaluation, expected_task_ids=expected, provenance_condition_keys=keys)


def _entity(ref, payload):
    return dict(image_ref=ref, sha256=hashlib.sha256(payload).hexdigest(),
                size_bytes=len(payload))


def test_separate_identical_copies(tmp_path, monkeypatch):
    payloads = {'z': b'zz', 'a': b'a'}
    left, right = [_save(tmp_path, name, payloads) for name in ('left', 'right')]
    records = [load_record(entry['record_path']) for entry in (left, right)]
    keys = ['seed', 'checkpoint']
    expected = ['task-001']
    report = runner_identity_report(
        records[:1], records[1:], expected_task_ids=expected, provenance_condition_keys=keys)
    loaded, calls = [], []

    def _load(path):
        loaded.append(path)
        return load_record(path)

    def _compare(recovery, evaluation, **kwargs):
        assert kwargs['expected_task_ids'] is expected
        assert kwargs['provenance_condition_keys'] is keys
        calls.append((recovery, evaluation))
        return report

    monkeypatch.setattr(storage, 'load_record', _load)
    monkeypatch.setattr(storage, 'runner_identity_report', _compare)
    # 「..」を含む元のパスが読み込みに渡ることを確認する。
    left['record_path'] = left['image_directory'] / '..' / left['record_path'].name
    result = _report([left], [right], expected, keys)
    assert loaded == [str(entry['record_path']) for entry in (left, right)]
    assert calls == [(records[:1], records[1:])]
    assert result['runner_identity'] is report
    assert result['schema_version'] == 1
    source = dict(input_index=0, task_id='task-001', total_size_bytes=3,
                  record_sha256=hashlib.sha256(canonical_json_bytes(records[0])).hexdigest(),
                  images=[_entity(ref, payloads[ref]) for ref in ('a', 'z')])
    assert result['sources'] == dict(recovery=[source], evaluation=[source])
    assert result['image_comparisons'][0]['same_bytes_count'] == 2
    assert str(tmp_path) not in json.dumps(result)
    forbidden = {'verdict', 'pass', 'threshold', 'tolerance', 'complete', 'registrable'}
    values = list(_walk(result))
    assert not any(isinstance(value, (bytes, bytearray)) for value in values)
    assert not forbidden & {value for value in values if isinstance(value, str)}


def test_compares_common_steps_by_kind_and_keeps_extra_images(tmp_path):
    left = _save(tmp_path, 'left', {'same': b'l', 'a': b'a', 'post': b'p', 'extra': b'x'},
                 images=[('a', 'post'), ('same', None), ('a', None), ('extra', None)])
    right = _save(tmp_path, 'right', {'same': b'r', 'b': b'a', 'after': b'q'},
                  images=[('b', None), ('same', 'after'), ('b', None)])
    result = _report([left], [right])
    assert result['runner_identity']['tasks'][0]['missing_steps']['evaluation'] == [3]
    assert _entity('extra', b'x') in result['sources']['recovery'][0]['images']

    def row(step, kind, recovery, evaluation, same):
        return dict(step=step, kind=kind, recovery=recovery, evaluation=evaluation,
                    same_bytes=same)

    assert result['image_comparisons'] == [dict(
        task_id='task-001', compared_step_count=3, compared_image_count=3,
        same_bytes_count=2, different_bytes_count=1, recovery_only_count=1,
        evaluation_only_count=1, both_absent_count=1,
        images=[
            row(0, 'observation', _entity('a', b'a'), _entity('b', b'a'), True),
            row(0, 'post_action', _entity('post', b'p'), None, None),
            row(1, 'observation', _entity('same', b'l'), _entity('same', b'r'), False),
            row(1, 'post_action', None, _entity('after', b'q'), None),
            row(2, 'observation', _entity('a', b'a'), _entity('b', b'a'), True),
            row(2, 'post_action', None, None, None),
        ])]
    rows = result['image_comparisons'][0]['images']
    for route, ref in (('recovery', 'a'), ('evaluation', 'b')):
        rows[0][route]['size_bytes'] = 99
        assert rows[4][route] == _entity(ref, b'a')
        assert _entity(ref, b'a') in result['sources'][route][0]['images']


def test_expected_order_and_uncompared_sources(tmp_path):
    def save_route(prefix, ids):
        return [_save(tmp_path, f'{prefix}-{task}', {'a': b'a'}, task) for task in ids]

    recovery_ids = ['a', 'extra', 'b', 'one-sided']
    evaluation_ids = ['a', 'b', 'extra']
    result = _report(save_route('r', recovery_ids), save_route('e', evaluation_ids),
                     ['one-sided', 'b', 'missing', 'a'])
    assert [task['task_id'] for task in result['image_comparisons']] == ['b', 'a']
    for name, ids in (('recovery', recovery_ids), ('evaluation', evaluation_ids)):
        assert [(item['input_index'], item['task_id']) for item in
                result['sources'][name]] == list(enumerate(ids))
        assert result['runner_identity']['paths'][name]['unexpected_task_ids'] == ['extra']
    assert result['runner_identity']['paths']['evaluation']['missing_task_ids'] == [
        'one-sided', 'missing']


@pytest.mark.parametrize('key,alias,within,suffix', [
    ('record_path', 'same', False, ''), ('image_directory', 'same', False, ''),
    ('record_path', 'same', True, ''), ('image_directory', 'symlink', False, ''),
    ('record_path', 'hardlink', False, ''),
    ('record_path', 'hardlink', False, '/'), ('record_path', 'hardlink', False, '/.'),
    ('image_directory', 'symlink', False, '/'), ('image_directory', 'symlink', False, '/.'),
])
def test_aliases_are_rejected_before_loading(tmp_path, monkeypatch, key, alias, within, suffix):
    left, right = [_save(tmp_path, name, {'a': b'a'}) for name in ('left', 'right')]
    target = left[key]
    if alias == 'same':
        right[key] = target
    else:
        right[key] = tmp_path / 'alias.json'
        if alias == 'symlink':
            right[key].symlink_to(target)
        else:
            right[key].hardlink_to(target)
    if suffix:
        right[key] = f'{right[key]}{suffix}'

    def _unexpected_load(path):
        pytest.fail('重複の拒否より先に読み込みました')

    monkeypatch.setattr(storage, 'load_record', _unexpected_load)
    with pytest.raises(ValueError, match=f'{key} が重複'):
        _report([left, right], []) if within else _report([left], [right])


@pytest.mark.parametrize('damage,message', [
    ('bytes', '画像実体がマニフェストと不一致'),
    ('record', '記録の指紋がマニフェストと不一致'),
])
def test_load_errors_propagate(tmp_path, damage, message):
    left, right = [_save(tmp_path, name, {'a': b'a'}) for name in ('left', 'right')]
    if damage == 'bytes':
        (right['image_directory'] / 'a').write_bytes(b'b')
    else:
        record = load_record(right['record_path'])
        record['provenance']['seed'] += 1
        right['record_path'].write_bytes(canonical_json_bytes(record))
    with pytest.raises(ValueError, match=message):
        _report([left], [right])


def test_missing_paths_reach_loaders(tmp_path):
    entry = _save(tmp_path, 'one', {'a': b'a'})
    missing = tmp_path / 'missing'
    with pytest.raises(FileNotFoundError):
        _report([dict(entry, record_path=missing)], [])
    with pytest.raises(ValueError, match='保存先ディレクトリがありません'):
        _report([], [dict(entry, image_directory=missing)])


@pytest.mark.parametrize('entry', [
    {'record_path': 'r'}, {'steps': []},
    {'record_path': 'r', 'image_directory': 'i', 'record_sha256': 'a'},
])
def test_malformed_entry(entry):
    with pytest.raises(ValueError, match='entries'):
        _report([], [entry])


def test_duplicate_task_id_is_rejected_by_runner_report(tmp_path):
    entries = [_save(tmp_path, name, {'a': b'a'}) for name in ('first', 'second')]
    with pytest.raises(ValueError, match='recovery_records の task_id に重複'):
        _report(entries, [])


def test_empty_routes_and_signature():
    expected, keys = ['b', 'a'], ['seed', 'checkpoint']
    result = _report([], [], expected, keys)
    assert result['sources'] == dict(recovery=[], evaluation=[])
    assert result['image_comparisons'] == []
    assert result['runner_identity']['provenance_condition_keys'] == keys
    for summary in result['runner_identity']['paths'].values():
        assert summary['missing_task_ids'] == expected

    params = inspect.signature(storage.report_stored_runner_identity).parameters
    assert list(params) == [
        'recovery_entries', 'evaluation_entries', 'expected_task_ids', 'provenance_condition_keys']
    assert all(param.default is inspect.Parameter.empty for param in params.values())
    assert all(params[key].kind is inspect.Parameter.KEYWORD_ONLY
               for key in ('expected_task_ids', 'provenance_condition_keys'))
