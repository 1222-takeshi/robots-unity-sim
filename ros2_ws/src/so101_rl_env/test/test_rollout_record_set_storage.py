"""合成した記録と画像を実保存し、読み戻しの生観測を検査する。"""

from copy import deepcopy
import hashlib
import inspect

import pytest

from so101_rl_env.rollout_image_store import save_rollout_images
from so101_rl_env.rollout_record import load_record, save_record
from so101_rl_env.rollout_record_set_report import report_rollout_record_set
from so101_rl_env.rollout_record_set_storage import report_stored_rollout_record_set


def _state(steps=0):
    return dict(q=[0, 0, 0, 0, 0, 0.79], object_pos=[0.25, 0.05, 0.02],
                grasp_offset=[0.001, 0, 0], attached=False, lift_achieved=False,
                released=False, steps=steps, lift_streak=0)


def _row(index, observation, post_action, *, last):
    return dict(step=index, observation_image_ref=observation,
                post_action_image_ref=post_action, distance_before_m=0.125,
                distance_after_m=0.125, action_before_gate=[0, 0, 0, 0, 0, 0.03],
                applied_action=[0, 0, 0, 0, 0, 0.03], gate_suppressed=False,
                discarded_chunk_actions=0, grasp_event=False, release_event=False,
                attachment_transition='unchanged', state_after=_state(index + 1),
                terminated=False, truncated=last)


def _record(task_id, images):
    """images は step ごとの (観測参照, 行動直後参照または None)。"""
    count = len(images)
    rows = [_row(index, observation, post_action, last=index == count - 1)
            for index, (observation, post_action) in enumerate(images)]
    return dict(
        schema_version=1, task_id=task_id, task_fingerprint='a' * 64,
        object_provenance={'sha256': 'c' * 64}, provenance={'seed': 7},
        gate_profile=dict(profile_label='暫定プロファイル', close_gate_radius_m=0.04,
                          gate_discard_chunk=False),
        initial_state=_state(), steps=rows, first_attachment_step=None,
        terminal=dict(success=False, failure_stage='grasp', steps=count, lift_achieved=False,
                      object_pos=[0.25, 0.05, 0.02], placed_distance_m=None))


def _save(root, name, payloads, task_id='task-001', images=None):
    """記録と画像を保存して entry を返す。images 省略時は参照ごとに1 step。"""
    record = _record(task_id, images or tuple((ref, None) for ref in payloads))
    entry = dict(record_path=root / f'{name}.json', image_directory=root / f'{name}-images')
    save_record(entry['record_path'], record)
    save_rollout_images(entry['image_directory'], record, payloads)
    return entry


def _report(entries, expected_task_ids=('task-001',)):
    return report_stored_rollout_record_set(entries, expected_task_ids=expected_task_ids)


def _sha(value):
    return hashlib.sha256(value).hexdigest()


def test_empty_entries():
    result = _report([], ['b', 'a'])
    assert result == dict(
        schema_version=1,
        record_set=report_rollout_record_set([], expected_task_ids=['b', 'a']),
        image_entities=[], cross_record_image_entities=[])
    assert result['record_set']['task_ids']['missing_expected_task_ids'] == ['b', 'a']


def test_id_differences_and_duplicates_pass_through_to_record_set(tmp_path):
    entries = [_save(tmp_path, 'first', {'a.png': b'a'}, 'extra'),
               _save(tmp_path, 'copy', {'a.png': b'a'}, 'extra'),
               _save(tmp_path, 'other', {'b.png': b'b'}, 'extra')]
    result = _report(entries, ['absent'])
    records = [load_record(entry['record_path']) for entry in entries]
    assert result['record_set'] == report_rollout_record_set(records,
                                                             expected_task_ids=['absent'])
    task_ids = result['record_set']['task_ids']
    assert task_ids['missing_expected_task_ids'] == ['absent']
    assert task_ids['unexpected_task_ids'] == ['extra']
    assert task_ids['duplicate_task_ids'] == [dict(task_id='extra', input_indices=[0, 1, 2])]


def test_image_entities_are_sorted_and_count_shared_references_once(tmp_path):
    payloads = {'z.png': b'zzz', 'a.png': b'a', 'm/n.png': b'mn'}
    entry = _save(tmp_path, 'one', payloads,
                  images=(('z.png', 'z.png'), ('m/n.png', 'a.png'), ('a.png', 'z.png')))
    result = _report([entry])
    assert result['image_entities'] == [dict(
        input_index=0, task_id='task-001',
        images=[dict(image_ref=ref, sha256=_sha(payloads[ref]), size_bytes=len(payloads[ref]))
                for ref in ('a.png', 'm/n.png', 'z.png')],
        total_size_bytes=6)]
    assert result['cross_record_image_entities'] == []


def test_cross_record_entities_compare_bytes(tmp_path):
    entries = [
        _save(tmp_path, 'c', {'same.png': b'same', 'diff.png': b'1', 'only-c.png': b'c'}, 'c'),
        _save(tmp_path, 'a', {'diff.png': b'222', 'same.png': b'same'}, 'a'),
        _save(tmp_path, 'b', {'diff.png': b'1', 'only-b.png': b'b'}, 'b'),
    ]
    result = _report(entries, ['a', 'b', 'c'])

    def _found(index, task_id, value):
        return dict(input_index=index, task_id=task_id, sha256=_sha(value),
                    size_bytes=len(value))

    assert result['cross_record_image_entities'] == [
        dict(image_ref='diff.png', distinct_sha256=sorted([_sha(b'1'), _sha(b'222')]),
             same_bytes=False,
             occurrences=[_found(0, 'c', b'1'), _found(1, 'a', b'222'), _found(2, 'b', b'1')]),
        dict(image_ref='same.png', distinct_sha256=[_sha(b'same')], same_bytes=True,
             occurrences=[_found(0, 'c', b'same'), _found(1, 'a', b'same')]),
    ]
    assert [item['input_index'] for item in result['image_entities']] == [0, 1, 2]
    assert [item['task_id'] for item in result['image_entities']] == ['c', 'a', 'b']
    assert [item['total_size_bytes'] for item in result['image_entities']] == [6, 7, 2]


def test_cross_record_entities_sort_references_and_digests(tmp_path):
    entries = [_save(tmp_path, 'one', {'z.png': b'2'}),
               _save(tmp_path, 'two', {'a.png': b'a', 'z.png': b'1'}),
               _save(tmp_path, 'three', {'a.png': b'a'})]
    # 指紋の初出順が昇順と食い違うデータであること。
    assert _sha(b'2') > _sha(b'1')
    cross = _report(entries)['cross_record_image_entities']
    assert [item['image_ref'] for item in cross] == ['a.png', 'z.png']
    assert cross[1]['same_bytes'] is False
    assert cross[1]['distinct_sha256'] == sorted([_sha(b'1'), _sha(b'2')])


@pytest.mark.parametrize('damage, message', [
    (lambda entry: (entry['image_directory'] / 'a.png').write_bytes(b'changed'),
     '画像実体がマニフェストと不一致'),
    (lambda entry: (entry['image_directory'] / 'extra.png').write_bytes(b'x'), '過不足'),
    (lambda entry: entry['record_path'].write_bytes(b'{'), 'Expecting'),
])
def test_damaged_storage_raises_without_partial_result(tmp_path, damage, message):
    entries = [_save(tmp_path, 'good', {'a.png': b'a'}),
               _save(tmp_path, 'bad', {'a.png': b'a'})]
    damage(entries[1])
    with pytest.raises(ValueError, match=message):
        _report(entries)


def test_swapped_image_directories_are_rejected(tmp_path):
    first = _save(tmp_path, 'first', {'a.png': b'a'}, 'first')
    second = _save(tmp_path, 'second', {'a.png': b'a'}, 'second')
    first['image_directory'], second['image_directory'] = (
        second['image_directory'], first['image_directory'])
    with pytest.raises(ValueError, match='task_id が記録と不一致'):
        _report([first, second])


def test_missing_record_file_propagates(tmp_path):
    entry = dict(record_path=tmp_path / 'none.json', image_directory=tmp_path / 'none')
    with pytest.raises(FileNotFoundError):
        _report([entry])


@pytest.mark.parametrize('key', ['record_path', 'image_directory'])
@pytest.mark.parametrize('alias', ['same', 'dotdot', 'symlink'])
def test_rejects_duplicate_paths_before_loading(tmp_path, monkeypatch, key, alias):
    first = _save(tmp_path, 'first', {'a.png': b'a'})
    second = _save(tmp_path, 'second', {'a.png': b'a'})
    target = first[key]
    if alias == 'dotdot':
        (tmp_path / 'sub').mkdir()
        second[key] = tmp_path / 'sub' / '..' / target.name
    elif alias == 'symlink':
        second[key] = tmp_path / 'link'
        second[key].symlink_to(target)
    else:
        second[key] = str(target)

    def _unexpected_load(path):
        pytest.fail('重複の拒否より先に読み込みました')

    monkeypatch.setattr('so101_rl_env.rollout_record_set_storage.load_record', _unexpected_load)
    with pytest.raises(ValueError, match=f'{key} が重複'):
        _report([first, second])


@pytest.mark.parametrize('key', ['record_path', 'image_directory'])
def test_rejects_symlink_loop(tmp_path, key):
    entry = _save(tmp_path, 'one', {'a.png': b'a'})
    entry[key] = tmp_path / 'loop'
    entry[key].symlink_to(entry[key])
    with pytest.raises(ValueError, match=f'{key} のシンボリックリンクが循環'):
        _report([entry])


def test_entries_changed_during_loading_do_not_affect_result(tmp_path, monkeypatch):
    entries = [_save(tmp_path, 'first', {'a.png': b'a'}, 'first'),
               _save(tmp_path, 'second', {'b.png': b'b'}, 'second')]
    expected = _report(entries)

    def _load_and_rewrite(path):
        entries[1].update(record_path=tmp_path / 'none.json', image_directory=tmp_path / 'none')
        return load_record(path)

    monkeypatch.setattr('so101_rl_env.rollout_record_set_storage.load_record', _load_and_rewrite)
    assert _report(entries) == expected
    assert entries[1]['record_path'] == tmp_path / 'none.json'


@pytest.mark.parametrize('as_type', [str, lambda path: path])
def test_symlinked_image_directory_is_rejected(tmp_path, as_type):
    entry = _save(tmp_path, 'one', {'a.png': b'a'})
    link = tmp_path / 'link'
    link.symlink_to(entry['image_directory'])
    entry['image_directory'] = as_type(link)
    with pytest.raises(ValueError, match='保存先ディレクトリがありません'):
        _report([entry])


@pytest.mark.parametrize('entries', [
    None, 'entries', {}, iter([]),
    [None], [('r.json', 'images')], [{}],
    [dict(record_path='r.json')], [dict(image_directory='images')],
    [dict(record_path='r.json', image_directory='images', extra=1)],
])
def test_rejects_invalid_entry_shapes(entries):
    with pytest.raises(ValueError, match='entries'):
        _report(entries)


@pytest.mark.parametrize('key', ['record_path', 'image_directory'])
@pytest.mark.parametrize('value', ['', 1, 1.5, None, b'path'])
def test_rejects_invalid_path_values(key, value):
    entry = dict(record_path='r.json', image_directory='images')
    entry[key] = value
    with pytest.raises(ValueError, match=key):
        _report([entry])


def test_accepts_tuples_and_string_paths_without_mutating_inputs(tmp_path):
    entries = [_save(tmp_path, 'one', {'a.png': b'a'})]
    expected = ['task-001', 'task-002']
    original = deepcopy((entries, expected))
    result = _report(entries, expected)
    assert (entries, expected) == original
    strings = tuple({key: str(value) for key, value in entry.items()} for entry in entries)
    assert _report(strings, tuple(expected)) == result


def test_all_arguments_are_required():
    parameters = inspect.signature(report_stored_rollout_record_set).parameters
    assert list(parameters) == ['entries', 'expected_task_ids']
    assert all(item.default is inspect.Parameter.empty for item in parameters.values())
    assert parameters['expected_task_ids'].kind is inspect.Parameter.KEYWORD_ONLY
    with pytest.raises(TypeError, match='expected_task_ids'):
        report_stored_rollout_record_set([])


def _walk(value):
    """入れ子の全キーと全値を返す。"""
    yield value
    if isinstance(value, dict):
        for key, item in value.items():
            yield key
            yield from _walk(item)
    elif isinstance(value, (list, tuple)):
        for item in value:
            yield from _walk(item)


def test_output_has_no_bytes_or_judgement_keys(tmp_path):
    entries = [_save(tmp_path, 'one', {'a.png': b'a'}),
               _save(tmp_path, 'two', {'a.png': b'b'})]
    found = list(_walk(_report(entries)))
    assert not any(isinstance(item, (bytes, bytearray)) for item in found)
    forbidden = {'valid', 'is_valid', 'ok', 'complete', 'completed', 'pass', 'passed',
                 'success', 'status', 'verdict', 'registrable', 'accepted'}
    assert not forbidden & {key for item in found if isinstance(item, dict) for key in item}
