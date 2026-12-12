import fcntl
import hashlib
import inspect
import os

import pytest

from so101_rl_env import detached_run, run_manifest
from so101_rl_env.detached_resource_observation import (
    detached_resource_observation)
from so101_rl_env.resource_observation_report import (
    resource_observation_report)

# 実プロセスは起こさない。実行記録は手で書き、実行中はロック保持で表す。


def _attempt(tmp_path, name, outcome='completed', **record):
    output_dir = tmp_path / name
    output_dir.mkdir()
    run_manifest.write_manifest(output_dir / detached_run.RUN_RECORD, record)
    (output_dir / detached_run.LAUNCH_LOCK).touch()
    return {'attempt_id': name, 'shard_id': 'a', 'outcome': outcome,
            'resumed_from_attempt_id': None, 'render_seconds': None,
            'output_dir': output_dir}


def _state_file(tmp_path, name, data):
    path = tmp_path / name
    path.write_bytes(data)
    return {'file_id': name, 'shard_id': 'a', 'path': path}


def _inputs(attempts=(), state_files=()):
    return {'concurrency': 1, 'render_backend': 'synthetic-backend',
            'expected_shard_ids': ['a'], 'resource_samples': [],
            'attempts': list(attempts), 'state_files': list(state_files)}


def _full(tmp_path):
    return _inputs([_attempt(tmp_path, 'one', state='finished')],
                   [_state_file(tmp_path, 'f', b'x')])


def test_derives_detached_states_from_records_and_locks(tmp_path):
    done = _attempt(tmp_path, 'done', state='finished', exit_code=3,
                    started_utc='t0', ended_utc='t1', command=['x'], pid=1)
    gone = _attempt(tmp_path, 'gone', 'incomplete', state='running')
    live = _attempt(tmp_path, 'live', 'incomplete', state='running')
    with (live['output_dir'] / detached_run.LAUNCH_LOCK).open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        result = detached_resource_observation(**_inputs([done, gone, live]))
    # exit_code が非 0 でも outcome は明示のまま。command と pid は返さない。
    assert result['detached'][0] == {
        'attempt_id': 'done', 'shard_id': 'a', 'outcome': 'completed', 'state': 'finished',
        'exit_code': 3, 'started_utc': 't0', 'ended_utc': 't1',
        'observed': 'finished'}
    assert result['detached'][1] == {
        'attempt_id': 'gone', 'shard_id': 'a', 'outcome': 'incomplete', 'state': 'running',
        'exit_code': None, 'started_utc': None, 'ended_utc': None,
        'observed': 'supervisor_gone'}
    assert result['detached'][2]['observed'] == 'running'
    resources = result['resources']
    assert resources['attempts']['detached_state_counts'] == {
        'running': 1, 'finished': 1, 'supervisor_gone': 1}
    assert resources['attempts']['outcome_counts']['completed'] == 1
    assert set(result) == {
        'schema_version', 'resources', 'detached', 'state_file_entities'}
    assert result['schema_version'] == 1


def test_sizes_and_digests_come_from_file_contents_in_input_order(tmp_path):
    files = [_state_file(tmp_path, 'z', b'12345'),
             _state_file(tmp_path, 'empty', b'')]
    link = tmp_path / 'link'
    link.symlink_to(_state_file(tmp_path, 'target', b'abc')['path'])
    files.append({'file_id': 'link', 'shard_id': 'a', 'path': str(link)})
    result = detached_resource_observation(**_inputs(state_files=files))
    assert result['state_file_entities'] == [
        {'file_id': name, 'shard_id': 'a', 'size_bytes': len(data),
         'sha256': hashlib.sha256(data).hexdigest()}
        for name, data in (('z', b'12345'), ('empty', b''), ('link', b'abc'))]
    # 集計は実体から導いた値で既存報告を呼んだ結果そのもの。
    assert result['resources'] == resource_observation_report(
        concurrency=1, render_backend='synthetic-backend',
        expected_shard_ids=['a'], resource_samples=[], shard_attempts=[],
        state_files=[
            {'file_id': name, 'shard_id': 'a', 'bytes': size}
            for name, size in (('z', 5), ('empty', 0), ('link', 3))])


def test_every_argument_is_keyword_only_without_default():
    parameters = inspect.signature(detached_resource_observation).parameters
    assert list(parameters) == list(_inputs())
    assert all(p.kind is p.KEYWORD_ONLY and p.default is p.empty
               for p in parameters.values())


@pytest.mark.parametrize('change', [
    lambda i: i.update(attempts={}),
    lambda i: i.update(state_files='f'),
    lambda i: i.update(attempts=[None]),
    lambda i: i['attempts'][0].update(detached_state='finished'),
    lambda i: i['attempts'][0].pop('outcome'),
    lambda i: i['attempts'][0].update(output_dir=1),
    lambda i: i['attempts'][0].update(output_dir=''),
    lambda i: i['state_files'][0].update(bytes=1),
    lambda i: i['state_files'][0].pop('path'),
    lambda i: i['state_files'][0].update(path=b'f'),
])
def test_shape_errors_are_rejected_before_any_status_call(
        tmp_path, monkeypatch, change):
    inputs = _full(tmp_path)
    change(inputs)
    monkeypatch.setattr(detached_run, 'status',
                        lambda path: pytest.fail('status was called'))
    with pytest.raises(ValueError):
        detached_resource_observation(**inputs)


@pytest.mark.parametrize('key', ['attempts', 'state_files'])
@pytest.mark.parametrize('through_link', [False, True])
def test_same_entity_twice_is_rejected(tmp_path, key, through_link):
    inputs = _full(tmp_path)
    path_key = 'output_dir' if key == 'attempts' else 'path'
    again = dict(inputs[key][0])
    if through_link:
        link = tmp_path / 'alias'
        link.symlink_to(again[path_key])
        again[path_key] = link
    inputs[key].append(again)
    with pytest.raises(ValueError, match='同じ実体'):
        detached_resource_observation(**inputs)


@pytest.mark.parametrize('kind', ['missing', 'directory', 'fifo', 'loop'])
def test_state_file_must_be_a_regular_file(tmp_path, kind):
    path = tmp_path / kind
    if kind == 'directory':
        path.mkdir()
    elif kind == 'fifo':
        os.mkfifo(path)
    elif kind == 'loop':
        path.symlink_to(path)
    files = [{'file_id': 'f', 'shard_id': 'a', 'path': path}]
    with pytest.raises(ValueError):
        detached_resource_observation(**_inputs(state_files=files))


@pytest.mark.parametrize('content', [None, '{', '[]'])
def test_missing_or_unreadable_record_names_the_attempt(tmp_path, content):
    attempt = _attempt(tmp_path, 'broken-one')
    record = attempt['output_dir'] / detached_run.RUN_RECORD
    if content is None:
        record.unlink()
    else:
        record.write_text(content, encoding='utf-8')
    with pytest.raises(ValueError, match='broken-one'):
        detached_resource_observation(**_inputs([attempt]))


@pytest.mark.parametrize('change', [
    lambda i: i.update(concurrency=0),
    lambda i: i['attempts'][0].update(shard_id='unknown'),
    lambda i: i['attempts'][0].update(outcome='failed'),
    lambda i: i['state_files'][0].update(shard_id='unknown'),
])
def test_value_validation_of_the_report_propagates(tmp_path, change):
    inputs = _full(tmp_path)
    change(inputs)
    with pytest.raises(ValueError):
        detached_resource_observation(**inputs)
