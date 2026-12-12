"""描画・推論を動かさず、合成した記録と不透明バイト列で検査する。"""

import hashlib
import json

import pytest

from so101_rl_env.rollout_image_store import (
    MANIFEST_NAME, SCHEMA_VERSION, load_rollout_images, save_rollout_images)
from so101_rl_env.rollout_record import build_record
from so101_rl_env.run_manifest import canonical_json_bytes

_SHARED = 'frames/obs-0'          # 拡張子なし。ステップ間で共有する
_AFTER = 'after.blob'             # 行動直後と次ステップ観測で共有する
_FINAL = 'final.dat'
_IMAGES = {_SHARED: b'\x00\x01shared', _AFTER: b'after', _FINAL: b'\xff'}


def _state(steps=0, *, grip=0.79, attached=False, released=False, lifted=False):
    return dict(q=[1 / 3, 0, 0, 0, 0, grip], object_pos=[0.25, 0.05, 0.02],
                grasp_offset=[0.001, 0, 0], attached=attached, lift_achieved=lifted,
                released=released, steps=steps, lift_streak=0)


def _row(state, observation, post_action, *, transition='unchanged', grasp=False,
         release=False):
    return dict(step=state['steps'] - 1, observation_image_ref=observation,
                post_action_image_ref=post_action, distance_before_m=0.01,
                distance_after_m=0.01, action_before_gate=[0, 0, 0, 0, 0, 0.03],
                applied_action=[0, 0, 0, 0, 0, 0.03], gate_suppressed=False,
                discarded_chunk_actions=0, grasp_event=grasp, release_event=release,
                attachment_transition=transition, state_after=state,
                terminated=release, truncated=False)


def _record():
    final = _state(3, grip=0.19, released=True, lifted=True)
    rows = [_row(_state(1), _SHARED, None),
            _row(_state(2, grip=0.81, attached=True), _SHARED, _AFTER,
                 transition='attached', grasp=True),
            _row(final, _AFTER, _FINAL, transition='detached', release=True)]
    return build_record(
        task_id='task-001', task_fingerprint='a' * 64, provenance={'seed': 7},
        object_provenance={'sha256': 'b' * 64},
        gate_profile=dict(profile_label='暫定プロファイル', close_gate_radius_m=None,
                          gate_discard_chunk=False),
        initial_state=_state(), steps=rows, first_attachment_step=1,
        terminal=dict(success=True, failure_stage=None, steps=3, lift_achieved=True,
                      object_pos=final['object_pos'], placed_distance_m=0.01))


def _saved(tmp_path):
    directory = tmp_path / 'images'
    save_rollout_images(directory, _record(), dict(_IMAGES))
    return directory


def _rewrite_manifest(directory, change):
    path = directory / MANIFEST_NAME
    data = json.loads(path.read_bytes())
    change(data)
    path.write_text(json.dumps(data), encoding='utf-8')


def test_round_trip_with_shared_and_missing_refs(tmp_path):
    record, directory = _record(), tmp_path / 'images'
    # bytearray も受け、読み戻しは bytes。共有参照の実体は1つだけ。
    save_rollout_images(directory, record, dict(_IMAGES, **{_AFTER: bytearray(b'after')}))
    loaded = load_rollout_images(directory, record)
    assert loaded == _IMAGES and all(type(v) is bytes for v in loaded.values())
    expected = {
        'schema_version': SCHEMA_VERSION, 'task_id': 'task-001',
        'record_sha256': hashlib.sha256(canonical_json_bytes(record)).hexdigest(),
        'images': {ref: {'sha256': hashlib.sha256(value).hexdigest(),
                         'size_bytes': len(value)} for ref, value in _IMAGES.items()}}
    assert (directory / MANIFEST_NAME).read_bytes() == canonical_json_bytes(expected)


def test_existing_directory_or_file_is_not_overwritten(tmp_path):
    directory = _saved(tmp_path)
    before = {p.relative_to(directory).as_posix(): p.read_bytes()
              for p in directory.rglob('*') if p.is_file()}
    with pytest.raises(FileExistsError):
        save_rollout_images(directory, _record(), {ref: b'x' for ref in _IMAGES})
    assert {p.relative_to(directory).as_posix(): p.read_bytes()
            for p in directory.rglob('*') if p.is_file()} == before
    occupied = tmp_path / 'occupied'
    occupied.write_bytes(b'keep')
    with pytest.raises(FileExistsError):
        save_rollout_images(occupied, _record(), dict(_IMAGES))
    assert occupied.read_bytes() == b'keep'
    for name, target in (('link', directory), ('broken', tmp_path / 'absent')):
        (tmp_path / name).symlink_to(target)
        with pytest.raises(FileExistsError):
            save_rollout_images(tmp_path / name, _record(), dict(_IMAGES))


@pytest.mark.parametrize('images', [
    {_SHARED: b'a', _AFTER: b'b'},                                   # 参照欠落
    dict(_IMAGES, extra=b'x'),                                       # 余分な参照
    dict(_IMAGES, **{_FINAL: b''}),                                 # 空のバイト列
    dict(_IMAGES, **{_FINAL: 'text'}),                              # バイト列でない
    dict(_IMAGES, **{_FINAL: None}),
    [('frames/obs-0', b'a')],                                        # 対応でない
])
def test_invalid_images_leave_nothing(tmp_path, images):
    directory = tmp_path / 'images'
    with pytest.raises(ValueError):
        save_rollout_images(directory, _record(), images)
    assert not directory.exists()


@pytest.mark.parametrize('ref', [
    '/abs.bin', '../escape.bin', 'frames/../escape.bin', 'frames//a.bin',
    'frames/./a.bin', 'frames/', 'frames\\a.bin', 'a\x01b.bin', 'a\x7fb.bin',
    MANIFEST_NAME, MANIFEST_NAME.upper(), MANIFEST_NAME + '/a.bin', '',
])
def test_unsafe_reference_leaves_nothing(tmp_path, ref):
    record = _record()
    record['steps'][0]['observation_image_ref'] = ref
    directory = tmp_path / 'images'
    with pytest.raises(ValueError):
        save_rollout_images(directory, record, dict(_IMAGES, **{ref: b'x'}))
    assert not directory.exists()


@pytest.mark.parametrize('first,second', [
    ('a', 'a/b.bin'), ('A.bin', 'a.bin'), ('Frames/a.bin', 'frames/b.bin'),
])
def test_filesystem_collision_leaves_nothing(tmp_path, first, second):
    record = _record()
    record['steps'][0]['observation_image_ref'] = first
    record['steps'][1]['observation_image_ref'] = second
    directory = tmp_path / 'images'
    with pytest.raises(ValueError):
        save_rollout_images(directory, record,
                            {first: b'a', second: b'b', _AFTER: b'c', _FINAL: b'd'})
    assert not directory.exists()


def test_invalid_record_leaves_nothing(tmp_path):
    directory = tmp_path / 'images'
    with pytest.raises(ValueError):
        save_rollout_images(directory, dict(_record(), steps=[]), dict(_IMAGES))
    assert not directory.exists()


@pytest.mark.parametrize('damage', ['same_size', 'longer', 'deleted', 'extra',
                                    'nested_extra', 'empty_dir'])
def test_tampered_store_is_rejected(tmp_path, damage):
    directory = _saved(tmp_path)
    if damage == 'same_size':
        (directory / _AFTER).write_bytes(b'AFTER')
    elif damage == 'longer':
        (directory / _AFTER).write_bytes(b'after!')
    elif damage == 'deleted':
        (directory / _SHARED).unlink()
    elif damage == 'extra':
        (directory / 'extra.bin').write_bytes(b'x')
    elif damage == 'nested_extra':
        (directory / 'frames' / 'extra.bin').write_bytes(b'x')
    elif damage == 'empty_dir':
        (directory / 'spare').mkdir()
    with pytest.raises(ValueError):
        load_rollout_images(directory, _record())


def test_symlinked_file_is_rejected_even_with_same_content(tmp_path):
    directory = _saved(tmp_path)
    outside = tmp_path / 'outside'
    outside.write_bytes(_IMAGES[_AFTER])
    (directory / _AFTER).unlink()
    (directory / _AFTER).symlink_to(outside)
    with pytest.raises(ValueError, match='通常のファイル'):
        load_rollout_images(directory, _record())


def test_failed_write_leaves_nothing(tmp_path):
    record = _record()
    record['steps'][0]['observation_image_ref'] = 'a' * 300
    directory = tmp_path / 'images'
    with pytest.raises(OSError):
        save_rollout_images(directory, record,
                            {'a' * 300: b'a', _SHARED: b'b', _AFTER: b'c', _FINAL: b'd'})
    assert not directory.exists()


@pytest.mark.parametrize('change', [
    lambda r: r.update(provenance={'seed': 8}),       # 指紋だけ変わる別記録
    lambda r: r.update(task_id='task-002'),
])
def test_other_record_is_rejected(tmp_path, change):
    directory, record = _saved(tmp_path), _record()
    change(record)
    with pytest.raises(ValueError):
        load_rollout_images(directory, record)


@pytest.mark.parametrize('change', [
    lambda d: d.update(schema_version=2),
    lambda d: d.update(schema_version=True),
    lambda d: d.update(extra=1),
    lambda d: d.pop('task_id'),
    lambda d: d.update(record_sha256='c' * 64),
    lambda d: d.update(record_sha256=d['record_sha256'].upper()),
    lambda d: d.update(task_id='task-002'),
    lambda d: d['images'].pop(_FINAL),
    lambda d: d['images'].update(extra={'sha256': 'c' * 64, 'size_bytes': 1}),
    lambda d: d['images'][_FINAL].update(size_bytes=0),
    lambda d: d['images'][_FINAL].update(size_bytes=True),
    lambda d: d['images'][_FINAL].update(sha256='c' * 64),
    lambda d: d['images'][_FINAL].update(extra=1),
])
def test_tampered_manifest_is_rejected(tmp_path, change):
    directory = _saved(tmp_path)
    _rewrite_manifest(directory, change)
    with pytest.raises(ValueError):
        load_rollout_images(directory, _record())


@pytest.mark.parametrize('payload,message', [
    ('duplicate', '重複'), ('NaN', '非有限'), ('1e999', '非有限'),
    ('Infinity', '非有限')])
def test_manifest_is_read_as_strict_json(tmp_path, payload, message):
    directory = _saved(tmp_path)
    path = directory / MANIFEST_NAME
    text = path.read_text(encoding='utf-8')
    if payload == 'duplicate':
        text = '{"task_id":"task-001",' + text[1:]
    else:
        text = text.replace('"schema_version":1', f'"schema_version":{payload}')
    path.write_text(text, encoding='utf-8')
    with pytest.raises(ValueError, match=message):
        load_rollout_images(directory, _record())


def test_load_rejects_unsafe_reference_and_missing_directory(tmp_path):
    record = _record()
    record['steps'][0]['observation_image_ref'] = '../escape.bin'
    # 不在の保存先でも、読み取りより先に参照の安全検査で落ちる。
    with pytest.raises(ValueError, match='要素があります'):
        load_rollout_images(tmp_path / 'absent', record)
    with pytest.raises(ValueError):
        load_rollout_images(tmp_path / 'absent', _record())
