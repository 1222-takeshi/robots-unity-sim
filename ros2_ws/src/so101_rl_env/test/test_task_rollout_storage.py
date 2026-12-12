"""合成タスクと偽物の環境で、ロールアウトの実行から保存までを検査する。"""

from inspect import Parameter, signature
from unittest.mock import Mock

import pytest

from so101_rl_env import task_rollout_storage
from so101_rl_env.rollout_image_store import load_rollout_images
from so101_rl_env.rollout_record import load_record
from so101_rl_env.task_rollout_storage import run_and_save_task_rollout
from so101_rl_env.task_rollout_wiring import run_task_rollout


def _inputs(root):
    environment = Mock()
    environment.full_state.side_effect = lambda: dict(
        q=[0.0] * 6, object_pos=[0.25, 0.05, 0.02], grasp_offset=[0, 0, 0],
        attached=False, lift_achieved=False, released=False,
        steps=environment.step.call_count, lift_streak=0)
    environment.distance_m.return_value = 0.05
    environment.step.return_value = dict(terminated=False, truncated=True, grasp_event=False)
    return dict(
        record_path=root / 'record.json', image_directory=root / 'images',
        task=dict(color='red', zone_color='blue', template_id='train_p3',
                  block_pos=[0.25, 0.05, 0.02]),
        task_id='fake', object_provenance={'source': 'fake'},
        input_features={'observation.images.camera1': None},
        default_template_id='train_p1', language='ja', action_mode='delta',
        infer=Mock(return_value=[0.125] * 6), provenance={},
        gate_profile=dict(profile_label='fake', close_gate_radius_m=None,
                          gate_discard_chunk=False),
        max_steps=1, capture_post_action_image=True, environment=environment,
        render=Mock(side_effect=lambda kind, step, state: dict(
            image_bytes=kind.encode(), rendered=('fake image', (0.0,) * 6))),
        apply_gate=lambda action, distance, profile: dict(
            applied_action=action, suppressed=False, discarded_chunk_actions=0),
        image_reference=lambda kind, step: f'{kind}/{step}.bin',
        judge=lambda final, ever_attached: dict(
            success=False, failure_stage='grasp', steps=final['steps'],
            lift_achieved=final['lift_achieved'],
            object_pos=final['object_pos'], placed_distance_m=None))


def _assert_rejected_before_run(options, match):
    with pytest.raises(ValueError, match=match):
        run_and_save_task_rollout(**options)
    assert options['environment'].mock_calls == []
    options['infer'].assert_not_called()
    options['render'].assert_not_called()


def test_saved_files_match_the_run(tmp_path, monkeypatch):
    options = _inputs(tmp_path)
    # 既定になりがちな値を避け、全引数がそのまま渡ることを確かめる。
    options.update(language='en', max_steps=7, capture_post_action_image=False)
    run = Mock(wraps=run_task_rollout)
    monkeypatch.setattr(task_rollout_storage, 'run_task_rollout', run)
    context, record = run_and_save_task_rollout(**options)
    run.assert_called_once_with(**{k: v for k, v in options.items() if k not in
                                   ('record_path', 'image_directory')})
    assert context['template_id'] == 'train_p3'
    assert load_record(options['record_path']) == record
    images = load_rollout_images(options['image_directory'], record)
    assert images == {'observation/0.bin': b'observation'}
    options['environment'].step.assert_called_once()


def test_all_inputs_are_explicit_keyword_only():
    parameters = signature(run_and_save_task_rollout).parameters
    assert set(parameters) == (set(signature(run_task_rollout).parameters)
                               | {'record_path', 'image_directory'})
    assert all(p.kind is Parameter.KEYWORD_ONLY and p.default is Parameter.empty
               for p in parameters.values())


@pytest.mark.parametrize('key', ['record_path', 'image_directory'])
@pytest.mark.parametrize('create', [
    lambda path: path.write_bytes(b'keep'),
    lambda path: path.mkdir(),
    lambda path: path.symlink_to(path.parent / 'missing'),
], ids=['file', 'directory', 'dangling_symlink'])
def test_existing_destination_fails_before_run(tmp_path, key, create):
    options = _inputs(tmp_path)
    create(options[key])
    _assert_rejected_before_run(options, '新規')


@pytest.mark.parametrize('record_path,image_directory', [
    ('same', 'same'), ('images/record.json', 'images'),
    ('record', 'record/images'), ('alias/images/record.json', 'images'),
    ('Same', 'same'), ('Images/record.json', 'images'),
    ('record', 'RECORD/images'), ('caf\u00e9', 'cafe\u0301/images'),
])
def test_overlapping_destinations_fail_before_run(
        tmp_path, monkeypatch, record_path, image_directory):
    monkeypatch.chdir(tmp_path)
    (tmp_path / 'alias').symlink_to(tmp_path)
    options = _inputs(tmp_path)
    options.update(record_path=record_path, image_directory=tmp_path / image_directory)
    _assert_rejected_before_run(options, '入れ子')
    assert list(tmp_path.iterdir()) == [tmp_path / 'alias']


@pytest.mark.parametrize('key', ['record_path', 'image_directory'])
@pytest.mark.parametrize('parent', ['missing', 'file'])
def test_unusable_parent_fails_before_run(tmp_path, key, parent):
    (tmp_path / 'file').write_bytes(b'keep')
    options = _inputs(tmp_path)
    options[key] = tmp_path / parent / 'destination'
    _assert_rejected_before_run(options, '親')
    assert list(tmp_path.iterdir()) == [tmp_path / 'file']


def test_inference_exception_leaves_no_destinations(tmp_path):
    options = _inputs(tmp_path)
    options['infer'].side_effect = RuntimeError('fake infer failure')
    with pytest.raises(RuntimeError, match='fake infer failure'):
        run_and_save_task_rollout(**options)
    assert list(tmp_path.iterdir()) == []


@pytest.mark.parametrize('key', ['record_path', 'image_directory'])
def test_destination_created_during_run_is_not_overwritten(tmp_path, key):
    options = _inputs(tmp_path)

    def infer(*args):
        options[key].write_bytes(b'other')
        return [0.125] * 6

    options['infer'].side_effect = infer
    with pytest.raises(ValueError, match='新規'):
        run_and_save_task_rollout(**options)
    assert options[key].read_bytes() == b'other'
    assert list(tmp_path.iterdir()) == [options[key]]
