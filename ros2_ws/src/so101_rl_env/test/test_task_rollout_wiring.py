"""合成タスクと偽物の環境で、指紋と方策文脈の配線を検査する。"""

from inspect import Parameter, signature
from threading import Lock
from unittest.mock import Mock

import numpy as np
import pytest

from so101_rl_env import task_rollout_wiring
from so101_rl_env.recovery_snapshot import _identity
from so101_rl_env.task_rollout_wiring import run_task_rollout

_CAMERA = 'observation.images.camera1'
_ACTION = [0.125] * 6


def _state(step):
    return dict(q=[0.0] * 6, object_pos=[0.25, 0.05, 0.02],
                grasp_offset=[0, 0, 0], attached=False, lift_achieved=False,
                released=False, steps=step, lift_streak=0)


def _render(kind, step, state):
    return dict(image_bytes=kind.encode(), rendered=('fake image', (0.0,) * 6))


def _gate(action, distance, profile):
    return dict(applied_action=action, suppressed=False, discarded_chunk_actions=0)


def _judge(final, ever_attached):
    return dict(success=False, failure_stage='grasp', steps=final['steps'],
                lift_achieved=final['lift_achieved'], object_pos=final['object_pos'],
                placed_distance_m=None)


def _inputs():
    environment = Mock()
    environment.full_state.side_effect = lambda: _state(environment.step.call_count)
    environment.distance_m.return_value = 0.05
    environment.step.return_value = dict(terminated=False, truncated=True,
                                         grasp_event=False)
    return dict(
        # metadata の Lock は、複製できない付加情報も受け付けることの確認用。
        task=dict(color='red', zone_color='blue', template_id='train_p3',
                  block_pos=np.array([0.25, 0.05, 0.02]), metadata=Lock()),
        task_id='fake', object_provenance={'source': ['fake']},
        input_features={_CAMERA: None}, default_template_id='train_p1',
        language='ja', action_mode='delta', infer=Mock(return_value=_ACTION),
        provenance={}, gate_profile=dict(profile_label='fake',
                                         close_gate_radius_m=None,
                                         gate_discard_chunk=False),
        max_steps=1, capture_post_action_image=True, environment=environment,
        render=Mock(side_effect=_render), apply_gate=_gate,
        image_reference=lambda kind, step: f'{kind}/{step}.bin', judge=_judge)


def _with_task(**changes):
    options = _inputs()
    options['task'].update(changes)
    return run_task_rollout(**options)


def test_rollout_uses_task_for_fingerprint_and_instruction():
    options = _inputs()
    context, record, images = run_task_rollout(**options)
    fingerprint = record['task_fingerprint']
    assert record['task_id'] == options['task_id']
    assert fingerprint == _with_task()[1]['task_fingerprint']

    moved_context, moved_record, _ = _with_task(block_pos=[0.26, 0.05, 0.02])
    assert fingerprint != moved_record['task_fingerprint']
    assert context == moved_context

    green_context, green_record, _ = _with_task(color='green')
    assert fingerprint != green_record['task_fingerprint']
    assert '赤' in context['instruction']
    assert '緑' in green_context['instruction']
    assert context['camera_keys'] == (_CAMERA,)
    assert context['language'] == 'ja'
    options['infer'].assert_called_once_with(
        0, {_CAMERA: 'fake image', 'observation.state': (0.0,) * 6,
            'task': context['instruction']})
    options['environment'].step.assert_called_once_with(_ACTION)
    row, = record['steps']
    assert row['action_before_gate'] == row['applied_action'] == _ACTION
    assert images == {row['observation_image_ref']: b'observation',
                      row['post_action_image_ref']: b'post_action'}


def test_row_template_overrides_default_and_changes_fingerprint():
    context, record, _ = _with_task()
    other_context, other_record, _ = _with_task(template_id='train_p2')
    assert context['template_id'] == 'train_p3'
    assert other_context['template_id'] == 'train_p2'
    assert context['instruction'] != other_context['instruction']
    assert record['task_fingerprint'] != other_record['task_fingerprint']


def test_all_inputs_are_explicit_keyword_only():
    parameters = signature(run_task_rollout).parameters
    assert set(parameters) == set(_inputs())
    assert all(p.kind is Parameter.KEYWORD_ONLY and p.default is Parameter.empty
               for p in parameters.values())


@pytest.mark.parametrize('task_changes,options_changes,match', [
    ({'block_pos': [0.25]}, {}, 'block_pos'),
    ({'color': 'unknown'}, {}, '未知の色'),
    ({}, {'input_features': {}}, 'camera1'),
    ({}, {'task_id': '   '}, 'task_id'),
    ({}, {'task': None}, 'task が辞書でない'),
    ({}, {'provenance': {'bad': object()}}, 'JSON 化できない'),
])
def test_invalid_inputs_fail_before_environment(task_changes, options_changes, match):
    options = _inputs()
    options['task'].update(task_changes)
    options.update(options_changes)
    with pytest.raises(ValueError, match=match):
        run_task_rollout(**options)
    assert options['environment'].mock_calls == []
    options['infer'].assert_not_called()
    options['render'].assert_not_called()


def test_mutating_original_inputs_after_identity_preserves_snapshot(monkeypatch):
    expected_context, expected_record, _ = _with_task()
    options = _inputs()
    snapshots = []

    def identity_then_mutate(task, task_id, object_provenance):
        identity = _identity(task, task_id, object_provenance)
        snapshots.append(task)
        options['task']['block_pos'][0] = 0.75
        options['task'].update(color='green', template_id='train_p2')
        options['object_provenance']['source'].append('changed')
        return identity

    monkeypatch.setattr(task_rollout_wiring, '_identity', identity_then_mutate)
    context, record, _ = run_task_rollout(**options)
    assert context == expected_context
    assert snapshots[0]['block_pos'][0] == 0.25
    assert record['task_fingerprint'] == expected_record['task_fingerprint']
    assert record['object_provenance'] == expected_record['object_provenance']


def test_inference_exception_propagates_before_action():
    options = _inputs()
    error = RuntimeError('fake infer failure')
    options['infer'].side_effect = error
    with pytest.raises(RuntimeError) as caught:
        run_task_rollout(**options)
    assert caught.value is error
    options['environment'].step.assert_not_called()
