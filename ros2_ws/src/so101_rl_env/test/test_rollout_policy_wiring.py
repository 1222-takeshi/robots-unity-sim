"""合成状態と偽物の推論を使って、記録と方策の接続を検査する。"""

from inspect import Parameter, signature
from unittest.mock import Mock

import pytest

from so101_rl_env import eval_vla
from so101_rl_env.rollout_policy_wiring import build_policy_action
from so101_rl_env.rollout_wiring import run_recorded_rollout

_CAMERA = 'observation.images.camera1'
_TASK = dict(color='red', zone_color='blue')
_RENDERED = ('fake image', (9.0,) * 6)


def _build(infer, **overrides):
    options = dict(input_features={_CAMERA: None,
                                   'observation.images.camera2': None},
                   task=dict(_TASK), default_template_id='train_p1',
                   language='ja', action_mode='delta', infer=infer)
    return build_policy_action(**dict(options, **overrides))


def _state(step=0):
    return dict(q=[0.125 * (step + 1)] * 6, object_pos=[0.25, 0.05, 0.02],
                grasp_offset=[0, 0, 0], attached=False, lift_achieved=False,
                released=False, steps=step, lift_streak=0)


class _Env:
    def __init__(self):
        self.index = 0

    def full_state(self):
        return _state(self.index)

    def distance_m(self):
        return 0.05

    def step(self, action):
        self.index += 1
        return dict(terminated=False, truncated=self.index == 2,
                    grasp_event=False)


def test_absolute_action_in_recorded_rollout():
    infer = Mock(return_value=[0.625] * 6)
    _, policy_action = _build(infer, action_mode='absolute')

    def render(kind, step, state):
        return dict(image_bytes=b'fake', rendered=_RENDERED)

    def gate(action, distance, profile):
        return dict(applied_action=action, suppressed=False,
                    discarded_chunk_actions=0)

    def judge(final, ever_attached):
        return dict(success=False, failure_stage='grasp', steps=final['steps'],
                    lift_achieved=final['lift_achieved'],
                    object_pos=final['object_pos'], placed_distance_m=None)

    record, _ = run_recorded_rollout(
        task_id='fake', task_fingerprint='a' * 64, object_provenance={},
        provenance={}, gate_profile=dict(profile_label='fake',
                                         close_gate_radius_m=None,
                                         gate_discard_chunk=False),
        max_steps=2, capture_post_action_image=False, environment=_Env(),
        render=render, policy_action=policy_action, apply_gate=gate,
        image_reference=lambda kind, step: f'{kind}/{step}.bin', judge=judge)

    expected = {_CAMERA: _RENDERED[0], 'observation.state': _RENDERED[1],
                'task': eval_vla._task_instruction(_TASK, 'train_p1', 'ja')}
    assert [call.args for call in infer.call_args_list] == [
        (0, expected), (1, expected)]
    assert [row['action_before_gate'] for row in record['steps']] == [
        [0.5] * 6, [0.375] * 6]


def test_delta_is_unrounded_and_allows_repeated_or_reordered_steps():
    action = [0.123456789, 0, 0, 0, 0, -0.25]
    infer = Mock(return_value=action)
    _, policy_action = _build(infer)

    for step in (2, 2, 0):
        assert policy_action(step, _RENDERED, _state(step)) == action
    assert [call.args[0] for call in infer.call_args_list] == [2, 2, 0]


@pytest.mark.parametrize('step,state,match', [
    (1, _state(), 'steps.*不一致'),
    (0, {}, 'state'),
    (0, dict(_state(), q=[0] * 5), 'q'),
    (True, _state(1), '^step は非負の整数が必要です$'),
    (-1, _state(), '^step は非負の整数が必要です$'),
    (0.0, _state(), '^step は非負の整数が必要です$'),
])
def test_invalid_step_or_state_is_rejected_before_inference(step, state, match):
    infer = Mock()
    _, policy_action = _build(infer)
    with pytest.raises(ValueError, match=match):
        policy_action(step, _RENDERED, state)
    infer.assert_not_called()


@pytest.mark.parametrize('rendered', [
    None, ('image',), ('image', 'joints', 'extra'),
    (None, 'joints'), ('image', None),
])
def test_invalid_rendered_is_rejected_before_inference(rendered):
    infer = Mock()
    _, policy_action = _build(infer)
    with pytest.raises(ValueError, match='^描画結果'):
        policy_action(0, rendered, _state())
    infer.assert_not_called()


@pytest.mark.parametrize('overrides,match', [
    ({'action_mode': 'relative'}, 'action_mode'),
    ({'infer': None}, 'infer'),
    ({'default_template_id': 'unknown'}, 'unknown'),
    ({'input_features': {}}, 'camera1'),
])
def test_invalid_configuration_is_rejected_at_build_time(overrides, match):
    infer = Mock()
    options = dict(infer=infer)
    options.update(overrides)
    with pytest.raises(ValueError, match=match):
        _build(**options)
    infer.assert_not_called()


def test_configuration_arguments_are_explicit():
    parameters = signature(build_policy_action).parameters
    assert set(parameters) == {
        'input_features', 'task', 'default_template_id', 'language',
        'action_mode', 'infer'}
    assert all(p.default is Parameter.empty for p in parameters.values())


def test_row_template_and_context_are_fixed_at_build_time():
    task = dict(_TASK, template_id='train_p3')
    infer = Mock(return_value=[0] * 6)
    context, policy_action = _build(infer, task=task)
    instruction = eval_vla._task_instruction(task, 'train_p3', 'ja')
    assert context['template_id'] == 'train_p3'
    assert context['instruction'] == instruction

    context.update(instruction='changed', camera_keys=())
    task.update(color='green', template_id='train_p2')
    policy_action(0, _RENDERED, _state())
    infer.assert_called_once_with(
        0, {_CAMERA: _RENDERED[0], 'observation.state': _RENDERED[1],
            'task': instruction})


@pytest.mark.parametrize('action,match', [
    ([0] * 5, 'action'),
    ([float('nan')] * 6, '非有限'),
])
def test_invalid_inferred_action_is_rejected(action, match):
    infer = Mock(return_value=action)
    _, policy_action = _build(infer)
    with pytest.raises(ValueError, match=match):
        policy_action(0, _RENDERED, _state())
    infer.assert_called_once()


def test_inference_exception_propagates_unchanged():
    error = RuntimeError('fake infer failure')
    infer = Mock(side_effect=error)
    _, policy_action = _build(infer)
    with pytest.raises(RuntimeError) as caught:
        policy_action(0, _RENDERED, _state())
    assert caught.value is error
    infer.assert_called_once()
