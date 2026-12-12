"""描画・推論を偽物にし、評価経路とのコア共有だけを検査する。"""

import inspect

import numpy as np
import pytest

from so101_rl_env import act_common, eval_vla
from so101_rl_env.rollout_policy_core import (
    delta_action, observation_batch, prepare_policy_context)

_FEATURES = {'observation.images.camera1': object(),
             'observation.images.camera2': object(),
             'observation.images.camera3': object(),
             'observation.state': object()}


def _context(**overrides):
    values = dict(input_features=dict(_FEATURES),
                  task={'color': 'red', 'zone_color': 'blue'},
                  default_template_id='train_p1', language='ja')
    values.update(overrides)
    return prepare_policy_context(**values)


def test_context_matches_evaluation_path():
    task = {'color': 'red', 'zone_color': 'blue'}
    context = _context()
    assert context == dict(
        camera_keys=eval_vla._camera_keys(_FEATURES), template_id='train_p1',
        language='ja',
        instruction=eval_vla._task_instruction(task, 'train_p1', 'ja'))
    assert context['camera_keys'] == ('observation.images.camera1',)


def test_row_template_wins_and_language_is_explicit():
    task = {'color': 'green', 'template_id': 'train_p3'}
    context = _context(task=task, language='en')
    assert context['template_id'] == 'train_p3'
    assert context['instruction'] == eval_vla._task_instruction(
        task, 'train_p3', 'en')


def test_context_is_not_changed_by_later_task_mutation():
    task = {'color': 'red', 'zone_color': 'blue'}
    context = _context(task=task)
    task.update(color='green', template_id='train_p2')
    assert context['instruction'] == eval_vla._task_instruction(
        {'color': 'red', 'zone_color': 'blue'}, 'train_p1', 'ja')


@pytest.mark.parametrize('overrides', [
    {'input_features': {'observation.state': None}},
    {'input_features': [('observation.images.camera1', None)]},
    {'task': [('color', 'red')]},
    {'default_template_id': 'unknown'},
    {'default_template_id': ' '},
    {'default_template_id': None},
    {'task': {'color': 'red', 'template_id': 'unknown'}},
    {'task': {'color': 'red', 'template_id': 3}},
    {'language': 'fr'},
    {'language': ''},
    {'task': {'color': 'purple'}},
    {'task': {}},
    {'task': {'color': 'red', 'zone_color': 'purple'}},
])
def test_context_rejects_missing_or_unknown_conditions(overrides):
    with pytest.raises(ValueError):
        _context(**overrides)


def test_batch_keeps_rendered_objects_and_evaluation_keys():
    image, state = object(), object()
    context = _context()
    batch = observation_batch(context, (image, state))
    assert batch == eval_vla._observation_batch(
        context['camera_keys'], (image, state), context['instruction'])
    assert batch['observation.images.camera1'] is image
    assert batch['observation.state'] is state
    assert 'observation.images.camera2' not in batch


def test_shared_functions_are_the_evaluation_ones(monkeypatch):
    calls = {}

    def spy(module, name):
        original = getattr(module, name)

        def wrapped(*args):
            calls.setdefault(name, []).append(args)
            return original(*args)

        monkeypatch.setattr(module, name, wrapped)

    for name in ('_camera_keys', '_effective_template_id',
                 '_check_template_ids', '_task_instruction',
                 '_observation_batch'):
        spy(eval_vla, name)
    spy(act_common, 'delta_from_absolute')
    observation_batch(_context(), ('image', 'state'))
    delta_action(action=[1] * 6, joints=[0] * 6, action_mode='absolute')
    assert calls['_task_instruction'][0][1:] == ('train_p1', 'ja')
    assert calls['_observation_batch'][0][1] == ('image', 'state')
    assert all(calls[name] for name in (
        '_camera_keys', '_effective_template_id', '_check_template_ids',
        'delta_from_absolute'))
    converted = len(calls['delta_from_absolute'])
    assert delta_action(action=[1] * 6, joints=None,
                        action_mode='delta') == [1.0] * 6
    assert len(calls['delta_from_absolute']) == converted


@pytest.mark.parametrize('change', [
    {'camera_keys': ()},
    {'camera_keys': ('observation.images.camera2',)},
    {'camera_keys': ('observation.images.camera1',
                     'observation.images.camera2')},
    {'camera_keys': ('observation.images.camera1',
                     'observation.images.camera1')},
    {'camera_keys': 'observation.images.camera1'},
    {'instruction': ' '},
    {'template_id': None},
    {'extra': 1},
])
def test_batch_rejects_invalid_context_shape_or_cameras(change):
    with pytest.raises(ValueError):
        observation_batch(dict(_context(), **change), ('image', 'state'))


@pytest.mark.parametrize('rendered', [
    None, 'image', ('image',), ('image', 'state', 'extra'),
    (None, 'state'), ('image', None),
])
def test_batch_rejects_incomplete_rendered_pair(rendered):
    with pytest.raises(ValueError):
        observation_batch(_context(), rendered)


def test_absolute_action_uses_evaluation_conversion():
    action = np.array([0.5, -0.2, 0.1, 0.0, 0.3, 0.8])
    joints = np.array([0.2, 0.1, -0.1, 0.0, 0.3, 0.79])
    result = delta_action(action=action, joints=joints, action_mode='absolute')
    assert result == act_common.delta_from_absolute(action, joints).tolist()


def test_delta_action_is_an_unrounded_copy():
    action = [0.123456789, 0, 0, 0, 0, -0.25]
    result = delta_action(action=action, joints=[1] * 6, action_mode='delta')
    assert result == [0.123456789, 0.0, 0.0, 0.0, 0.0, -0.25]
    result[0] = 9
    assert action[0] == 0.123456789


@pytest.mark.parametrize('values', [
    {'action_mode': 'relative'},
    {'action_mode': None},
    {'action': [0] * 5},
    {'action': [0] * 7},
    {'action': [0, 0, 0, 0, 0, float('nan')]},
    {'action': [0, 0, 0, 0, 0, float('inf')]},
    {'action': [0, 0, 0, 0, 0, True]},
    {'joints': [0] * 5},
    {'joints': [0, 0, 0, 0, 0, float('nan')]},
])
def test_delta_action_rejects_unknown_or_invalid_input(values):
    arguments = dict(action=[0] * 6, joints=[0] * 6, action_mode='absolute')
    arguments.update(values)
    with pytest.raises(ValueError):
        delta_action(**arguments)


def test_conditions_have_no_implicit_defaults():
    for function in (prepare_policy_context, delta_action):
        assert all(parameter.default is inspect.Parameter.empty
                   for parameter in inspect.signature(function).parameters.values())
