"""方策・環境・描画・ゲートをすべて偽物にし、実行配線だけを検査する。"""

from copy import deepcopy
from pathlib import Path

import pytest

from so101_rl_env.rollout_image_store import load_rollout_images
from so101_rl_env.rollout_record import load_record
from so101_rl_env import rollout_wiring
from so101_rl_env.rollout_wiring import run_recorded_rollout, save_recorded_rollout


def _state(steps=0, *, grip=0.79, attached=False, released=False, lifted=False):
    return dict(q=[0.1, 0, 0, 0, 0, grip], object_pos=[0.25, 0.05, 0.02],
                grasp_offset=[0.001, 0, 0], attached=attached,
                lift_achieved=lifted, released=released, steps=steps, lift_streak=0)


class _Env:
    def __init__(self, success=True):
        if success:
            self.states = [_state(), _state(1),
                           _state(2, grip=0.81, attached=True),
                           _state(3, grip=0.19, released=True, lifted=True)]
            self.distances = [0.05, 0.01, 0.01, 0.01]
            self.outcomes = [dict(terminated=False, truncated=False, grasp_event=False),
                             dict(terminated=False, truncated=False, grasp_event=True),
                             dict(terminated=True, truncated=False, grasp_event=False)]
        else:
            self.states = [_state(), _state(1, grip=0.81)]
            self.distances = [0.01, 0.01]
            self.outcomes = [dict(terminated=False, truncated=True, grasp_event=True)]
        self.index, self.actions, self.calls = 0, [], 0

    def full_state(self):
        self.calls += 1
        return deepcopy(self.states[self.index])

    def distance_m(self):
        return self.distances[self.index]

    def step(self, action):
        self.actions.append(deepcopy(action))
        outcome = self.outcomes[self.index]
        self.index += 1
        return dict(outcome)


def _kwargs(success=True, **overrides):
    seen = overrides.pop('seen', [])

    def render(kind, step, state):
        seen.append(('render', kind, step, state['steps']))
        return {'image_bytes': f'{kind}-{step}'.encode(), 'rendered': (kind, step)}

    def policy(step, rendered, state):
        seen.append(('policy', step, rendered, state['steps']))
        return [0, 0, 0, 0, 0, 0.03]

    def gate(action, distance, profile):
        seen.append(('gate', distance, profile['profile_label']))
        if distance > 0.04:
            return {'applied_action': [0] * 6, 'suppressed': True,
                    'discarded_chunk_actions': 2}
        return {'applied_action': action, 'suppressed': False,
                'discarded_chunk_actions': 0}

    def judge(final, ever_attached):
        seen.append(('judge', ever_attached))
        return dict(success=success, failure_stage=None if success else 'grasp',
                    steps=final['steps'], lift_achieved=final['lift_achieved'],
                    object_pos=final['object_pos'],
                    placed_distance_m=0.01 if success else None)

    values = dict(
        task_id='task-001', task_fingerprint='a' * 64,
        object_provenance={'sha256': 'b' * 64}, provenance={'seed': 7},
        gate_profile=dict(profile_label='暫定プロファイル',
                          close_gate_radius_m=0.04, gate_discard_chunk=True),
        max_steps=10, capture_post_action_image=True, environment=_Env(success),
        render=render, policy_action=policy, apply_gate=gate,
        image_reference=lambda kind, step: f'{kind}/{step}.bin', judge=judge)
    values.update(overrides)
    return values


def test_success_wiring_and_saved_round_trip(tmp_path):
    seen = []
    kwargs = _kwargs(seen=seen)
    record, images = run_recorded_rollout(**kwargs)
    assert record['first_attachment_step'] == 1
    assert [row['attachment_transition'] for row in record['steps']] == [
        'unchanged', 'attached', 'detached']
    assert record['steps'][0]['gate_suppressed']
    assert record['steps'][0]['discarded_chunk_actions'] == 2
    assert kwargs['environment'].actions[0] == [0] * 6
    # 方策入力は観測画像と同じ描画結果で、行動直後画像は行動後の状態。
    assert [x for x in seen if x[0] == 'policy'] == [
        ('policy', i, ('observation', i), i) for i in range(3)]
    assert [x[3] for x in seen if x[:2] == ('render', 'post_action')] == [1, 2, 3]
    assert ('judge', True) in seen and len(images) == 6
    save_recorded_rollout(tmp_path / 'record.json', tmp_path / 'images', record, images)
    assert load_record(tmp_path / 'record.json') == record
    assert load_rollout_images(tmp_path / 'images', record) == images


def test_failure_without_post_action_images():
    seen = []
    record, images = run_recorded_rollout(
        **_kwargs(False, seen=seen, capture_post_action_image=False))
    assert record['terminal']['failure_stage'] == 'grasp'
    assert record['steps'][0]['post_action_image_ref'] is None
    assert record['steps'][0]['grasp_event'] and len(images) == 1
    assert ('judge', False) in seen


@pytest.mark.parametrize('field', ['gate_profile', 'max_steps',
                                   'capture_post_action_image', 'image_reference'])
def test_no_implicit_defaults(field):
    kwargs = _kwargs()
    del kwargs[field]
    with pytest.raises(TypeError, match=field):
        run_recorded_rollout(**kwargs)


def test_invalid_gate_profile_fails_before_any_call():
    seen = []
    kwargs = _kwargs(seen=seen, gate_profile=dict(
        profile_label='暫定', close_gate_radius_m=None, gate_discard_chunk=True))
    with pytest.raises(ValueError, match='チャンク破棄には半径'):
        run_recorded_rollout(**kwargs)
    assert seen == [] and kwargs['environment'].calls == 0


@pytest.mark.parametrize('max_steps', [0, -1, 1.5, True])
def test_rejects_bad_max_steps(max_steps):
    with pytest.raises(ValueError, match='max_steps'):
        run_recorded_rollout(**_kwargs(max_steps=max_steps))


def test_unterminated_rollout_returns_no_partial_record():
    with pytest.raises(ValueError, match='終端しません'):
        run_recorded_rollout(**_kwargs(max_steps=2))


def test_rejects_state_and_distance_discontinuity():
    env = _Env()
    original = env.full_state
    calls = []

    def drifting():
        state = original()
        calls.append(state['steps'])
        if calls.count(1) == 2:
            state['q'][0] += 0.1
        return state
    env.full_state = drifting
    with pytest.raises(ValueError, match='不一致'):
        run_recorded_rollout(**_kwargs(environment=env))

    env = _Env()
    distances = iter([0.05, 0.05, 0.01, 0.01, 0.02])
    env.distance_m = lambda: next(distances)
    with pytest.raises(ValueError, match='開始距離'):
        run_recorded_rollout(**_kwargs(environment=env))


def test_shared_reference_must_have_one_payload():
    with pytest.raises(ValueError, match='異なる実体'):
        run_recorded_rollout(**_kwargs(image_reference=lambda kind, step: 'same.bin'))
    record, images = run_recorded_rollout(**_kwargs(
        image_reference=lambda kind, step: 'same.bin',
        render=lambda kind, step, state: {'image_bytes': b'x', 'rendered': None}))
    assert images == {'same.bin': b'x'} and len(record['steps']) == 3


@pytest.mark.parametrize('field,value', [
    ('render', lambda *a: {'image_bytes': b'x'}),
    ('render', lambda *a: {'image_bytes': b'', 'rendered': None}),
    ('apply_gate', lambda *a: {'applied_action': [0] * 6, 'suppressed': False}),
])
def test_rejects_bad_injected_results(field, value):
    with pytest.raises(ValueError):
        run_recorded_rollout(**_kwargs(**{field: value}))


def test_rejects_bad_environment_result_and_gate_inconsistency():
    env = _Env()
    env.step = lambda action: {'terminated': True, 'truncated': False}
    with pytest.raises(ValueError, match='環境結果'):
        run_recorded_rollout(**_kwargs(environment=env))
    gate = lambda action, distance, profile: {  # noqa: E731
        'applied_action': action, 'suppressed': True, 'discarded_chunk_actions': 0}
    kwargs = _kwargs(apply_gate=gate)
    with pytest.raises(ValueError, match='抑止あり'):
        run_recorded_rollout(**kwargs)
    assert kwargs['environment'].actions == []  # 適用前に拒否する。


def test_injected_mutation_does_not_change_record():
    kwargs = _kwargs()
    policy, gate, env = kwargs['policy_action'], kwargs['apply_gate'], kwargs['environment']

    def mutating_policy(step, rendered, state):
        action = policy(step, rendered, state)
        state['q'][0] = 9
        return action

    def mutating_gate(action, distance, profile):
        result = deepcopy(gate(action, distance, profile))
        action[0], profile['profile_label'] = 9, '書き換え'
        return result

    step = env.step

    def mutating_step(action):
        outcome = step(action)
        action[0] = 9
        return outcome
    env.step = mutating_step
    record, _ = run_recorded_rollout(**dict(
        kwargs, policy_action=mutating_policy, apply_gate=mutating_gate))
    assert record['initial_state']['q'][0] == 0.1
    assert record['gate_profile']['profile_label'] == '暫定プロファイル'
    assert all(row['action_before_gate'][0] == 0 for row in record['steps'])


def test_save_requires_new_destinations_and_rolls_back(tmp_path):
    record, images = run_recorded_rollout(**_kwargs())
    (tmp_path / 'record.json').write_text('x')
    with pytest.raises(ValueError, match='新規'):
        save_recorded_rollout(tmp_path / 'record.json', tmp_path / 'images',
                              record, images)
    assert not (tmp_path / 'images').exists()
    with pytest.raises(FileNotFoundError):
        save_recorded_rollout(tmp_path / 'missing' / 'record.json',
                              tmp_path / 'images', record, images)
    assert not (tmp_path / 'images').exists()


def test_exact_max_steps_both_flags_and_shared_results():
    record, _ = run_recorded_rollout(**_kwargs(max_steps=3))
    assert len(record['steps']) == 3
    env = _Env(False)
    env.outcomes = [dict(terminated=True, truncated=True, grasp_event=True)]
    with pytest.raises(ValueError, match='terminated/truncated'):
        run_recorded_rollout(**_kwargs(False, environment=env))

    # 事後描画が共有辞書・バッファを書き換えても確定済みの値は変わらない。
    env, shared, buffer = _Env(), {}, bytearray(b'obs')
    step = env.step

    def sharing_step(action):
        shared.update(step(action))
        return shared
    env.step = sharing_step

    def render(kind, index, state):
        if kind == 'post_action':
            shared['grasp_event'] = not shared['grasp_event']
            buffer[:] = b'changed'
            return {'image_bytes': f'post-{index}'.encode(), 'rendered': None}
        buffer[:] = f'obs-{index}'.encode()
        return {'image_bytes': buffer, 'rendered': None}
    record, images = run_recorded_rollout(
        **_kwargs(environment=env, render=render))
    assert [row['grasp_event'] for row in record['steps']] == [False, True, False]
    assert images['observation/0.bin'] == b'obs-0'


def test_render_must_not_move_environment():
    env = _Env()

    def render(kind, step, state):
        if kind == 'observation' and step == 0:
            env.states[0]['q'][0] += 0.1
        return {'image_bytes': b'x', 'rendered': None}
    with pytest.raises(ValueError, match='行動直前'):
        run_recorded_rollout(**_kwargs(
            environment=env, render=render,
            image_reference=lambda kind, step: f'{kind}-{step}'))
    assert env.actions == []


def test_partial_record_write_is_cleaned_up(tmp_path, monkeypatch):
    record, images = run_recorded_rollout(**_kwargs())

    def failing_save(path, value):
        Path(path).write_text('{')
        raise OSError('容量不足')
    monkeypatch.setattr(rollout_wiring, 'save_record', failing_save)
    with pytest.raises(OSError):
        save_recorded_rollout(tmp_path / 'record.json', tmp_path / 'images',
                              record, images)
    assert not (tmp_path / 'record.json').exists()
    assert not (tmp_path / 'images').exists()
