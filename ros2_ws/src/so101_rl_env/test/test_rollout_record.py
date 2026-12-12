"""環境を動かさず、合成した辞書で全状態記録を検査する。"""

import json

import pytest

from so101_rl_env.rollout_record import build_record, load_record, save_record, validate_record


def _state(steps=0, *, grip=0.79, attached=False, released=False, lifted=False):
    return dict(q=[1 / 3, 0, 0, 0, 0, grip], object_pos=[0.25, 0.05, 0.02],
                grasp_offset=[0.001, 0, 0], attached=attached, lift_achieved=lifted,
                released=released, steps=steps, lift_streak=0)


def _row(state, *, transition='unchanged', grasp=False, release=False, truncated=False):
    return dict(step=state['steps'] - 1, observation_image_ref='observation.png',
                post_action_image_ref=None, distance_before_m=0.01, distance_after_m=0.01,
                action_before_gate=[0, 0, 0, 0, 0, 0.03], applied_action=[0, 0, 0, 0, 0, 0.03],
                gate_suppressed=False, discarded_chunk_actions=0, grasp_event=grasp,
                release_event=release, attachment_transition=transition, state_after=state,
                terminated=release, truncated=truncated)


def _record(success=True):
    if success:
        final = _state(3, grip=0.19, released=True, lifted=True)
        rows = [_row(_state(1)),
                _row(_state(2, grip=0.81, attached=True), transition='attached', grasp=True),
                _row(final, transition='detached', release=True)]
        rows[0].update(distance_before_m=0.05, gate_suppressed=True, discarded_chunk_actions=2,
                       applied_action=[0] * 6)
        rows[-1]['post_action_image_ref'] = 'released.png'
    else:
        final = _state(1, grip=0.81)
        rows = [_row(final, grasp=True, truncated=True)]
    return build_record(
        task_id='task-001', task_fingerprint='a' * 64, provenance={'seed': 7},
        object_provenance={'sha256': 'b' * 64},
        gate_profile=dict(profile_label='暫定プロファイル', close_gate_radius_m=0.04 if success else None,
                          gate_discard_chunk=success),
        initial_state=_state(), steps=rows, first_attachment_step=1 if success else None,
        terminal=dict(success=success, failure_stage=None if success else 'grasp',
                      steps=final['steps'], lift_achieved=final['lift_achieved'],
                      object_pos=final['object_pos'], placed_distance_m=0.01 if success else None))


@pytest.mark.parametrize('success', [True, False])
def test_round_trip(success, tmp_path):
    record = _record(success)
    path = tmp_path / 'record.json'
    save_record(path, record)
    assert load_record(path) == record
    with pytest.raises(FileExistsError):
        save_record(path, _record(not success))
    assert load_record(path) == record
    invalid_path = tmp_path / 'invalid.json'
    with pytest.raises(ValueError):
        save_record(invalid_path, dict(record, steps=[]))
    assert not invalid_path.exists()


@pytest.mark.parametrize('field', ['gate_profile', 'object_provenance'])
def test_builder_requires_field(field):
    params = _record()
    del params[field], params['schema_version']
    with pytest.raises(TypeError, match=field):
        build_record(**params)


@pytest.mark.parametrize('field', ['action_before_gate', 'applied_action'])
def test_rejects_short_action(field):
    record = _record()
    record['steps'][0][field].pop()
    with pytest.raises(ValueError, match=field):
        validate_record(record)


def test_suppression_requires_changed_action():
    record = _record()
    row = record['steps'][0]
    row['applied_action'] = row['action_before_gate'].copy()
    with pytest.raises(ValueError, match='抑止あり'):
        validate_record(record)


def test_rejects_discontinuous_distance():
    record = _record()
    record['steps'][1]['distance_before_m'] = 0.02
    with pytest.raises(ValueError, match='前ステップの distance_after_m'):
        validate_record(record)


def test_lift_achieved_cannot_revert():
    record = _record()
    record['steps'][1]['state_after']['lift_achieved'] = True
    record['steps'][2]['state_after']['lift_achieved'] = False
    record['terminal'].update(success=False, failure_stage='lift', lift_achieved=False)
    with pytest.raises(ValueError, match='lift_achieved'):
        validate_record(record)


@pytest.mark.parametrize('attached,lifted,released,allowed', [
    (False, False, False, {'grasp'}),
    (True, False, False, {'lift'}),
    (True, False, True, {'lift'}),
    (True, True, False, {'timeout'}),
    (True, True, True, {'place', 'color', 'timeout'}),
])
@pytest.mark.parametrize('stage', ['grasp', 'lift', 'timeout', 'place', 'color'])
def test_failure_stage_matches_history(attached, lifted, released, allowed, stage):
    record = _record(attached)
    rows = record['steps']
    if attached and not released:
        rows.pop()
        rows[-1]['truncated'] = True
    final = rows[-1]['state_after']
    final['lift_achieved'] = lifted
    record['terminal'].update(success=False, failure_stage=stage, steps=final['steps'],
                              lift_achieved=lifted, placed_distance_m=0.01 if released else None)
    if stage in allowed:
        assert validate_record(record) == record
    else:
        with pytest.raises(ValueError, match='failure_stage'):
            validate_record(record)


@pytest.mark.parametrize('section,key,value', [
    ('', 'schema_version', True), ('', 'schema_version', 2), ('', 'steps', []),
    ('', 'first_attachment_step', 2), ('', 'extra', 0), ('', 'provenance', []),
    ('', 'object_provenance', []),
    ('gate_profile', 'close_gate_radius_m', 0), ('gate_profile', 'close_gate_radius_m', True),
    ('gate_profile', 'close_gate_radius_m', ...), ('gate_profile', 'close_gate_radius_m', None),
    ('gate_profile', 'profile_label', ''), ('gate_profile', 'gate_discard_chunk', False),
    ('steps.0', 'step', 1), ('steps.0', 'distance_after_m', float('inf')),
    ('steps.0', 'distance_before_m', -1), ('steps.0', 'observation_image_ref', ''),
    ('steps.0', 'post_action_image_ref', ...), ('steps.0', 'truncated', True),
    ('steps.0', 'post_action_image_ref', ''),
    ('steps.0', 'gate_suppressed', 1), ('steps.0', 'discarded_chunk_actions', -1),
    ('steps.1', 'applied_action', [0] * 6), ('steps.1', 'attachment_transition', 'unchanged'),
    ('steps.1.state_after', 'steps', 3), ('steps.2', 'terminated', False),
    ('steps.2', 'truncated', True), ('steps.2', 'release_event', False),
    ('steps.2', 'grasp_event', True),
    ('initial_state', 'attached', True), ('initial_state', 'released', True),
    ('initial_state', 'lift_achieved', True), ('initial_state', 'lift_streak', 1),
    ('initial_state', 'steps', 1), ('terminal', 'failure_stage', 'lift'),
    ('terminal', 'steps', True), ('terminal', 'lift_achieved', False),
    ('terminal', 'object_pos', [0, 0, 0]), ('terminal', 'placed_distance_m', None),
])
def test_invalid_record(section, key, value):
    record = _record()
    target = record
    for part in filter(None, section.split('.')):
        target = target[int(part) if part.isdecimal() else part]
    if value is ...:
        del target[key]
    else:
        target[key] = value
    with pytest.raises(ValueError):
        validate_record(record)


@pytest.mark.parametrize('section,key,value', [
    ('step', 'gate_suppressed', True), ('terminal', 'failure_stage', 'unknown'),
    ('terminal', 'placed_distance_m', 0),
])
def test_invalid_unreleased_record(section, key, value):
    record = _record(False)
    (record['steps'][0] if section == 'step' else record['terminal'])[key] = value
    with pytest.raises(ValueError):
        validate_record(record)


@pytest.mark.parametrize('provenance', [
    '{"nested":{"seed":1,"seed":2}}', '{"seed":NaN}', '{"seed":Infinity}',
    '{"seed":-Infinity}', '{"seed":1e999}',
])
def test_invalid_json(provenance, tmp_path):
    path = tmp_path / 'record.json'
    record = dict(_record(), provenance=None)
    payload = json.dumps(record).replace('"provenance": null', '"provenance": ' + provenance)
    path.write_text(payload, encoding='utf-8')
    with pytest.raises(ValueError):
        load_record(path)
