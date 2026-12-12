"""合成した保存済み記録から索引に渡る task_id 列を検査する。"""

import hashlib
import inspect
import json
from pathlib import PurePath

import pytest

from so101_rl_env import stored_record_set_evidence as evidence
from so101_rl_env.acceptance_evidence_index import build_acceptance_evidence_index
from so101_rl_env.rollout_image_store import save_rollout_images
from so101_rl_env.rollout_record import save_record
from so101_rl_env.rollout_record_set_storage import report_stored_rollout_record_set
from so101_rl_env.run_manifest import canonical_json_bytes

IDS = dict(item_id='item-a', artifact_id='artifact-a')


def _state(steps):
    return dict(q=[0, 0, 0, 0, 0, 0.79], object_pos=[0.25, 0.05, 0.02],
                grasp_offset=[0.001, 0, 0], attached=False, lift_achieved=False,
                released=False, steps=steps, lift_streak=0)


def _save(root, name, task_id):
    step = dict(step=0, observation_image_ref='fake.png', post_action_image_ref=None,
                distance_before_m=0.125, distance_after_m=0.125,
                action_before_gate=[0, 0, 0, 0, 0, 0.03],
                applied_action=[0, 0, 0, 0, 0, 0.03], gate_suppressed=False,
                discarded_chunk_actions=0, grasp_event=False, release_event=False,
                attachment_transition='unchanged', state_after=_state(1),
                terminated=False, truncated=True)
    record = dict(
        schema_version=1, task_id=task_id, task_fingerprint='a' * 64,
        object_provenance={'sha256': 'c' * 64}, provenance={'seed': 7},
        gate_profile=dict(profile_label='fake', close_gate_radius_m=0.04,
                          gate_discard_chunk=False),
        initial_state=_state(0), steps=[step], first_attachment_step=None,
        terminal=dict(success=False, failure_stage='grasp', steps=1, lift_achieved=False,
                      object_pos=[0.25, 0.05, 0.02], placed_distance_m=None))
    entry = dict(record_path=root / f'{name}.json', image_directory=root / f'{name}-images')
    save_record(entry['record_path'], record)
    save_rollout_images(entry['image_directory'], record, {'fake.png': b'fake image'})
    return entry


def _entry(entries, expected_task_ids):
    return evidence.stored_rollout_record_set_evidence_entry(
        entries, expected_task_ids=expected_task_ids, provenance={'source': 'fake'}, **IDS)


def _index(entry):
    return build_acceptance_evidence_index(
        [entry], expected_artifacts=[IDS], provenance_keys=['source'],
        discarded_ledger_sha256='a' * 64, discarded_task_ids=['present', 'missing'])


def _walk(value):
    yield value
    if isinstance(value, dict):
        yield from value
        for child in value.values():
            yield from _walk(child)
    elif isinstance(value, list):
        for child in value:
            yield from _walk(child)


def test_entry_and_index_use_observations(tmp_path):
    entries = [_save(tmp_path, 'first', 'unexpected'), _save(tmp_path, 'second', 'present')]
    expected = ['present', 'missing']
    entry = _entry(entries, expected)
    report = report_stored_rollout_record_set(entries, expected_task_ids=expected)
    assert entry == {
        **IDS,
        'report': report,
        'declared_sha256': hashlib.sha256(canonical_json_bytes(report)).hexdigest(),
        'provenance': {'source': 'fake'},
        'task_ids': ['unexpected', 'present'],
    }
    observed = entry['report']['record_set']['task_ids']
    assert observed['unexpected_task_ids'] == ['unexpected']
    assert observed['missing_expected_task_ids'] == ['missing']
    index = _index(entry)
    artifact, = index['artifacts']
    assert artifact['task_ids'] == ['unexpected', 'present']
    assert artifact['unledgered_task_ids'] == index['unledgered_task_ids'] == ['unexpected']
    assert index['referenced_discarded_task_ids'] == ['present']
    assert index['unreferenced_discarded_task_ids'] == ['missing']

    forbidden = {'record_path', 'image_directory', 'valid', 'ok', 'success', 'status',
                 'complete', 'completed', 'pass', 'passed', 'verdict', 'registrable',
                 'accepted', 'threshold', 'tolerance'}
    for value in _walk(entry):
        assert not isinstance(value, (bytes, bytearray, PurePath))
        if isinstance(value, str):
            assert str(tmp_path) not in value
        if isinstance(value, dict):
            assert not forbidden & value.keys()


def test_duplicate_task_id_remains_in_report(tmp_path):
    entries = [_save(tmp_path, name, 'present') for name in ('one', 'two')]
    entry = _entry(entries, ['present'])
    assert entry['task_ids'] == ['present']
    observed = entry['report']['record_set']['task_ids']
    assert observed['duplicate_task_ids'] == [dict(task_id='present', input_indices=[0, 1])]
    assert entry['task_ids'] is not observed['observed_task_ids']


def test_empty_entries_are_accepted_by_index():
    entry = _entry([], ['present', 'missing'])
    assert entry['task_ids'] == []
    observed = entry['report']['record_set']['task_ids']
    assert observed['missing_expected_task_ids'] == ['present', 'missing']
    index = _index(entry)
    assert index['artifacts'][0]['task_ids'] == []
    assert index['unreferenced_discarded_task_ids'] == ['present', 'missing']


def test_signature():
    parameters = inspect.signature(evidence.stored_rollout_record_set_evidence_entry).parameters
    assert list(parameters) == [
        'record_entries', 'expected_task_ids', 'item_id', 'artifact_id', 'provenance',
    ]
    assert all(parameter.default is inspect.Parameter.empty for parameter in parameters.values())
    assert parameters['record_entries'].kind is inspect.Parameter.POSITIONAL_OR_KEYWORD
    assert all(parameter.kind is inspect.Parameter.KEYWORD_ONLY
               for parameter in list(parameters.values())[1:])


@pytest.fixture
def forbid_report(monkeypatch):
    def fail(*args, **kwargs):
        pytest.fail('引数の検証前に読み戻しが呼ばれました')

    monkeypatch.setattr(evidence, 'report_stored_rollout_record_set', fail)


@pytest.mark.parametrize('key, value', [('item_id', ' \t'), ('artifact_id', 1)])
def test_invalid_ids(key, value, forbid_report):
    ids = {**IDS, key: value}
    with pytest.raises(ValueError, match=key):
        evidence.stored_rollout_record_set_evidence_entry(
            [], expected_task_ids=['present'], provenance={}, **ids)


@pytest.mark.parametrize('value', [None, [('source', 'fake')]])
def test_invalid_provenance(value, forbid_report):
    with pytest.raises(ValueError, match='provenance'):
        evidence.stored_rollout_record_set_evidence_entry(
            [], expected_task_ids=['present'], provenance=value, **IDS)


def test_corrupt_json_propagates(tmp_path):
    stored = _save(tmp_path, 'bad', 'present')
    stored['record_path'].write_bytes(b'{')
    with pytest.raises(json.JSONDecodeError):
        _entry([stored], ['present'])


def test_image_mismatch_propagates(tmp_path):
    stored = _save(tmp_path, 'bad', 'present')
    (stored['image_directory'] / 'fake.png').write_bytes(b'changed')
    with pytest.raises(ValueError, match='画像実体がマニフェストと不一致'):
        _entry([stored], ['present'])


def test_calls_report_once_with_provenance_snapshot(monkeypatch):
    class Provenance(dict):
        def __iter__(self):
            return iter(())

        def keys(self):
            return []

        def items(self):
            pytest.fail('上書きされた items を呼び出しました')

    provenance = Provenance(source='fake')
    expected = ['present']
    entries = []
    report = report_stored_rollout_record_set(entries, expected_task_ids=expected)
    calls = []

    def observe(record_entries, *, expected_task_ids):
        calls.append((record_entries, expected_task_ids))
        provenance['source'] = 'changed during read'
        return report

    monkeypatch.setattr(evidence, 'report_stored_rollout_record_set', observe)
    entry = evidence.stored_rollout_record_set_evidence_entry(
        entries, expected_task_ids=expected, provenance=provenance, **IDS)
    provenance['source'] = 'changed after return'
    assert len(calls) == 1
    assert calls[0][0] is entries
    assert calls[0][1] is expected
    assert entry['report'] is report
    assert type(entry['provenance']) is dict
    assert entry['provenance'] == {'source': 'fake'}
