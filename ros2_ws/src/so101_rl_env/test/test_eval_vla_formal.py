"""画像方策の正式評価の入口（登録の読み込み・照合・合否の組み立て）を試験する。

登録ファイル中の値（pass_line を含む）はすべて試験用の値であり、実際の合格線ではない。
"""

import copy
import hashlib
import json
from types import SimpleNamespace

import pytest

from so101_rl_env import eval_vla

CODE_NAMES = ('eval_vla.py', 'act_common.py', 'render_episode.py', 'task_templates.py')


def _registration():
    return {
        'schema_version': 2,
        'checkpoint_sha256': {'model.safetensors': 'a' * 64, 'config.json': 'b' * 64},
        'task_set': {'set_id': 'set-x', 'sha256': 'c' * 64},
        # ゲート・画像・デバイスも合成の明示値で、正式値ではない。
        'conditions': {'action_mode': 'delta', 'language': 'ja', 'template': 'base',
                       'inference_seed': 0, 'close_gate_radius': None,
                       'gate_discard_chunk': False, 'image_size': 128, 'device': 'cpu'},
        'pass_line': {'value': 0.5, 'min_successes': 4},  # 試験用の値
        'code_sha256': {name: 'd' * 64 for name in CODE_NAMES},
    }


def _observed():
    return {
        'registry_given': True,
        'registry_set': 'set-x',
        'registry_error': None,
        'verification': {'ok': True, 'reasons': []},
        'tasks_sha256': 'c' * 64,
        'max_tasks': None,
        'seed': 0,
        'action_mode': 'delta',
        'language': 'ja',
        'template': 'base',
        'close_gate_radius': None,
        'gate_discard_chunk': False,
        'image_size': 128,
        'device': 'cpu',
        'checkpoint_is_dir': True,
        'checkpoint_hashes': {'model.safetensors': 'a' * 64, 'config.json': 'b' * 64},
        'code_hashes': {name: 'd' * 64 for name in CODE_NAMES},
    }


def _write(tmp_path, data):
    path = tmp_path / 'reg.json'
    path.write_text(json.dumps(data), encoding='utf-8')
    return path


def test_load_valid_registration(tmp_path):
    assert eval_vla.load_formal_registration(_write(tmp_path, _registration())) == _registration()


@pytest.mark.parametrize('key', ['checkpoint_sha256', 'task_set', 'conditions',
                                 'pass_line', 'code_sha256'])
def test_load_rejects_missing_section(tmp_path, key):
    data = _registration()
    del data[key]
    with pytest.raises(ValueError, match=key):
        eval_vla.load_formal_registration(_write(tmp_path, data))


def test_load_rejects_schema_version_mismatch(tmp_path):
    data = _registration()
    data['schema_version'] = 1
    with pytest.raises(ValueError, match='schema_version'):
        eval_vla.load_formal_registration(_write(tmp_path, data))


def test_load_rejects_null_inference_seed(tmp_path):
    data = _registration()
    data['conditions']['inference_seed'] = None
    with pytest.raises(ValueError, match='inference_seed'):
        eval_vla.load_formal_registration(_write(tmp_path, data))


@pytest.mark.parametrize('radius', [-0.03, 0, '0.03', True])
def test_load_rejects_invalid_close_gate_radius(tmp_path, radius):
    data = _registration()
    data['conditions']['close_gate_radius'] = radius
    with pytest.raises(ValueError, match='close_gate_radius'):
        eval_vla.load_formal_registration(_write(tmp_path, data))


@pytest.mark.parametrize('key', ['value', 'min_successes'])
def test_load_rejects_missing_pass_line_field(tmp_path, key):
    data = _registration()
    del data['pass_line'][key]
    with pytest.raises(ValueError, match=key):
        eval_vla.load_formal_registration(_write(tmp_path, data))


def test_load_rejects_missing_code_file(tmp_path):
    data = _registration()
    del data['code_sha256']['act_common.py']
    with pytest.raises(ValueError, match='code_sha256'):
        eval_vla.load_formal_registration(_write(tmp_path, data))


def test_load_rejects_invalid_json(tmp_path):
    path = tmp_path / 'reg.json'
    path.write_text('{', encoding='utf-8')
    with pytest.raises(ValueError):
        eval_vla.load_formal_registration(path)


def test_mismatches_empty_when_all_match():
    assert eval_vla.formal_mismatches(_registration(), _observed()) == []


def _mutate(**changes):
    observed = _observed()
    observed.update(changes)
    return observed


@pytest.mark.parametrize('observed, expected', [
    (_mutate(checkpoint_hashes={'model.safetensors': 'e' * 64, 'config.json': 'b' * 64}),
     'checkpoint_sha256_mismatch: model.safetensors'),
    (_mutate(checkpoint_hashes={'model.safetensors': 'a' * 64, 'config.json': None}),
     'checkpoint_file_missing: config.json'),
    (_mutate(checkpoint_is_dir=False), 'checkpoint_not_local_dir'),
    (_mutate(tasks_sha256='e' * 64), 'task_set_sha256_mismatch'),
    (_mutate(registry_set='other'), 'set_id_mismatch'),
    (_mutate(action_mode='absolute'), 'action_mode_mismatch'),
    (_mutate(language='en'), 'language_mismatch'),
    (_mutate(template='other'), 'template_mismatch'),
    (_mutate(seed=1), 'seed_mismatch'),
    (_mutate(seed=None), 'seed_not_given'),
    (_mutate(max_tasks=3), 'max_tasks_not_allowed'),
    (_mutate(registry_given=False), 'registry_not_given'),
    (_mutate(verification={'ok': False, 'reasons': ['set_mismatch']}),
     'registry:set_mismatch'),
    (_mutate(registry_error='boom'), 'registry_error: boom'),
    (_mutate(code_hashes={**_observed()['code_hashes'], 'eval_vla.py': 'e' * 64}),
     'code_sha256_mismatch: eval_vla.py'),
    (_mutate(code_hashes={**_observed()['code_hashes'], 'task_templates.py': None}),
     'code_file_missing: task_templates.py'),
    (_mutate(gate_discard_chunk=True), 'gate_discard_chunk_mismatch'),
    (_mutate(gate_discard_chunk=0), 'gate_discard_chunk_mismatch'),
    (_mutate(image_size=64), 'image_size_mismatch'),
    (_mutate(device='cuda'), 'device_mismatch'),
    (_mutate(verification=None), 'registry_verification_missing'),
    (_mutate(verification={'ok': False, 'reasons': []}), 'registry:verification_failed'),
    (_mutate(seed=False), 'seed_mismatch'),
    (_mutate(image_size=128.0), 'image_size_mismatch'),
    (_mutate(close_gate_radius=False), 'close_gate_radius_mismatch'),
    (_mutate(checkpoint_hashes={**_observed()['checkpoint_hashes'], 'extra.bin': 'f' * 64}),
     'checkpoint_file_unregistered: extra.bin'),
    (_mutate(code_hashes={**_observed()['code_hashes'], 'extra.py': 'f' * 64}),
     'code_file_unregistered: extra.py'),
])
def test_mismatch_reasons(observed, expected):
    reasons = eval_vla.formal_mismatches(_registration(), observed)
    assert any(reason.startswith(expected) for reason in reasons), reasons


@pytest.mark.parametrize('registered_radius, observed_radius, reasons', [
    (0.03, None, ['close_gate_radius_mismatch: None != 0.03']),
    (None, 0.03, ['close_gate_radius_mismatch: 0.03 != None']),
    (0.03, 0.05, ['close_gate_radius_mismatch: 0.05 != 0.03']),
    (0.03, 0.03, []),
])
def test_close_gate_radius_mismatch(registered_radius, observed_radius, reasons):
    registration = _registration()
    registration['conditions']['close_gate_radius'] = registered_radius
    observed = _mutate(close_gate_radius=observed_radius)
    assert eval_vla.formal_mismatches(registration, observed) == reasons


def test_outcome_pass_at_exact_min_successes():
    qualification, outcome = eval_vla.build_formal_outcome(_registration(), 4, 8, 8)
    assert qualification == {'qualified': True, 'reasons': []}
    assert outcome == {'successes': 4, 'episodes': 8, 'pass_line': 0.5, 'pass': True}


def test_outcome_fail_one_short():
    _, outcome = eval_vla.build_formal_outcome(_registration(), 3, 8, 8)
    assert outcome['pass'] is False


def test_outcome_none_when_results_incomplete():
    qualification, outcome = eval_vla.build_formal_outcome(_registration(), 8, 7, 8)
    assert qualification == {'qualified': False, 'reasons': ['results_incomplete']}
    assert outcome is None


def test_code_paths_cover_provenance_files():
    assert [path.name for path in eval_vla._code_paths()] == list(CODE_NAMES)


def test_checkpoint_file_hashes_enumerates_all_files(tmp_path):
    (tmp_path / 'config.json').write_text('{}', encoding='utf-8')
    (tmp_path / 'sub').mkdir()
    (tmp_path / 'sub' / 'extra.bin').write_bytes(b'x')
    hashes = eval_vla.checkpoint_file_hashes(tmp_path)
    assert set(hashes) == {'config.json', 'sub/extra.bin'}
    assert all(len(digest) == 64 for digest in hashes.values())


def _argv(tmp_path, *extra):
    return ['--checkpoint', str(tmp_path), '--tasks', str(tmp_path / 'absent_tasks.json'),
            '--out', str(tmp_path / 'out.json'), '--purpose', 'formal', *extra]


def test_main_formal_without_registration_stops_early(tmp_path):
    with pytest.raises(SystemExit, match='formal_registration_missing'):
        eval_vla.main(_argv(tmp_path))
    assert not (tmp_path / 'out.json').exists()


def test_main_reference_with_registration_stops_early(tmp_path):
    argv = [value if value != 'formal' else 'fixed_diagnostic' for value in _argv(tmp_path)]
    with pytest.raises(SystemExit, match='formal_registration_unexpected'):
        eval_vla.main([*argv, '--formal-registration', str(tmp_path / 'reg.json')])
    assert not (tmp_path / 'out.json').exists()


def test_main_formal_does_not_overwrite_an_existing_output(tmp_path):
    (tmp_path / 'out.json').write_text('reference result', encoding='utf-8')
    with pytest.raises(SystemExit, match='formal_output_exists'):
        eval_vla.main(_argv(tmp_path, '--formal-registration', str(tmp_path / 'reg.json')))
    assert (tmp_path / 'out.json').read_text(encoding='utf-8') == 'reference result'


@pytest.mark.parametrize('linked', [False, True, 'hard'])
def test_main_output_must_not_be_an_input(tmp_path, linked):
    tasks = tmp_path / 'absent_tasks.json'
    tasks.write_text('{}', encoding='utf-8')
    argv = [value if value != 'formal' else 'fixed_diagnostic' for value in _argv(tmp_path)]
    if linked == 'hard':
        (tmp_path / 'out.json').hardlink_to(tasks)
    elif linked:
        (tmp_path / 'out.json').symlink_to(tasks)
    else:
        argv[argv.index(str(tmp_path / 'out.json'))] = str(tasks)
    with pytest.raises(SystemExit, match='output_is_input'):
        eval_vla.main(argv)
    assert tasks.read_text(encoding='utf-8') == '{}'


def test_main_formal_with_absent_registration_stops_early(tmp_path):
    with pytest.raises(SystemExit, match='formal_registration_invalid'):
        eval_vla.main(_argv(tmp_path, '--formal-registration', str(tmp_path / 'none.json')))
    assert not (tmp_path / 'out.json').exists()


def test_main_formal_with_mismatch_stops_before_loading(tmp_path):
    registration = _write(tmp_path, copy.deepcopy(_registration()))
    with pytest.raises(SystemExit, match='formal_mismatch'):
        eval_vla.main(_argv(tmp_path, '--formal-registration', str(registration)))
    assert not (tmp_path / 'out.json').exists()


@pytest.mark.parametrize('key', ['action_mode', 'language', 'template', 'inference_seed',
                                 'close_gate_radius', 'gate_discard_chunk', 'image_size',
                                 'device'])
def test_load_rejects_missing_condition(tmp_path, key):
    data = _registration()
    del data['conditions'][key]
    with pytest.raises(ValueError, match=key):
        eval_vla.load_formal_registration(_write(tmp_path, data))


@pytest.mark.parametrize('section', [None, 'task_set', 'conditions', 'pass_line'])
def test_load_rejects_extra_key(tmp_path, section):
    data = _registration()
    (data if section is None else data[section])['typo_key'] = 1
    with pytest.raises(ValueError, match='typo_key'):
        eval_vla.load_formal_registration(_write(tmp_path, data))


@pytest.mark.parametrize('digest', ['a' * 63, 'A' * 64, 'g' * 64, 123, None])
@pytest.mark.parametrize('where', ['checkpoint', 'code', 'task_set'])
def test_load_rejects_invalid_sha256(tmp_path, where, digest):
    data = _registration()
    if where == 'task_set':
        data['task_set']['sha256'] = digest
    elif where == 'checkpoint':
        data['checkpoint_sha256']['config.json'] = digest
    else:
        data['code_sha256']['eval_vla.py'] = digest
    with pytest.raises(ValueError):
        eval_vla.load_formal_registration(_write(tmp_path, data))


@pytest.mark.parametrize('key, value', [
    ('gate_discard_chunk', 'false'), ('gate_discard_chunk', 0),
    ('gate_discard_chunk', None), ('image_size', 0), ('image_size', True),
    ('image_size', '128'), ('inference_seed', True), ('inference_seed', '0'),
    ('device', ''), ('template', None),
])
def test_load_rejects_invalid_condition_type(tmp_path, key, value):
    data = _registration()
    data['conditions'][key] = value
    with pytest.raises(ValueError, match=key):
        eval_vla.load_formal_registration(_write(tmp_path, data))


def test_load_rejects_chunk_discard_without_radius(tmp_path):
    data = _registration()
    data['conditions']['gate_discard_chunk'] = True
    with pytest.raises(ValueError, match='close_gate_radius'):
        eval_vla.load_formal_registration(_write(tmp_path, data))


@pytest.mark.parametrize('name', ['../outside.bin', '/abs.bin', 'a/../../b.bin',
                                  './model.bin', 'a//b.bin', 'dir/'])
def test_load_rejects_checkpoint_path_escape(tmp_path, name):
    data = _registration()
    data['checkpoint_sha256'] = {name: 'a' * 64}
    with pytest.raises(ValueError, match='checkpoint_sha256'):
        eval_vla.load_formal_registration(_write(tmp_path, data))


@pytest.mark.parametrize('text', ['{"schema_version": 2, "schema_version": 2}',
                                  '{"schema_version": NaN}'])
def test_load_rejects_duplicate_or_nonfinite_json(tmp_path, text):
    path = tmp_path / 'reg.json'
    path.write_text(text, encoding='utf-8')
    with pytest.raises(ValueError):
        eval_vla.load_formal_registration(path)


def test_load_rejects_nonfinite_number_and_bool_schema(tmp_path):
    path = _write(tmp_path, _registration())
    path.write_text(path.read_text().replace('0.5', '1e999'), encoding='utf-8')
    with pytest.raises(ValueError, match='非有限'):
        eval_vla.load_formal_registration(path)
    data = _registration()
    data['schema_version'] = True
    with pytest.raises(ValueError, match='schema_version'):
        eval_vla.load_formal_registration(_write(tmp_path, data))


def test_registered_chunk_discard_must_match_observed():
    registration = _registration()
    registration['conditions'].update(close_gate_radius=0.1, gate_discard_chunk=True)
    observed = _mutate(close_gate_radius=0.1, gate_discard_chunk=True)
    assert eval_vla.formal_mismatches(registration, observed) == []
    observed['gate_discard_chunk'] = False
    assert eval_vla.formal_mismatches(registration, observed) == [
        'gate_discard_chunk_mismatch: False != True']


def test_precheck_wires_all_conditions_with_synthetic_files(tmp_path):
    """実ファイルのハッシュで入口だけを照合する。正式評価は起動しない。"""
    tasks = tmp_path / 'tasks.json'
    tasks.write_bytes(b'synthetic tasks')
    checkpoint = tmp_path / 'checkpoint'
    checkpoint.mkdir()
    (checkpoint / 'model.bin').write_bytes(b'synthetic weights')
    registration = _registration()
    registration['task_set']['sha256'] = hashlib.sha256(b'synthetic tasks').hexdigest()
    registration['checkpoint_sha256'] = {
        'model.bin': hashlib.sha256(b'synthetic weights').hexdigest()}
    registration['code_sha256'] = eval_vla.code_hashes_by_name(eval_vla._code_paths())
    registration['conditions'].update(close_gate_radius=0.1, gate_discard_chunk=True)
    args = SimpleNamespace(
        tasks=str(tasks), checkpoint=str(checkpoint), registry='synthetic',
        registry_set='set-x', max_tasks=None, seed=0, action_mode='delta',
        language='ja', template='base', close_gate_radius=0.1,
        gate_discard_chunk=True, image_size=128, device='cpu')
    verification = {'ok': True, 'reasons': []}
    assert eval_vla._formal_precheck(args, registration, verification, None) is None
    for key, value in [('gate_discard_chunk', False), ('image_size', 64),
                       ('device', 'cuda'), ('close_gate_radius', None)]:
        changed = copy.copy(args)
        setattr(changed, key, value)
        with pytest.raises(SystemExit, match=f'{key}_mismatch'):
            eval_vla._formal_precheck(changed, registration, verification, None)
    (checkpoint / 'model.bin').write_bytes(b'tampered')
    with pytest.raises(SystemExit, match='checkpoint_sha256_mismatch'):
        eval_vla._formal_precheck(args, registration, verification, None)


def test_precheck_rejects_unregistered_checkpoint_file(tmp_path):
    tasks = tmp_path / 'tasks.json'
    tasks.write_bytes(b'synthetic tasks')
    checkpoint = tmp_path / 'checkpoint'
    checkpoint.mkdir()
    (checkpoint / 'model.bin').write_bytes(b'w')
    (checkpoint / 'injected.bin').write_bytes(b'x')
    registration = _registration()
    registration['task_set']['sha256'] = hashlib.sha256(b'synthetic tasks').hexdigest()
    registration['checkpoint_sha256'] = {'model.bin': hashlib.sha256(b'w').hexdigest()}
    registration['code_sha256'] = eval_vla.code_hashes_by_name(eval_vla._code_paths())
    args = SimpleNamespace(
        tasks=str(tasks), checkpoint=str(checkpoint), registry='synthetic',
        registry_set='set-x', max_tasks=None, seed=0, action_mode='delta',
        language='ja', template='base', close_gate_radius=None,
        gate_discard_chunk=False, image_size=128, device='cpu')
    with pytest.raises(SystemExit, match='checkpoint_file_unregistered: injected.bin'):
        eval_vla._formal_precheck(args, registration, {'ok': True, 'reasons': []}, None)


def test_main_cli_wires_chunk_discard_into_precheck(tmp_path):
    registration = _write(tmp_path, _registration())
    with pytest.raises(SystemExit, match='gate_discard_chunk_mismatch'):
        eval_vla.main(_argv(tmp_path, '--formal-registration', str(registration),
                            '--close-gate-radius', '0.1', '--gate-discard-chunk',
                            '--image-size', '64', '--device', 'cpu'))
    assert not (tmp_path / 'out.json').exists()
