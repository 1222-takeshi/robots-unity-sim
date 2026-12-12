"""台帳経路（eval_batch / eval_pipeline）と子入口（eval_vla / diag_act）の実 CLI 結合テスト。"""

from copy import deepcopy
import json
from pathlib import Path
import subprocess
import sys
import types

import numpy as np
import pytest

from so101_rl_env import eval_batch, eval_pipeline, eval_vla, task_registry
from so101_rl_env.eval_records import read_json
from so101_rl_env.object_definition_client import (
    ObjectDefinitionError,
    REPO_ENV_VAR,
    RESOLVED_OBJECT_KEY,
    load_generation_context,
)
from so101_rl_env.pickplace import PickPlaceEnv, generate_tasks, tasks_to_jsonable


def _repo_root() -> Path:
    root = Path(__file__).resolve().parents[4]
    if (root / 'object_definitions' / 'index.yaml').is_file():
        return root
    tools_link = root / 'tools'
    if tools_link.exists():
        candidate = tools_link.resolve().parent
        if (candidate / 'object_definitions' / 'index.yaml').is_file():
            return candidate
    return root


@pytest.fixture(autouse=True)
def _set_repo_env(monkeypatch):
    monkeypatch.setenv(REPO_ENV_VAR, str(_repo_root()))


def _valid_legacy_row(color='red', *, template_id=None):
    row = {'color': color, 'block_pos': [0.2, 0.0, 0.02]}
    if template_id is not None:
        row['template_id'] = template_id
    return row


def _make_batch_env(tmp_path, rows):
    tasks_path = tmp_path / 'tasks.json'
    tasks_path.write_text(json.dumps({'tasks': rows}), encoding='utf-8')
    registry = {'schema_version': 1, 'task_sets': {}}
    entry = task_registry.register_task_set(
        registry, 'fixed', tasks_path, 42, ['fixed_diagnostic', 'formal'], 'reg-2')
    registry_path = tmp_path / 'task_sets.json'
    task_registry.save_registry(registry_path, registry)

    checkpoint = tmp_path / 'checkpoint'
    checkpoint.mkdir()
    (checkpoint / 'config.json').write_text('{"device": "cpu"}', encoding='utf-8')
    dataset = tmp_path / 'dataset'
    dataset.mkdir()
    (dataset / 'data').write_bytes(b'fixture')

    row = {
        'row_key': 'run-row', 'run_id': 'run-1', 'train_seed': 42, 'step': 100,
        'entry': 'diagnostic', 'purpose': 'fixed_diagnostic', 'task_set_id': 'fixed',
        'checkpoint': str(checkpoint), 'original_checkpoint': None,
        'dataset_root': str(dataset), 'dataset_repo_id': 'test/dataset',
        'n_action_steps': 10, 'gate': {'state': 'passed', 'reason': None},
    }
    spec = {'batch_id': 'batch-real-cli', 'registration_ref': 'reg-2', 'rows': [row]}
    return types.SimpleNamespace(
        spec=spec, row=row, registry=registry, entry=entry,
        registry_path=registry_path, tasks_path=tasks_path,
        checkpoint=checkpoint, dataset=dataset,
    )


def test_eval_batch_build_plan_real_cli_valid_legacy_row(tmp_path):
    env = _make_batch_env(tmp_path, [_valid_legacy_row('red')])
    expected_prov = load_generation_context().provenance

    plan = eval_batch.build_plan(env.spec, env.registry, {})
    row, = plan['rows']
    assert row['object_definition'] == expected_prov['object_definition']
    assert row['object_definition_repo_commit'] == expected_prov['object_definition_repo_commit']
    assert row['object_definition']['type_id'] == 'block_cube_40'
    assert len(row['object_definition_repo_commit']) >= 40


@pytest.mark.parametrize('bad_row', [
    {'color': 'red', 'block_pos': [0.2, 0.0, 0.99]},
    {'color': 'red', 'block_pos': [0.2, 0.0, 0.02], 'type_id': 'block_cube_40'},
    {
        'color': 'red', 'block_pos': [0.2, 0.0, 0.02],
        'type_id': 'block_cube_40', 'schema_version': 1, 'definition_version': 1,
        'normalized_text_sha256': '0' * 64,
    },
])
def test_eval_batch_build_plan_real_cli_rejects_invalid_row(tmp_path, bad_row):
    env = _make_batch_env(tmp_path, [bad_row])
    with pytest.raises(ValueError, match='run-row:'):
        eval_batch.build_plan(env.spec, env.registry, {})


@pytest.mark.parametrize('entry_kind', ['formal', 'image', 'diagnostic'])
def test_eval_batch_run_evaluation_real_cli_rejects_child_provenance_mismatch(
        tmp_path, entry_kind):
    env = _make_batch_env(tmp_path, [_valid_legacy_row('red')])
    env.row.update(
        entry=entry_kind,
        purpose='formal' if entry_kind == 'formal' else 'fixed_diagnostic',
        n_action_steps=10 if entry_kind == 'diagnostic' else None,
    )
    plan = eval_batch.build_plan(env.spec, env.registry, {})
    batch_dir = tmp_path / 'batch'
    eval_batch.write_plan(batch_dir, plan)

    bad_prov = {
        'object_definition': deepcopy(plan['rows'][0]['object_definition']),
        'object_definition_repo_commit': '0' * 40,
    }

    def runner(command, **kwargs):
        output = Path(command[command.index('--out') + 1])
        res = {
            'index': 0, 'color': 'red', 'success': True,
            'failure_stage': None, 'steps': 3,
        }
        if entry_kind in {'formal', 'image'}:
            res['block_pos'] = [0.2, 0.0, 0.02]
            data = {
                'summary': {'official_outcome': None, 'provenance': bad_prov},
                'results': [res],
            }
        else:
            res['object_pos'] = [0.2, 0.0, 0.02]
            data = {'provenance': bad_prov, 'results': [res]}
        output.write_text(json.dumps(data), encoding='utf-8')
        return subprocess.CompletedProcess(command, 0)

    counts = eval_batch.run_evaluation(
        batch_dir, python=sys.executable, src_dir=tmp_path,
        registry_path=env.registry_path, runner=runner,
    )
    assert counts['completed'] == 0
    assert counts['failed'] == 1
    record = read_json(batch_dir / 'rows' / 'run-row' / 'eval_record.json')
    assert record['execution_state'] == 'failed'
    assert 'object_definition_repo_commit_mismatch' in record['anomalies']


def test_eval_batch_run_evaluation_real_cli_preflight_detects_tampered_plan(tmp_path):
    env = _make_batch_env(tmp_path, [_valid_legacy_row('red')])
    plan = eval_batch.build_plan(env.spec, env.registry, {})
    plan['rows'][0]['object_definition_repo_commit'] = 'f' * 40
    batch_dir = tmp_path / 'batch'
    eval_batch.write_plan(batch_dir, plan)

    def unexpected_runner(*args, **kwargs):
        pytest.fail('runner must not be invoked when plan provenance mismatches')

    with pytest.raises(ValueError, match='object_definition_repo_commit_mismatch'):
        eval_batch.run_evaluation(
            batch_dir, python=sys.executable, src_dir=tmp_path,
            registry_path=env.registry_path, runner=unexpected_runner,
        )


def _make_pipeline_plan(tmp_path, monkeypatch, rows, *, stages=None):
    monkeypatch.setenv('HOME', str(tmp_path))
    output = tmp_path / 'eval_out'
    output.mkdir()
    registration_path = output / 'formal_registration.json'
    registration = {'code_sha256': {'eval_vla.py': 'registered-hash'}}
    registration_path.write_text(json.dumps(registration), encoding='utf-8')

    tasks_path = tmp_path / 'tasks.json'
    tasks_path.write_text(json.dumps({'tasks': rows}), encoding='utf-8')
    registry_path = tmp_path / 'registry.json'
    registry = task_registry.load_registry(registry_path)
    task_registry.register_task_set(
        registry, 'main', tasks_path, 0, ['formal', 'fixed_diagnostic'], 'reg-2')
    task_registry.save_registry(registry_path, registry)

    if stages is None:
        stages = [
            {'id': 'formal', 'kind': 'formal_eval', 'task_set': 'main'},
            {'id': 'subset', 'kind': 'derive_tasks', 'source_set': 'main',
             'filter': {'color': 'red'}, 'expected_count': 1, 'needs': ['formal']},
        ]
    plan = {
        'schema_version': 2,
        'round_id': 'stage2a-test',
        'output_dir': str(output),
        'runtime': {
            'python': sys.executable,
            'src_dir': str(Path(eval_pipeline.__file__).resolve().parents[1]),
            'env': {},
        },
        'training': {'run_dir': str(tmp_path / 'train'), 'expected_steps': 100},
        'checkpoints': {'final': '000100', 'intermediate': []},
        'registry': str(registry_path),
        'formal_registration': {
            'path': 'formal_registration.json',
            'sha256': task_registry.file_sha256(registration_path),
        },
        'dataset': {'root': str(tmp_path / 'dataset'), 'repo_id': 'dataset'},
        'conditions': {
            'action_mode': 'delta', 'language': 'ja', 'template': 'base',
            'seed': 0, 'close_gate_radius': 0.03, 'gate_discard_chunk': False,
            'image_size': 128, 'device': 'cpu',
        },
        'stages': stages,
    }
    plan_path = tmp_path / 'plan.json'
    plan_path.write_text(json.dumps(plan), encoding='utf-8')
    return plan, plan_path, output, tasks_path, registration


def _write_fake_eval_output(info, registration, provenance, count):
    command = info['command']
    tasks_arg = command[command.index('--tasks') + 1]
    ckpt_arg = command[command.index('--checkpoint') + 1]
    info['output_dir'].mkdir(exist_ok=True)
    data = {
        'summary': {
            'purpose': 'formal',
            'provenance': {
                'purpose': 'formal',
                'checkpoint': ckpt_arg,
                'tasks_sha256': task_registry.file_sha256(tasks_arg),
                'code_fingerprints': {'/src/eval_vla.py': 'registered-hash'},
                'n_results': count,
                **deepcopy(provenance),
            },
            'formal_registration': registration,
            'formal_qualification': {'qualified': True},
            'official_outcome': {'pass': True},
        },
        'results': [{} for _ in range(count)],
    }
    (info['output_dir'] / 'result.json').write_text(json.dumps(data), encoding='utf-8')
    return 0


def test_eval_pipeline_real_cli_execution_conditions_and_raw_derive_tasks(tmp_path, monkeypatch):
    ctx = load_generation_context()
    legacy_ref = ctx.legacy_reference
    legacy_row = _valid_legacy_row('red', template_id='base')
    explicit_row = {
        'color': 'blue',
        'block_pos': [0.22, -0.05, 0.02],
        'template_id': 'base',
        'type_id': legacy_ref['type_id'],
        'schema_version': legacy_ref['schema_version'],
        'definition_version': legacy_ref['definition_version'],
        'normalized_text_sha256': legacy_ref['normalized_text_sha256'],
    }
    stages = [
        {'id': 'subset_legacy', 'kind': 'derive_tasks', 'source_set': 'main',
         'filter': {'color': 'red'}, 'expected_count': 1},
        {'id': 'subset_explicit', 'kind': 'derive_tasks', 'source_set': 'main',
         'filter': {'color': 'blue'}, 'expected_count': 1},
    ]
    _, plan_path, output_dir, source_path, _ = _make_pipeline_plan(
        tmp_path, monkeypatch, [legacy_row, explicit_row], stages=stages)

    assert eval_pipeline.run_pipeline(plan_path) is None
    state = read_json(output_dir / eval_pipeline.STATE_FILE)
    assert state['execution_conditions'] == ctx.provenance

    legacy_out = read_json(output_dir / 'subset_legacy' / 'tasks.json')
    assert legacy_out == {
        'source': str(source_path),
        'source_sha256': task_registry.file_sha256(source_path),
        'filter': {'color': 'red'},
        'count': 1,
        'tasks': [legacy_row],
    }
    assert RESOLVED_OBJECT_KEY not in legacy_out['tasks'][0]
    assert 'type_id' not in legacy_out['tasks'][0]

    explicit_out = read_json(output_dir / 'subset_explicit' / 'tasks.json')
    assert explicit_out['tasks'] == [explicit_row]
    assert RESOLVED_OBJECT_KEY not in explicit_out['tasks'][0]


def test_eval_pipeline_real_cli_rejects_invalid_registry_input_before_start(tmp_path, monkeypatch):
    _, plan_path, output_dir, _, _ = _make_pipeline_plan(
        tmp_path, monkeypatch, [{'color': 'red', 'block_pos': [0.2, 0.0, 0.99]}])

    def unexpected_runner(*args):
        pytest.fail('runner must not be called when registry input is invalid')

    reason = eval_pipeline.run_pipeline(plan_path, unexpected_runner)
    assert reason is not None
    assert not (output_dir / eval_pipeline.STATE_FILE).exists()


def test_eval_pipeline_real_cli_detects_tampered_state_result_and_derived_output(
        tmp_path, monkeypatch):
    ctx = load_generation_context()
    rows = [_valid_legacy_row('red'), _valid_legacy_row('blue')]
    plan, plan_path, output_dir, _, registration = _make_pipeline_plan(
        tmp_path, monkeypatch, rows)
    state_path = output_dir / eval_pipeline.STATE_FILE

    # 1. まず formal と derive_tasks を正常に完了させる。
    def runner(stage, info):
        if stage['kind'] == 'formal_eval':
            return _write_fake_eval_output(info, registration, ctx.provenance, len(rows))
        return eval_pipeline._derive_tasks(
            plan, stage, task_registry.load_registry(plan['registry']), ctx)

    assert eval_pipeline.run_pipeline(plan_path, runner) is None
    clean_state = read_json(state_path)
    assert clean_state['execution_conditions'] == ctx.provenance

    # 2. state の execution_conditions を改変した再開が検出され、上書きされないこと。
    tampered_state = deepcopy(clean_state)
    tampered_state['execution_conditions']['object_definition_repo_commit'] = '0' * 40
    eval_pipeline.run_manifest.write_manifest(state_path, tampered_state)
    reason = eval_pipeline.run_pipeline(
        plan_path, lambda *args: pytest.fail('must not run'))
    assert 'state.execution_conditions.object_definition_repo_commit mismatch' in reason
    assert read_json(state_path) == tampered_state

    # 3. 結果 provenance の不一致が再開時に検出されること（outputs ハッシュを揃えても検出）。
    eval_pipeline.run_manifest.write_manifest(state_path, clean_state)
    result_path = output_dir / 'formal' / 'result.json'
    original_result = result_path.read_text(encoding='utf-8')
    tampered_result = json.loads(original_result)
    tampered_result['summary']['provenance']['object_definition']['type_id'] = 'other'
    result_path.write_text(json.dumps(tampered_result), encoding='utf-8')
    rehashed_state = deepcopy(clean_state)
    rehashed_state['stages']['formal']['outputs']['formal/result.json'] = (
        task_registry.file_sha256(result_path))
    eval_pipeline.run_manifest.write_manifest(state_path, rehashed_state)
    reason = eval_pipeline.run_pipeline(
        plan_path, lambda *args: pytest.fail('must not run'))
    assert 'provenance.object_definition mismatch' in reason

    # 4. derive_tasks の保存出力を不正化（z=0.99）して outputs ハッシュを揃えても、
    #    実 CLI loader による完了段照合で検出されること。
    result_path.write_text(original_result, encoding='utf-8')
    derived_path = output_dir / 'subset' / 'tasks.json'
    tampered_derived = read_json(derived_path)
    tampered_derived['tasks'][0]['block_pos'] = [0.2, 0.0, 0.99]
    derived_path.write_text(json.dumps(tampered_derived), encoding='utf-8')
    derived_state = deepcopy(clean_state)
    derived_state['stages']['subset']['outputs']['subset/tasks.json'] = (
        task_registry.file_sha256(derived_path))
    eval_pipeline.run_manifest.write_manifest(state_path, derived_state)
    reason = eval_pipeline.run_pipeline(
        plan_path, lambda *args: pytest.fail('must not run'))
    assert reason is not None
    assert 'subset:' in reason


def _install_fake_lerobot_for_act(monkeypatch):
    torch = pytest.importorskip('torch')

    class _FakeFeature:
        def __init__(self, shape):
            self.shape = shape

    class _FakePolicy:
        def __init__(self):
            self.config = types.SimpleNamespace(
                input_features={
                    'observation.environment_state': _FakeFeature((7,)),
                },
                device='cpu',
                n_action_steps=1,
            )

        @classmethod
        def from_pretrained(cls, path):
            return cls()

        def eval(self):
            return self

        def reset(self):
            pass

        def select_action(self, batch):
            return torch.zeros((1, 6), dtype=torch.float32)

    class _FakeDataset:
        def __init__(self, repo_id, root):
            self.meta = types.SimpleNamespace(
                stats={
                    'observation.state': {
                        'mean': np.zeros(6, dtype=np.float32),
                        'std': np.ones(6, dtype=np.float32),
                    },
                    'observation.object_state': {
                        'mean': np.zeros(7, dtype=np.float32),
                        'std': np.ones(7, dtype=np.float32),
                    },
                    'action': {
                        'mean': np.zeros(6, dtype=np.float32),
                        'std': np.ones(6, dtype=np.float32),
                    },
                },
                features={},
            )

    lerobot_mod = types.ModuleType('lerobot')
    lerobot_mod.__version__ = '0.0-test'
    ds_mod = types.ModuleType('lerobot.datasets.lerobot_dataset')
    ds_mod.LeRobotDataset = _FakeDataset
    act_mod = types.ModuleType('lerobot.policies.act.modeling_act')
    act_mod.ACTPolicy = _FakePolicy
    proc_mod = types.ModuleType('lerobot.policies.act.processor_act')
    proc_mod.make_act_pre_post_processors = (
        lambda cfg, dataset_stats=None: (lambda b: b, lambda a: a)
    )
    for name, mod in (
        ('lerobot', lerobot_mod),
        ('lerobot.datasets', types.ModuleType('lerobot.datasets')),
        ('lerobot.datasets.lerobot_dataset', ds_mod),
        ('lerobot.policies', types.ModuleType('lerobot.policies')),
        ('lerobot.policies.act', types.ModuleType('lerobot.policies.act')),
        ('lerobot.policies.act.modeling_act', act_mod),
        ('lerobot.policies.act.processor_act', proc_mod),
    ):
        monkeypatch.setitem(sys.modules, name, mod)


@pytest.mark.parametrize('use_registry', [False, True])
def test_diag_act_main_real_cli_loader_and_provenance(tmp_path, monkeypatch, use_registry):
    pytest.importorskip('torch')
    from so101_rl_env import diag_act, object_definition_client, pickplace

    _install_fake_lerobot_for_act(monkeypatch)
    tasks, _ = generate_tasks(PickPlaceEnv().chain, seed=7, count=1)
    task_file = tmp_path / 'tasks.json'
    task_file.write_text(json.dumps({'tasks': tasks_to_jsonable(tasks)}), encoding='utf-8')
    ckpt = tmp_path / 'ckpt'
    ckpt.mkdir()
    out_file = tmp_path / 'diag.json'

    registry_file = tmp_path / 'registry.json'
    reg = task_registry.load_registry(registry_file)
    entry = task_registry.register_task_set(
        reg, 'fixed', task_file, 7, ['fixed_diagnostic'], 'reg-2')
    task_registry.save_registry(registry_file, reg)

    loader_calls = []
    orig_loader = object_definition_client.load_resolved_tasks

    def spy_loader(*, task_path=None, registry_entry=None):
        loaded, prov = orig_loader(task_path=task_path, registry_entry=registry_entry)
        loader_calls.append({'registry_entry': registry_entry, 'provenance': prov})
        return loaded, prov

    class _OneStepEnv(PickPlaceEnv):
        def step(self, action):
            obs, _, _, info = super().step(action)
            return obs, True, False, info

    monkeypatch.setattr(object_definition_client, 'load_resolved_tasks', spy_loader)
    monkeypatch.setattr(pickplace, 'PickPlaceEnv', _OneStepEnv)

    argv = ['--checkpoint', str(ckpt), '--tasks', str(task_file), '--out', str(out_file)]
    if use_registry:
        argv.extend(['--registry', str(registry_file), '--registry-set', 'fixed'])
    assert diag_act.main(argv) == 0

    assert len(loader_calls) == 1
    assert loader_calls[0]['registry_entry'] == (entry if use_registry else None)
    saved = read_json(out_file)
    expected_prov = loader_calls[0]['provenance']
    assert saved['provenance']['object_definition'] == expected_prov['object_definition']
    assert saved['provenance']['object_definition_repo_commit'] == (
        expected_prov['object_definition_repo_commit'])


@pytest.mark.parametrize('use_registry', [False, True])
def test_eval_vla_main_real_cli_registry_entry_and_provenance(tmp_path, monkeypatch, use_registry):
    torch = pytest.importorskip('torch')
    from so101_rl_env import object_definition_client, pickplace, render_episode

    tasks, _ = generate_tasks(PickPlaceEnv().chain, seed=7, count=2)
    task_file = tmp_path / 'tasks.json'
    task_file.write_text(json.dumps({'tasks': tasks_to_jsonable(tasks)}), encoding='utf-8')
    out_file = tmp_path / 'vla.json'
    registry_file = tmp_path / 'registry.json'
    reg = task_registry.load_registry(registry_file)
    entry = task_registry.register_task_set(
        reg, 'fixed', task_file, 7, ['fixed_diagnostic'], 'reg-2')
    task_registry.save_registry(registry_file, reg)

    fake_lerobot = types.ModuleType('lerobot')
    fake_lerobot.__version__ = '0.0-test'
    fake_transformers = types.ModuleType('transformers')
    fake_transformers.__version__ = '0.0-test'
    monkeypatch.setitem(sys.modules, 'lerobot', fake_lerobot)
    monkeypatch.setitem(sys.modules, 'transformers', fake_transformers)

    class _FakeVlaPolicy:
        def __init__(self):
            self.config = types.SimpleNamespace(n_action_steps=1, empty_cameras=0)

        def reset(self):
            pass

        def select_action(self, batch):
            return torch.zeros((1, 6), dtype=torch.float32)

    class _FakeRenderer:
        def __init__(self, size=256):
            self.size = size

        def __enter__(self):
            return self

        def __exit__(self, *args):
            return False

        def render(self, frame):
            return np.zeros((self.size, self.size, 3), dtype=np.uint8)

    class _OneStepEnv(PickPlaceEnv):
        def step(self, action):
            obs, _, _, info = super().step(action)
            return obs, True, False, info

    loader_calls = []
    orig_loader = object_definition_client.load_resolved_tasks

    def spy_loader(*, task_path=None, registry_entry=None):
        loaded, prov = orig_loader(task_path=task_path, registry_entry=registry_entry)
        loader_calls.append({'registry_entry': registry_entry, 'provenance': prov})
        return loaded, prov

    monkeypatch.setattr(object_definition_client, 'load_resolved_tasks', spy_loader)
    monkeypatch.setattr(
        eval_vla, '_load_policy',
        lambda ckpt, device: (
            _FakeVlaPolicy(), lambda b: b, lambda a: a, ('observation.images.camera1',)),
    )
    monkeypatch.setattr(render_episode, 'EpisodeRenderer', _FakeRenderer)
    monkeypatch.setattr(pickplace, 'PickPlaceEnv', _OneStepEnv)

    argv = [
        '--checkpoint', 'dummy', '--tasks', str(task_file), '--out', str(out_file),
        '--max-tasks', '1', '--device', 'cpu',
    ]
    if use_registry:
        argv.extend(['--registry', str(registry_file), '--registry-set', 'fixed'])
    assert eval_vla.main(argv) == 0

    assert len(loader_calls) == 1
    assert loader_calls[0]['registry_entry'] == (entry if use_registry else None)
    saved = read_json(out_file)
    assert len(saved['results']) == 1
    expected_prov = loader_calls[0]['provenance']
    assert saved['summary']['provenance']['object_definition'] == (
        expected_prov['object_definition'])
    assert saved['summary']['provenance']['object_definition_repo_commit'] == (
        expected_prov['object_definition_repo_commit'])


def test_diag_act_main_real_cli_rejects_invalid_row_before_policy_load(tmp_path, monkeypatch):
    pytest.importorskip('torch')
    from so101_rl_env import diag_act

    _install_fake_lerobot_for_act(monkeypatch)
    bad_file = tmp_path / 'bad.json'
    bad_file.write_text(
        json.dumps({'tasks': [{'color': 'red', 'block_pos': [0.2, 0.0, 0.99]}]}),
        encoding='utf-8',
    )
    act_mod = sys.modules['lerobot.policies.act.modeling_act']
    monkeypatch.setattr(
        act_mod.ACTPolicy, 'from_pretrained',
        classmethod(lambda cls, path: pytest.fail('policy must not load on invalid tasks')),
    )
    with pytest.raises(ObjectDefinitionError):
        diag_act.main([
            '--checkpoint', str(tmp_path / 'ckpt'),
            '--tasks', str(bad_file),
            '--out', str(tmp_path / 'diag.json'),
        ])
