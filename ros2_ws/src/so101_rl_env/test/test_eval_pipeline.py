from copy import deepcopy
import json
import os
from pathlib import Path
import shlex
import subprocess
from types import SimpleNamespace

import pytest

from so101_rl_env import eval_pipeline, task_registry


_FAKE_OBJECT_DEFINITION = {
    'type_id': 'block_cube_40',
    'schema_version': 1,
    'definition_version': 1,
    'normalized_text_sha256': 'a' * 64,
    'repository': '1222-takeshi/robots-unity-sim-public',
    'index_path': 'object_definitions/index.yaml',
}
_FAKE_REPO_COMMIT = 'b' * 40
_FAKE_EXECUTION_CONDITIONS = {
    'object_definition': _FAKE_OBJECT_DEFINITION,
    'object_definition_repo_commit': _FAKE_REPO_COMMIT,
}


@pytest.fixture(autouse=True)
def _stub_object_definition_client(monkeypatch):
    def fake_load_resolved_tasks(*, task_path=None, registry_entry=None):
        if registry_entry is not None:
            count = registry_entry['count']
            return [{} for _ in range(count)], deepcopy(_FAKE_EXECUTION_CONDITIONS)
        data = json.loads(Path(task_path).expanduser().read_text(encoding='utf-8'))
        return list(data['tasks']), deepcopy(_FAKE_EXECUTION_CONDITIONS)

    monkeypatch.setattr(
        eval_pipeline, 'load_generation_context',
        lambda: SimpleNamespace(provenance=deepcopy(_FAKE_EXECUTION_CONDITIONS)),
    )
    monkeypatch.setattr(eval_pipeline, 'load_resolved_tasks', fake_load_resolved_tasks)
    monkeypatch.setattr(eval_pipeline, 'resolve_generated_tasks', lambda rows, ctx: list(rows))


@pytest.fixture
def plan_file(tmp_path, monkeypatch):
    monkeypatch.setenv('HOME', str(tmp_path))
    output = tmp_path / 'eval output'
    output.mkdir()
    registration = output / 'formal_registration.json'
    registration.write_text('{"conditions": {"language": "en"}}', encoding='utf-8')
    floor = tmp_path / 'floor.json'
    floor.write_text('{}', encoding='utf-8')
    tasks = tmp_path / 'tasks.json'
    tasks.write_text('{"tasks": [{"color": "red", "block_pos": [0, 0, 0]}]}',
                     encoding='utf-8')
    registry = task_registry.load_registry(tmp_path / 'registry.json')
    for set_id in ('main', 'layer1'):
        task_registry.register_task_set(
            registry, set_id, tasks, 0, ['formal', 'fixed_diagnostic'], 'test')
    task_registry.save_registry(tmp_path / 'registry.json', registry)

    plan = {
        'schema_version': 2,
        'round_id': 'vla5',
        'output_dir': '~/eval output',
        'runtime': {'python': '~/venv/bin/python', 'src_dir': '~/src', 'env': {}},
        'training': {'run_dir': '~/train', 'expected_steps': 50000},
        'checkpoints': {'final': '050000', 'intermediate': ['010000', '020000']},
        'registry': '~/registry.json',
        'formal_registration': {
            'path': 'formal_registration.json', 'sha256': task_registry.file_sha256(registration),
        },
        'floor_criteria': {'path': '~/floor.json', 'sha256': task_registry.file_sha256(floor)},
        'dataset': {'root': '~/dataset', 'repo_id': 'dataset'},
        'conditions': {
            'action_mode': 'delta', 'language': 'ja', 'template': 'base',
            'seed': 0, 'close_gate_radius': 0.03, 'gate_discard_chunk': False,
            'image_size': 128, 'device': 'cpu',
        },
        'stages': [
            {'id': 'analysis', 'kind': 'analysis', 'needs': ['formal'],
             'after': ['english_ref'], 'layers': dict.fromkeys(('L1', 'L2', 'L3'), 'layer1')},
            {'id': 'formal', 'kind': 'formal_eval', 'task_set': 'main', 'needs': ['repro']},
            {'id': 'train', 'kind': 'train_complete'},
            {'id': 'repro', 'kind': 'repro', 'task_set': 'layer1', 'needs': ['train']},
            {'id': 'safety', 'kind': 'safety_check', 'target': 'formal', 'needs': ['formal']},
            {'id': 'intermediate', 'kind': 'record_eval', 'task_set': 'layer1',
             'foreach': 'intermediate', 'needs': ['safety']},
            {'id': 'subset', 'kind': 'derive_tasks', 'source_set': 'layer1',
             'filter': {'template_id': 'base'}, 'expected_count': 1, 'needs': ['safety']},
            {'id': 'english_ref', 'kind': 'record_eval', 'tasks_from': 'subset',
             'override': {'language': 'en'}, 'needs': ['subset']},
        ],
    }
    path = tmp_path / 'plan.json'
    path.write_text(json.dumps(plan), encoding='utf-8')
    return plan, path


def _flag(command, flag):
    return command[command.index(flag) + 1]


def test_check(plan_file, tmp_path, capsys):
    plan, path = plan_file
    assert eval_pipeline.main(['check', '--plan', str(path)]) == 0
    lines = capsys.readouterr().out.splitlines()
    names = [line.split()[0] for line in lines]
    assert names.index('train') < names.index('repro') < names.index('formal')
    assert names.index('formal') < names.index('safety') < names.index('intermediate_010000')
    assert names.index('subset') < names.index('english_ref') < names.index('analysis')
    commands = {
        line.split()[0]: shlex.split(line.split(': ', 1)[1])
        for line in lines if 'so101_rl_env.eval_vla' in line
    }
    formal = commands['formal']
    assert formal[:3] == [str(tmp_path / 'venv/bin/python'), '-m', 'so101_rl_env.eval_vla']
    assert _flag(formal, '--checkpoint') == str(tmp_path / 'train/checkpoints/050000/pretrained_model')
    assert _flag(formal, '--purpose') == 'formal'
    assert _flag(formal, '--language') == 'ja'
    assert _flag(formal, '--close-gate-radius') == '0.03'
    assert '--gate-discard-chunk' not in formal
    assert _flag(formal, '--image-size') == '128'
    assert _flag(formal, '--device') == 'cpu'
    assert _flag(formal, '--formal-registration') == str(
        tmp_path / 'eval output/formal_registration.json')
    assert _flag(formal, '--tasks') == str(tmp_path / 'tasks.json')
    assert _flag(formal, '--registry') == str(tmp_path / 'registry.json')
    assert _flag(formal, '--registry-set') == 'main'
    for step in plan['checkpoints']['intermediate']:
        name = f'intermediate_{step}'
        assert _flag(commands[name], '--checkpoint') == str(
            tmp_path / 'train/checkpoints' / step / 'pretrained_model')
        assert _flag(commands[name], '--out') == str(tmp_path / 'eval output' / name / 'result.json')
        assert _flag(commands[name], '--purpose') == 'fixed_diagnostic'
    assert sorted(p.name for p in (tmp_path / 'eval output').iterdir()) == [
        'formal_registration.json',
    ]


@pytest.mark.parametrize('key', ['round_id', 'runtime', 'formal_registration', 'stages'])
def test_missing_required_key(plan_file, key):
    plan, _ = plan_file
    del plan[key]
    with pytest.raises(ValueError, match=rf'plan\.{key} is required'):
        eval_pipeline.validate_plan(plan)


@pytest.mark.parametrize('version', [1, 3, True, 2.0])
def test_schema_version(plan_file, version):
    plan, _ = plan_file
    plan['schema_version'] = version
    with pytest.raises(ValueError, match='schema_version'):
        eval_pipeline.validate_plan(plan)


@pytest.mark.parametrize('key', ['formal_registration', 'floor_criteria'])
def test_hash_mismatch_exits_one(plan_file, key, capsys):
    plan, path = plan_file
    plan[key]['sha256'] = '0' * 64
    path.write_text(json.dumps(plan), encoding='utf-8')
    with pytest.raises(SystemExit) as exc:
        eval_pipeline.main(['check', '--plan', str(path)])
    assert exc.value.code == 1
    output = capsys.readouterr()
    assert f'{key}.sha256 mismatch' in output.err
    assert not output.out


@pytest.mark.parametrize(('stage_id', 'change', 'message'), [
    ('formal', {'override': {}}, 'override is only allowed'),
    ('formal', {'foreach': 'intermediate'}, 'foreach is only allowed'),
    ('intermediate', {'foreach': 'final'}, 'foreach must be'),
    ('train', {'kind': 'unknown'}, 'unknown stage kind'),
    ('train', {'id': 'repro'}, 'duplicate stage id'),
    ('train', {'needs': ['formal']}, 'cycle'),
    ('train', {'needs': ['absent']}, 'needs: unknown stage id'),
    ('train', {'after': ['absent']}, 'after: unknown stage id'),
    ('english_ref', {'tasks_from': 'formal'}, 'expected a derive_tasks stage'),
    ('formal', {'task_set': 'unregistered'}, 'unknown registry set_id'),
    ('safety', {'target': 'train'}, 'expected a formal_eval stage'),
    ('analysis', {'layers': {'L1': 'layer1'}}, 'specify L1, L2 and L3'),
])
def test_invalid_stages(plan_file, stage_id, change, message):
    plan, _ = plan_file
    next(stage for stage in plan['stages'] if stage['id'] == stage_id).update(change)
    with pytest.raises(ValueError, match=message):
        eval_pipeline.validate_plan(plan)


def _derived_chain(consumer, *between):
    # 利用段を先に書き、依存の指定がなければ派生段より前に並ぶ形にする。
    return [
        {'kind': 'record_eval', 'tasks_from': 'subset', 'id': 'english_ref', **consumer},
        *between,
        {'id': 'subset', 'kind': 'derive_tasks', 'source_set': 'layer1',
         'filter': {}, 'expected_count': 1},
    ]


def _gate(needs=None, after=None):
    return {'id': 'gate', 'kind': 'train_complete',
            'needs': needs or [], 'after': after or []}


def _sweep(**dependencies):
    return {'id': 'sweep', 'kind': 'record_eval', 'task_set': 'main',
            'foreach': 'intermediate', **dependencies}


@pytest.mark.parametrize('stages', [
    _derived_chain({}),
    _derived_chain({'needs': []}),
    _derived_chain({'after': ['subset']}),
    _derived_chain({'id': 'other_ref'}),
    _derived_chain({'foreach': 'intermediate'}),
    _derived_chain({'needs': ['gate']}, _gate()),
    _derived_chain({'needs': ['gate']}, _gate(after=['subset'])),
    _derived_chain({'after': ['gate']}, _gate(needs=['subset'])),
])
def test_tasks_from_without_success_dependency_is_rejected(plan_file, stages):
    plan, _ = plan_file
    plan['stages'] = stages
    with pytest.raises(ValueError, match=r"_ref\.tasks_from: .*needs.*'subset'"):
        eval_pipeline.validate_plan(plan)


@pytest.mark.parametrize('stages', [
    _derived_chain({'needs': ['subset']}),
    _derived_chain({'needs': ['subset'], 'after': ['subset']}),
    _derived_chain({'needs': ['subset'], 'foreach': 'intermediate'}),
    _derived_chain({'needs': ['gate']}, _gate(needs=['subset'])),
    _derived_chain({'needs': ['top']},
                   {'id': 'top', 'kind': 'train_complete', 'needs': ['gate']},
                   _gate(needs=['subset'])),
    _derived_chain({'needs': ['sweep']}, _sweep(needs=['subset'])),
])
def test_tasks_from_with_success_dependency_is_accepted(plan_file, stages):
    plan, _ = plan_file
    plan['stages'] = stages
    registry = eval_pipeline.validate_plan(plan)
    names = [info['id'] for _, info in eval_pipeline._expanded_stages(plan, registry)]
    assert names[0] == 'subset'


def test_tasks_from_dependency_through_empty_foreach(plan_file):
    plan, _ = plan_file
    plan['checkpoints']['intermediate'] = []
    # 展開結果が空の段は実行時の needs に何も残さないので、経由先に数えない。
    plan['stages'] = _derived_chain({'needs': ['sweep']}, _sweep(needs=['subset']))
    with pytest.raises(ValueError, match=r'english_ref\.tasks_from'):
        eval_pipeline.validate_plan(plan)
    # 直接の指定があれば通る。利用段自体が展開されない場合は実行されない。
    plan['stages'] = _derived_chain({'needs': ['sweep', 'subset']}, _sweep(needs=['subset']))
    eval_pipeline.validate_plan(plan)
    plan['stages'] = _derived_chain({'foreach': 'intermediate'})
    eval_pipeline.validate_plan(plan)


@pytest.mark.parametrize('consumer', ['safety', 'analysis'])
@pytest.mark.parametrize(('needs', 'after', 'intermediate', 'accepted'), [
    ([], [], ['010000'], False),
    ([], ['formal'], ['010000'], False),
    (['intermediate'], [], [], False),
    (['intermediate'], [], ['010000'], True),
    (['formal'], [], [], True),
])
def test_formal_result_consumers_require_success(
        plan_file, consumer, needs, after, intermediate, accepted):
    plan, _ = plan_file
    stages = {stage['id']: stage for stage in plan['stages']}
    plan['stages'] = [stages[name] for name in (consumer, 'intermediate', 'formal')]
    stages[consumer].update(needs=needs, after=after)
    stages['intermediate']['needs'] = ['formal']
    stages['formal']['needs'] = []
    plan['checkpoints']['intermediate'] = intermediate

    if accepted:
        eval_pipeline.validate_plan(plan)
    else:
        with pytest.raises(ValueError, match=rf"{consumer}.*needs must include.*'formal'"):
            eval_pipeline.validate_plan(plan)


def test_safety_depends_on_its_target_even_when_another_formal_stage_succeeds(plan_file):
    plan, _ = plan_file
    safety = next(stage for stage in plan['stages'] if stage['id'] == 'safety')
    safety['target'] = 'second_formal'
    plan['stages'].append(_eval_stage('second_formal', 'formal_eval'))
    with pytest.raises(ValueError, match="safety.target: needs must include.*'second_formal'"):
        eval_pipeline.validate_plan(plan)


def test_check_rejects_consumer_ordered_before_derive_tasks(plan_file, capsys):
    plan, path = plan_file
    plan['stages'] = _derived_chain({})
    path.write_text(json.dumps(plan), encoding='utf-8')
    with pytest.raises(SystemExit) as exc:
        eval_pipeline.main(['check', '--plan', str(path)])
    assert exc.value.code == 1
    captured = capsys.readouterr()
    assert not captured.out
    assert 'english_ref.tasks_from' in captured.err


@pytest.mark.parametrize(('stage_id', 'key'), [
    ('subset', 'source_set'), ('subset', 'filter'), ('subset', 'expected_count'),
    ('repro', 'task_set'),
    ('intermediate', 'task_set'),
])
def test_missing_stage_fields(plan_file, stage_id, key):
    plan, _ = plan_file
    del next(stage for stage in plan['stages'] if stage['id'] == stage_id)[key]
    with pytest.raises(ValueError, match=key):
        eval_pipeline.validate_plan(plan)


def test_derived_tasks_and_optional_conditions(plan_file, tmp_path):
    plan, _ = plan_file
    del plan['floor_criteria']
    plan['conditions']['close_gate_radius'] = None
    registry = eval_pipeline.validate_plan(plan)
    stage = next(stage for stage in plan['stages'] if stage['id'] == 'english_ref')
    [(name, command)] = eval_pipeline.build_eval_commands(plan, stage, registry)
    assert name == 'english_ref'
    assert Path(_flag(command, '--tasks')) == tmp_path / 'eval output/subset/tasks.json'
    assert _flag(command, '--language') == 'en'
    assert plan['conditions']['language'] == 'ja'
    assert '--registry' not in command
    assert '--registry-set' not in command
    assert '--close-gate-radius' not in command


@pytest.mark.parametrize('key', ['gate_discard_chunk', 'image_size', 'device'])
def test_new_conditions_are_required_without_defaults(plan_file, key):
    plan, _ = plan_file
    del plan['conditions'][key]
    with pytest.raises(ValueError, match=rf'conditions\.{key} is required'):
        eval_pipeline.validate_plan(plan)


@pytest.mark.parametrize(('key', 'value'), [
    ('gate_discard_chunk', 0), ('gate_discard_chunk', 1),
    ('gate_discard_chunk', 'false'), ('gate_discard_chunk', None),
    ('image_size', 0), ('image_size', -1), ('image_size', True),
    ('image_size', 128.0), ('image_size', '128'),
    ('device', ''), ('device', ' cpu'), ('device', None), ('device', 0),
    ('device', '--cpu'), ('close_gate_radius', 10 ** 400),
    ('close_gate_radius', 0), ('close_gate_radius', -0.03),
    ('close_gate_radius', float('nan')), ('close_gate_radius', float('inf')),
    ('close_gate_radius', True),
])
def test_new_condition_values_are_validated(plan_file, key, value):
    plan, _ = plan_file
    plan['conditions'][key] = value
    with pytest.raises(ValueError, match=key):
        eval_pipeline.validate_plan(plan)


def test_gate_discard_chunk_requires_radius_and_unknown_condition(plan_file):
    plan, _ = plan_file
    plan['conditions'].update(gate_discard_chunk=True, close_gate_radius=None)
    with pytest.raises(ValueError, match='requires close_gate_radius'):
        eval_pipeline.validate_plan(plan)
    plan['conditions'].update(gate_discard_chunk=False, unexpected=1)
    with pytest.raises(ValueError, match='unknown condition'):
        eval_pipeline.validate_plan(plan)


@pytest.mark.parametrize('discard', [True, False])
def test_all_eval_commands_state_new_conditions_explicitly(plan_file, discard):
    plan, _ = plan_file
    plan['conditions']['gate_discard_chunk'] = discard
    registry = eval_pipeline.validate_plan(plan)
    commands = [command for stage in plan['stages']
                for _, command in eval_pipeline.build_eval_commands(plan, stage, registry)]
    # formal + repro 2 本 + 中間 2 本 + 英語参考 1 本。どの段も CLI 既定値に頼らない。
    assert len(commands) == 6
    for command in commands:
        assert ('--gate-discard-chunk' in command) is discard
        assert _flag(command, '--image-size') == '128'
        assert _flag(command, '--device') == 'cpu'


def test_record_override_of_new_conditions_does_not_touch_formal(plan_file):
    plan, _ = plan_file
    stage = next(s for s in plan['stages'] if s['id'] == 'english_ref')
    stage['override'].update(
        gate_discard_chunk=True, image_size=64, device='other-device')
    registry = eval_pipeline.validate_plan(plan)
    [(_, record)] = eval_pipeline.build_eval_commands(plan, stage, registry)
    formal_stage = next(s for s in plan['stages'] if s['id'] == 'formal')
    [(_, formal)] = eval_pipeline.build_eval_commands(plan, formal_stage, registry)
    assert '--gate-discard-chunk' in record
    assert (_flag(record, '--image-size'), _flag(record, '--device')) == ('64', 'other-device')
    assert '--gate-discard-chunk' not in formal
    assert (_flag(formal, '--image-size'), _flag(formal, '--device')) == ('128', 'cpu')
    assert plan['conditions']['image_size'] == 128


@pytest.mark.parametrize(('planned_discard', 'override'), [
    (False, {'gate_discard_chunk': True, 'close_gate_radius': None}),
    (True, {'close_gate_radius': None}),
    (False, {'image_size': 0}), (False, {'device': ' '}),
    (False, {'gate_discard_chunk': 1}), (False, {'unknown_condition': 1}),
])
def test_invalid_record_override_is_rejected_after_merging(
        plan_file, planned_discard, override):
    plan, _ = plan_file
    plan['conditions']['gate_discard_chunk'] = planned_discard
    next(s for s in plan['stages'] if s['id'] == 'english_ref')['override'] = override
    with pytest.raises(ValueError):
        eval_pipeline.validate_plan(plan)


@pytest.mark.parametrize(('planned', 'expected'), [
    (False, []),
    (True, ['gate_discard_chunk_mismatch: True != False']),
])
def test_formal_command_conditions_satisfy_registration_check(plan_file, planned, expected):
    """計画から組み立てた実コマンドの値が、登録照合の条件部分を通ること。

    登録は破棄なしとし、計画側だけを切り替える。一致だけでなく不一致も
    確かめることで、フラグの付け忘れ・付け過ぎのどちらも検出する。
    """
    from so101_rl_env import eval_vla

    plan, _ = plan_file
    plan['conditions']['gate_discard_chunk'] = planned
    registry = eval_pipeline.validate_plan(plan)
    stage = next(s for s in plan['stages'] if s['id'] == 'formal')
    [(_, command)] = eval_pipeline.build_eval_commands(plan, stage, registry)
    conditions = plan['conditions']
    registration = {
        'checkpoint_sha256': {'model.bin': 'a' * 64},
        'task_set': {'set_id': 'main', 'sha256': 'b' * 64},
        'conditions': {
            'action_mode': conditions['action_mode'],
            'language': conditions['language'],
            'template': conditions['template'],
            'inference_seed': conditions['seed'],
            'close_gate_radius': conditions['close_gate_radius'],
            'gate_discard_chunk': False,
            'image_size': conditions['image_size'],
            'device': conditions['device'],
        },
        'code_sha256': {'eval_vla.py': 'c' * 64},
    }
    observed = {
        'registry_given': True, 'registry_set': _flag(command, '--registry-set'),
        'registry_error': None, 'verification': {'ok': True, 'reasons': []},
        'tasks_sha256': 'b' * 64, 'max_tasks': None,
        'seed': int(_flag(command, '--seed')),
        'action_mode': _flag(command, '--action-mode'),
        'language': _flag(command, '--language'),
        'template': _flag(command, '--template'),
        'close_gate_radius': float(_flag(command, '--close-gate-radius')),
        'gate_discard_chunk': '--gate-discard-chunk' in command,
        'image_size': int(_flag(command, '--image-size')),
        'device': _flag(command, '--device'),
        'checkpoint_is_dir': True,
        'checkpoint_hashes': {'model.bin': 'a' * 64},
        'code_hashes': {'eval_vla.py': 'c' * 64},
    }
    assert eval_vla.formal_mismatches(registration, observed) == expected


@pytest.fixture
def pipeline_run(plan_file):
    plan, path = plan_file
    stage = next(stage for stage in plan['stages'] if stage['id'] == 'formal')
    plan['stages'] = [{**stage, 'needs': []}]
    output_dir = Path(plan['output_dir']).expanduser()
    registration_path = output_dir / 'formal_registration.json'
    registration = {'code_sha256': {'eval_vla.py': 'registered code hash'}}
    registration_path.write_text(json.dumps(registration), encoding='utf-8')
    plan['formal_registration']['sha256'] = task_registry.file_sha256(registration_path)
    path.write_text(json.dumps(plan), encoding='utf-8')
    return plan, path, output_dir


def _state(output_dir):
    return eval_pipeline.run_manifest.load_manifest(output_dir / 'pipeline_state.json')


def _reference_summary(provenance=None):
    provenance = deepcopy(_FAKE_EXECUTION_CONDITIONS) if provenance is None else provenance
    provenance['purpose'] = 'fixed_diagnostic'
    return {'purpose': 'fixed_diagnostic', 'provenance': provenance,
            'formal_qualification': {'qualified': False, 'reasons': ['not_formal']},
            'official_outcome': None}


def _write_result(info):
    output = info['output_dir']
    output.mkdir(exist_ok=True)
    command = info['command']
    purpose = _flag(command, '--purpose')
    summary = {
        'purpose': purpose,
        'provenance': {
            'purpose': purpose,
            'checkpoint': _flag(command, '--checkpoint'),
            'tasks_sha256': task_registry.file_sha256(_flag(command, '--tasks')),
            'code_fingerprints': {'/src/eval_vla.py': 'registered code hash'},
            'n_results': 1,
            **deepcopy(_FAKE_EXECUTION_CONDITIONS),
        },
    }
    # 評価 CLI と同じく、登録と公式結果は正式評価の結果にだけ付ける。
    if purpose == 'formal':
        summary.update(
            formal_registration=json.loads(
                (output.parent / 'formal_registration.json').read_text()),
            formal_qualification={'qualified': True}, official_outcome={'pass': True})
    else:
        summary.update(
            formal_qualification={'qualified': False, 'reasons': ['not_formal']},
            official_outcome=None)
    (output / 'result.json').write_text(
        json.dumps({'summary': summary, 'results': [{}]}), encoding='utf-8')
    return 0


def _unexpected_runner(*args):
    pytest.fail('runner should not be called')


@pytest.mark.parametrize(('change', 'reason'), [
    ('none', None),
    ('missing', 'output missing'),
    ('hash', 'sha256 mismatch'),
    ('provenance', 'provenance.checkpoint mismatch'),
    ('invalid_json', 'Expecting value'),
    ('unqualified', 'not qualified'),
    ('registration', 'formal_registration mismatch'),
])
def test_resume_done(pipeline_run, change, reason):
    _, path, output_dir = pipeline_run
    assert eval_pipeline.run_pipeline(path, lambda stage, info: _write_result(info)) is None
    state = _state(output_dir)
    result = output_dir / 'formal/result.json'
    if change == 'missing':
        result.unlink()
    elif change == 'hash':
        result.write_text('{}', encoding='utf-8')
    elif change != 'none':
        data = json.loads(result.read_text())
        summary = data['summary']
        if change == 'provenance':
            summary['provenance']['checkpoint'] = '/old/checkpoint'
        elif change == 'unqualified':
            summary['formal_qualification']['qualified'] = False
        elif change == 'registration':
            summary['formal_registration'] = {}
        result.write_text('broken' if change == 'invalid_json' else json.dumps(data),
                          encoding='utf-8')
        state['stages']['formal']['outputs']['formal/result.json'] = task_registry.file_sha256(result)
        eval_pipeline.run_manifest.write_manifest(output_dir / 'pipeline_state.json', state)
    stopped = eval_pipeline.run_pipeline(path, _unexpected_runner)
    if reason is None:
        assert stopped is None
    else:
        assert reason in stopped
    assert _state(output_dir) == state


def test_pending_with_output(pipeline_run):
    _, path, output_dir = pipeline_run
    (output_dir / 'formal').mkdir()
    assert 'pending stage already has output' in eval_pipeline.run_pipeline(path, _unexpected_runner)
    assert not (output_dir / 'pipeline_state.json').exists()


def test_interrupted_then_retry(pipeline_run):
    _, path, output_dir = pipeline_run

    def interrupt(stage, info):
        assert _state(output_dir)['stages']['formal']['state'] == 'running'
        raise KeyboardInterrupt

    with pytest.raises(KeyboardInterrupt):
        eval_pipeline.run_pipeline(path, interrupt)
    assert eval_pipeline.run_pipeline(path, _unexpected_runner, ['formal']) == 'formal: interrupted'
    assert _state(output_dir)['stages']['formal']['reason'] == 'interrupted'
    assert eval_pipeline.run_pipeline(path, lambda stage, info: _write_result(info),
                                      ['formal']) is None
    assert _state(output_dir)['stages']['formal']['attempts'] == 2


@pytest.mark.parametrize('readable', [True, False])
def test_failed_retry(pipeline_run, readable):
    _, path, output_dir = pipeline_run

    def fail(stage, info):
        _write_result(info)
        if not readable:
            (info['output_dir'] / 'result.json').write_text('partial', encoding='utf-8')
        return 7

    assert 'code 7' in eval_pipeline.run_pipeline(path, fail)
    assert 'specify --retry formal' in eval_pipeline.run_pipeline(path, _unexpected_runner)
    if readable:
        assert 'retry refused' in eval_pipeline.run_pipeline(path, _unexpected_runner, ['formal'])
        assert (output_dir / 'formal/result.json').exists()
        assert _state(output_dir)['stages']['formal']['attempts'] == 1
    else:
        assert eval_pipeline.run_pipeline(path, lambda stage, info: _write_result(info),
                                          ['formal']) is None
        [archived] = output_dir.glob('formal.failed-*/result.json')
        assert archived.read_text() == 'partial'
        assert _state(output_dir)['stages']['formal']['attempts'] == 2


@pytest.mark.parametrize(('changed', 'message'), [
    ('plan', 'plan_sha256 mismatch'),
    ('formal_registration', 'formal_registration.sha256 mismatch'),
    ('floor_criteria', 'floor_criteria.sha256 mismatch'),
])
def test_resume_input_changed(pipeline_run, changed, message):
    plan, path, output_dir = pipeline_run
    assert eval_pipeline.run_pipeline(path, lambda stage, info: _write_result(info)) is None
    state = _state(output_dir)
    target = path if changed == 'plan' else eval_pipeline._input_path(plan, changed)
    target.write_bytes(target.read_bytes() + b'\n')
    assert message in eval_pipeline.run_pipeline(path, _unexpected_runner)
    assert _state(output_dir) == state


def test_failure_blocks_needs(plan_file):
    plan, path = plan_file
    calls = []

    def fail(stage, info):
        calls.append(info['id'])
        return 7

    assert eval_pipeline.run_pipeline(path, fail).splitlines()[0] == 'train: runner exited with code 7'
    output_dir = Path(plan['output_dir']).expanduser()
    records = _state(output_dir)['stages']
    assert calls == ['train']
    assert records['train']['state'] == 'failed'
    assert records['train']['exit_code'] == 7
    assert records['repro']['state'] == 'pending'
    assert records['repro']['reason'] == 'needs did not succeed: train'
    assert records['intermediate_010000']['reason'] == 'needs did not succeed: safety'
    assert records['intermediate_020000']['attempts'] == 0


def test_atomic_state_lock_and_status(pipeline_run, capsys, monkeypatch):
    _, path, output_dir = pipeline_run
    state_path = output_dir / 'pipeline_state.json'
    args = ['--plan', str(path)]
    assert eval_pipeline.main(['status', *args]) == 0
    assert 'No pipeline state file' in capsys.readouterr().out
    assert not state_path.exists()

    replace = eval_pipeline.run_manifest.os.replace
    publications = []

    def observe_replace(source, destination):
        assert destination == state_path
        assert Path(source).parent == output_dir
        if publications:
            assert _state(output_dir)['stages']['formal']['state'] == publications[-1]
        new_state = json.loads(Path(source).read_text())
        publications.append(new_state['stages']['formal']['state'])
        replace(source, destination)

    monkeypatch.setattr(eval_pipeline.run_manifest.os, 'replace', observe_replace)

    def run(stage, info):
        assert 'already running' in eval_pipeline.run_pipeline(path, _unexpected_runner)
        assert eval_pipeline.main(['status', *args]) == 0
        assert capsys.readouterr().out == 'formal: running\n'
        return _write_result(info)

    assert eval_pipeline.run_pipeline(path, run) is None
    assert publications == ['pending', 'running', 'done']
    assert eval_pipeline.main(['status', *args]) == 0
    assert capsys.readouterr().out == 'formal: done\n'
    lines = (output_dir / 'pipeline_status.log').read_text().splitlines()
    assert [line.split(' JST ')[1] for line in lines] == [
        'PIPELINE start', 'START formal', 'END formal exit=0', 'PIPELINE done',
    ]


def test_foreach_needs_and_record_retry(pipeline_run):
    plan, path, output_dir = pipeline_run
    plan['stages'] = [
        {'id': 'analysis', 'kind': 'train_complete', 'needs': ['sweep']},
        {'id': 'sweep', 'kind': 'record_eval', 'task_set': 'main', 'foreach': 'intermediate'},
    ]
    path.write_text(json.dumps(plan), encoding='utf-8')
    calls = []

    def run(stage, info):
        calls.append(info['id'])
        if info['id'] == 'analysis':
            assert all(_state(output_dir)['stages'][name]['state'] == 'done'
                       for name in info['needs'])
            return 0
        _write_result(info)
        if info['id'] == 'intermediate_020000' and calls.count(info['id']) == 1:
            return 9
        return 0

    assert eval_pipeline.run_pipeline(path, run).splitlines() == [
        'intermediate_020000: runner exited with code 9',
        'analysis: needs did not succeed: intermediate_020000',
    ]
    records = _state(output_dir)['stages']
    assert records['analysis']['reason'] == 'needs did not succeed: intermediate_020000'
    assert eval_pipeline.run_pipeline(path, run, ['intermediate_020000']) is None
    assert calls == ['intermediate_010000', 'intermediate_020000',
                     'intermediate_020000', 'analysis']
    assert len(list(output_dir.glob('intermediate_020000.failed-*/result.json'))) == 1
    records = _state(output_dir)['stages']
    assert records['intermediate_010000']['attempts'] == 1
    assert records['intermediate_020000']['attempts'] == 2
    assert records['analysis']['reason'] is None


@pytest.fixture
def executor_run(pipeline_run, monkeypatch):
    plan, path, _ = pipeline_run
    plan['runtime']['src_dir'] = str(Path(eval_pipeline.__file__).resolve().parents[1])
    monkeypatch.setattr(eval_pipeline, '_git_state', lambda src_dir: {'commit': 'abc', 'dirty': False})
    path.write_text(json.dumps(plan), encoding='utf-8')
    return pipeline_run


@pytest.mark.parametrize(('failed_output', 'relative_paths'), [
    (None, False), (None, True), ('intermediate_010000', False),
])
def test_cli_eval_executors(executor_run, monkeypatch, failed_output, relative_paths):
    plan, path, output_dir = executor_run
    plan['runtime']['env'] = {'MUJOCO_GL': 'egl', 'PYTHONPATH': '/unused'}
    monkeypatch.setenv('PYTHONPATH', '/also-unused')
    monkeypatch.setenv('HF_HUB_OFFLINE', '1')
    plan['stages'] += [
        {'id': 'diagnostic', 'kind': 'record_eval', 'task_set': 'main',
         'override': {'language': 'en'}, 'needs': ['formal']},
        {'id': 'sweep', 'kind': 'record_eval', 'task_set': 'main',
         'foreach': 'intermediate', 'needs': ['diagnostic']},
    ]
    path.write_text(json.dumps(plan), encoding='utf-8')
    registry = eval_pipeline.validate_plan(plan)
    expected = [command for stage in plan['stages']
                for _, command in eval_pipeline.build_eval_commands(plan, stage, registry)]
    if relative_paths:
        monkeypatch.chdir(path.parent)
        plan['output_dir'] = 'eval output'
        plan['runtime']['python'] = 'venv/bin/python'
        plan['training']['run_dir'] = 'train'
        plan['dataset']['root'] = 'dataset'
        plan['registry'] = 'registry.json'
        path.write_text(json.dumps(plan), encoding='utf-8')
    calls, checks = [], []
    monkeypatch.setattr(eval_pipeline, '_check_code_hashes', checks.append)

    def run(command, *, cwd, env, stdout, stderr):
        calls.append(command)
        assert len(checks) == len(calls)
        assert checks[-1] == {'code_sha256': {'eval_vla.py': 'registered code hash'}}
        assert cwd.resolve() == output_dir
        assert env['PYTHONPATH'] == plan['runtime']['src_dir']
        assert env['MUJOCO_GL'] == 'egl'
        assert env['HF_HUB_OFFLINE'] == '1'
        stage_dir = Path(_flag(command, '--out')).parent
        assert stage_dir.is_dir()
        stdout.write(b'eval output')
        stderr.write(b'eval diagnostics')
        if stage_dir.name == failed_output:
            return subprocess.CompletedProcess(command, 7)
        _write_result({'output_dir': stage_dir, 'command': command})
        return subprocess.CompletedProcess(command, 0)

    monkeypatch.setattr(eval_pipeline.subprocess, 'run', run)
    assert eval_pipeline.main(['run', '--plan', str(path)]) == int(failed_output is not None)
    assert calls == expected
    records = _state(output_dir)['stages']
    for command in calls:
        name = Path(_flag(command, '--out')).parent.name
        assert (output_dir / f'{name}.stdout.log').read_bytes() == b'eval output'
        assert (output_dir / f'{name}.stderr.log').read_bytes() == b'eval diagnostics'
        assert records[name]['state'] == ('failed' if name == failed_output else 'done')
    if failed_output:
        assert records[failed_output]['exit_code'] == 7
        assert records['intermediate_020000']['state'] == 'done'


@pytest.mark.parametrize('source_mismatch', [False, True])
def test_eval_executor_rejects_unregistered_code(executor_run, monkeypatch, source_mismatch):
    from so101_rl_env import eval_vla

    plan, path, output_dir = executor_run
    if source_mismatch:
        plan['runtime']['src_dir'] = '~/different-source'
    plan['stages'].append({'id': 'next', 'kind': 'train_complete', 'needs': ['formal']})
    path.write_text(json.dumps(plan), encoding='utf-8')
    code_paths = ['evaluation-source/eval_vla.py']
    monkeypatch.setattr(eval_vla, '_code_paths', lambda: code_paths)

    def actual_hashes(paths):
        assert not source_mismatch
        assert paths == code_paths
        return {'eval_vla.py': 'different hash'}

    monkeypatch.setattr(eval_vla, 'code_hashes_by_name', actual_hashes)
    monkeypatch.setattr(eval_pipeline.subprocess, 'run', _unexpected_runner)
    reason = 'driver_source_mismatch' if source_mismatch else 'code_sha256_mismatch'
    assert reason in eval_pipeline.run_pipeline(path)
    records = _state(output_dir)['stages']
    assert records['formal']['state'] == 'failed'
    assert records['formal']['reason'].startswith(reason)
    assert records['next']['attempts'] == 0
    assert not (output_dir / 'formal').exists()


@pytest.mark.parametrize('expected_count', [1, 2])
def test_derive_tasks_executor(executor_run, expected_count):
    plan, path, output_dir = executor_run
    plan['stages'] = [{
        'id': 'subset', 'kind': 'derive_tasks', 'source_set': 'layer1',
        'filter': {'color': 'red', 'template_id': None}, 'expected_count': expected_count,
    }]
    source = path.parent / 'tasks.json'
    selected = {'color': 'red', 'template_id': None}
    source.write_text(json.dumps({'tasks': [selected, {'color': 'red'},
                                           {'color': 'blue', 'template_id': None}]}))
    registry = path.parent / 'registry.json'
    previous_registry = registry.read_bytes()
    path.write_text(json.dumps(plan), encoding='utf-8')
    reason = eval_pipeline.run_pipeline(path)
    generated = output_dir / 'subset/tasks.json'
    record = _state(output_dir)['stages']['subset']
    if expected_count == 1:
        assert reason is None
        assert record['state'] == 'done'
        assert json.loads(generated.read_text()) == {
            'source': str(source), 'source_sha256': task_registry.file_sha256(source),
            'filter': plan['stages'][0]['filter'], 'count': 1, 'tasks': [selected],
        }
    else:
        assert reason == 'subset: derived task count mismatch: expected 2, got 1'
        assert record['state'] == 'failed'
        assert not generated.exists()
    assert registry.read_bytes() == previous_registry


@pytest.mark.parametrize('git_result', ['clean', 'dirty', 'missing', 'not a repository'])
def test_run_records_git_state(pipeline_run, monkeypatch, git_result):
    _, path, output_dir = pipeline_run

    def git(command, *, capture_output, text, check):
        assert command[:3] == ['git', '-C', str(path.parent / 'src')]
        assert capture_output and text and check
        if git_result == 'missing':
            raise FileNotFoundError('git missing')
        if git_result == 'not a repository':
            raise subprocess.CalledProcessError(128, command, stderr='not a repository\n')
        if command[3:] == ['rev-parse', 'HEAD']:
            return subprocess.CompletedProcess(command, 0, stdout='abc123\n')
        assert command[3:] == ['status', '--porcelain', '--untracked-files=normal']
        return subprocess.CompletedProcess(command, 0,
                                           stdout='?? file\n' if git_result == 'dirty' else '')

    monkeypatch.setattr(eval_pipeline.subprocess, 'run', git)

    def runner(stage, info):
        state = _state(output_dir)['git']
        if git_result in {'clean', 'dirty'}:
            assert state == {'commit': 'abc123', 'dirty': git_result == 'dirty'}
        else:
            assert state['commit'] is None and state['dirty'] is None
            assert git_result in state['error']
        return _write_result(info)

    assert eval_pipeline.run_pipeline(path, runner) is None


@pytest.mark.parametrize(('problem', 'detail'), [
    (None, None),
    ('no_exit', 'exit_code.txt'),
    ('nonzero', "contains '3'"),
    ('no_log', 'train.log'),
    ('no_marker', 'End of training'),
    ('no_final', '050000/pretrained_model'),
    ('no_intermediate', '010000/pretrained_model'),
    ('no_step', 'training_step.json'),
    ('step_mismatch', 'step 49999 != expected 50000'),
    ('active', 'train.launch'),
])
def test_train_complete_executor(executor_run, problem, detail):
    plan, path, output_dir = executor_run
    plan['stages'] = [{'id': 'train', 'kind': 'train_complete'}]
    path.write_text(json.dumps(plan), encoding='utf-8')
    run_dir = Path(plan['training']['run_dir']).expanduser()
    launch = run_dir / 'launch'
    launch.mkdir(parents=True)
    if problem != 'no_exit':
        (launch / 'exit_code.txt').write_text('3\n' if problem == 'nonzero' else '0\n')
    if problem != 'no_log':
        marker = 'Training still running' if problem == 'no_marker' else 'INFO End of training'
        (launch / 'train.log').write_text(f'{marker}\n')
    for step in ('050000', '010000', '020000'):
        if (step, problem) not in {('050000', 'no_final'), ('010000', 'no_intermediate')}:
            (run_dir / 'checkpoints' / step / 'pretrained_model').mkdir(parents=True)
    if problem != 'no_step':
        step_file = run_dir / 'checkpoints/050000/training_state/training_step.json'
        step_file.parent.mkdir(parents=True, exist_ok=True)
        step_file.write_text(json.dumps({'step': 49999 if problem == 'step_mismatch' else 50000}))
    if problem == 'active':
        launch.rename(run_dir.with_name('train.launch'))

    reason = eval_pipeline.run_pipeline(path)
    record = _state(output_dir)['stages']['train']
    if problem is None:
        assert reason is None
        assert record['state'] == 'done'
    else:
        assert reason == f"train: {record['reason']}"
        assert record['state'] == 'failed'
        assert 'training incomplete' in reason
        assert detail in reason


@pytest.mark.parametrize(('standard_ok', 'strict_ok'), [(True, True), (True, False), (False, False)])
def test_repro_executor(executor_run, monkeypatch, standard_ok, strict_ok):
    plan, path, output_dir = executor_run
    plan['stages'] = [{'id': 'compare', 'kind': 'repro', 'task_set': 'layer1'}]
    path.write_text(json.dumps(plan), encoding='utf-8')
    calls, checks, comparisons = [], [], []
    monkeypatch.setattr(eval_pipeline, '_check_code_hashes', checks.append)

    def run(command, *, cwd, env, stdout, stderr):
        assert len(checks) == len(calls) + 1
        assert cwd == output_dir
        assert stderr == subprocess.STDOUT
        stdout.write(b'eval log\n')
        calls.append(command)
        Path(_flag(command, '--out')).write_text(json.dumps({
            'run': len(calls),
            'summary': _reference_summary(),
        }))
        return subprocess.CompletedProcess(command, 0)

    def compare(first, second, strict=False):
        assert (first['run'], second['run']) == (1, 2)
        comparisons.append(strict)
        return {'ok': strict_ok if strict else standard_ok, 'n_tasks': 1,
                'seeds': (0, 0), 'reasons': [], 'mismatches': []}

    monkeypatch.setattr(eval_pipeline.subprocess, 'run', run)
    monkeypatch.setattr(eval_pipeline.repro_check, 'compare_outputs', compare)
    reason = eval_pipeline.run_pipeline(path)
    assert reason == (None if standard_ok else 'compare: standard repro comparison failed')
    assert comparisons == [False, True]
    first, second = calls
    for command, name in zip(calls, ('repro1', 'repro2')):
        assert _flag(command, '--out') == str(output_dir / name / 'result.json')
        assert (output_dir / name / 'run.log').read_bytes() == b'eval log\n'
    assert first[:3] == [str(path.parent / 'venv/bin/python'), '-m', 'so101_rl_env.eval_vla']
    out_index = first.index('--out') + 1
    assert first[:out_index] == second[:out_index]
    assert first[out_index + 1:] == second[out_index + 1:]
    assert dict(zip(first[3::2], first[4::2])) == {
        '--checkpoint': str(path.parent / 'train/checkpoints/050000/pretrained_model'),
        '--tasks': str(path.parent / 'tasks.json'), '--registry': str(path.parent / 'registry.json'),
        '--registry-set': 'layer1', '--purpose': 'fixed_diagnostic', '--action-mode': 'delta',
        '--language': 'ja', '--template': 'base', '--close-gate-radius': '0.03',
        '--dataset-root': str(path.parent / 'dataset'), '--dataset-repo-id': 'dataset',
        '--image-size': '128', '--device': 'cpu',
        '--seed': '0', '--out': str(output_dir / 'repro1/result.json'),
    }

    record = _state(output_dir)['stages']['compare']
    assert record['state'] == ('done' if standard_ok else 'failed')
    assert record['command'] == calls
    assert record['repro_comparison'] == {'standard': int(not standard_ok), 'strict': int(not strict_ok)}
    assert set(record['outputs']) == {
        'repro1/result.json', 'repro1/run.log', 'repro2/result.json', 'repro2/run.log',
        'repro_check.txt', 'repro_check_strict.txt',
    }
    for filename, mode, ok in [('repro_check.txt', '標準', standard_ok),
                               ('repro_check_strict.txt', 'strict', strict_ok)]:
        assert (output_dir / filename).read_text() == (
            f'タスク数: 1\n推論の種: first=0 second=0\nモード: {mode}\n'
            f'判定: {"一致" if ok else "不一致"}\n')
    assert (f'standard={int(not standard_ok)} strict={int(not strict_ok)}'
            in (output_dir / eval_pipeline.STATUS_LOG).read_text())
    if standard_ok:
        assert eval_pipeline.run_pipeline(path) is None
        assert len(calls) == 2
        (output_dir / 'repro_check_strict.txt').unlink()
        assert eval_pipeline.run_pipeline(path) == 'compare: output missing or sha256 mismatch'
    else:
        calls.clear()
        checks.clear()
        standard_ok = True
        assert eval_pipeline.run_pipeline(path, retry_ids=['compare']) is None
        assert _state(output_dir)['stages']['compare']['attempts'] == 2
        for artifact in ('repro1', 'repro2', 'repro_check.txt', 'repro_check_strict.txt'):
            assert len(list(output_dir.glob(f'{artifact}.failed-*'))) == 1


@pytest.mark.parametrize('failure', [None, 'contrast', 'formal', 'safety'])
def test_connected_pipeline(plan_file, monkeypatch, capsys, failure):
    from so101_rl_env import pickplace

    plan, path = plan_file
    output_dir = Path(plan['output_dir']).expanduser()
    registration = output_dir / 'formal_registration.json'
    registration.write_text(json.dumps({'code_sha256': {'eval_vla.py': 'registered code hash'}}))
    plan['formal_registration']['sha256'] = task_registry.file_sha256(registration)
    floor = path.parent / 'floor.json'
    floor.write_text('{"default_min": 1}')
    plan['floor_criteria']['sha256'] = task_registry.file_sha256(floor)

    tasks = path.parent / 'tasks.json'
    tasks.write_text(json.dumps({'tasks': [
        {'color': 'red', 'zone_color': 'red', 'template_id': 'base', 'block_pos': [0.2, 0, 0.02]},
    ]}))
    registry_path = Path(plan['registry']).expanduser()
    registry = task_registry.load_registry(registry_path)
    for entry in registry['task_sets'].values():
        entry['sha256'] = task_registry.file_sha256(tasks)
    task_registry.save_registry(registry_path, registry)

    plan['stages'].insert(5, {'id': 'contrast', 'kind': 'record_eval', 'task_set': 'main',
                              'needs': ['safety']})
    analysis = plan['stages'][0]
    analysis.update(needs=['formal', 'safety'], after=['contrast', 'intermediate', 'english_ref'])
    if failure == 'formal':
        plan['stages'].append({'id': 'after_formal', 'kind': 'train_complete', 'after': ['formal']})
    path.write_text(json.dumps(plan))
    monkeypatch.setattr(pickplace, 'PickPlaceEnv',
                        lambda: type('JointLimits', (), {'lower': [-1.0], 'upper': [1.0]})())

    calls = []
    execute = eval_pipeline._execute_stage

    def fake_runner(plan, stage, info, registry, registration, ctx):
        name = info['id']
        calls.append(name)
        if name == failure and name != 'safety':
            return 7
        if stage['kind'] in eval_pipeline.EVAL_KINDS:
            _write_result(info)
            result_path = info['output_dir'] / 'result.json'
            result = json.loads(result_path.read_text())
            result['results'] = [{
                'index': 0, 'steps': 1, 'color': 'red', 'template_id': 'base', 'success': True,
                'trace': {'action': [[float('nan') if failure == 'safety' else 0.1]],
                          'q': [[0.0]], 'dist': [0.02], 'dist_xy': [0.02], 'dz': [0.0]},
                'grasp_events': [{'dist': 0.02, 'attached_after': True}],
            }]
            result_path.write_text(json.dumps(result))
            return 0
        if stage['kind'] == 'repro':
            for repro_name in eval_pipeline.REPRO_RUNS:
                repro_dir = info['output_dir'].parent / repro_name
                repro_dir.mkdir(exist_ok=True)
                (repro_dir / 'result.json').write_text(json.dumps({
                    'summary': _reference_summary(),
                }))
            return 0
        if stage['kind'] == 'train_complete':
            return 0
        return execute(plan, stage, info, registry, registration, ctx)

    monkeypatch.setattr(eval_pipeline, '_execute_stage', fake_runner)
    argv = ['run', '--plan', str(path)]
    assert eval_pipeline.main(argv) == int(failure is not None)
    records = _state(output_dir)['stages']
    if failure == 'formal':
        assert calls == ['train', 'repro', 'formal', 'after_formal']
        assert records['after_formal']['state'] == 'done'
        assert records['safety']['reason'] == 'needs did not succeed: formal'
        assert records['english_ref']['reason'] == 'needs did not succeed: subset'
        return
    safety = json.loads((output_dir / 'safety_record.json').read_text())
    assert safety['n_results'] == 1
    if failure == 'safety':
        assert calls == ['train', 'repro', 'formal', 'safety']
        assert safety['nonfinite_action_steps'] == 1
        assert '非有限の行動' in (output_dir / 'ANOMALY.txt').read_text()
        assert records['contrast']['reason'] == 'needs did not succeed: safety'
        assert 'see ANOMALY.txt' in capsys.readouterr().err
        return
    assert calls == ['train', 'repro', 'formal', 'safety', 'contrast', 'intermediate_010000',
                     'intermediate_020000', 'subset', 'english_ref', 'analysis']
    assert {name: record['state'] for name, record in records.items()} == {
        name: 'failed' if name == failure else 'done' for name in calls
    }
    analysis = json.loads((output_dir / 'analysis.json').read_text())
    assert analysis['safety_record'] == safety
    assert analysis['formal']['combo_floors']['red->red']['met'] is True
    assert analysis['learning_curve']['has_intermediate'] is True
    assert analysis['english_ref']['funnel']['success'] == 1
    assert (analysis['contrast'] is None) == (failure == 'contrast')
    assert '# 失敗分析の下書き' in (output_dir / 'failure_analysis_draft.md').read_text()
    assert records['safety']['outputs'].keys() == {'safety_record.json'}
    assert records['analysis']['outputs'].keys() == {'analysis.json', 'failure_analysis_draft.md'}
    calls.clear()
    assert eval_pipeline.main(argv) == int(failure is not None)
    assert not calls


def test_preflight_resolves_unique_task_sets_once_and_sets_execution_conditions(
        plan_file, monkeypatch):
    plan, path = plan_file
    output_dir = Path(plan['output_dir']).expanduser()
    loader_calls = []
    ctx_calls = []

    def spy_ctx():
        ctx_calls.append(True)
        return SimpleNamespace(provenance=deepcopy(_FAKE_EXECUTION_CONDITIONS))

    def spy_loader(*, task_path=None, registry_entry=None):
        loader_calls.append((str(task_path), registry_entry))
        return [{} for _ in range(registry_entry['count'])], deepcopy(_FAKE_EXECUTION_CONDITIONS)

    monkeypatch.setattr(eval_pipeline, 'load_generation_context', spy_ctx)
    monkeypatch.setattr(eval_pipeline, 'load_resolved_tasks', spy_loader)

    def fail_train(stage, info):
        return 1

    assert eval_pipeline.run_pipeline(path, fail_train) is not None
    assert len(ctx_calls) == 1
    assert len(loader_calls) == 2
    assert _state(output_dir)['execution_conditions'] == _FAKE_EXECUTION_CONDITIONS


@pytest.mark.parametrize(('mutation', 'expected_msg'), [
    ('drop_section', 'state.execution_conditions is required'),
    ('drop_def', 'state.execution_conditions.object_definition'),
    ('wrong_def', 'state.execution_conditions.object_definition mismatch'),
    ('wrong_commit', 'state.execution_conditions.object_definition_repo_commit mismatch'),
])
def test_resume_rejects_invalid_or_mismatched_execution_conditions(
        pipeline_run, mutation, expected_msg):
    _, path, output_dir = pipeline_run
    assert eval_pipeline.run_pipeline(path, lambda stage, info: _write_result(info)) is None
    state = _state(output_dir)
    if mutation == 'drop_section':
        del state['execution_conditions']
    elif mutation == 'drop_def':
        del state['execution_conditions']['object_definition']
    elif mutation == 'wrong_def':
        state['execution_conditions']['object_definition']['type_id'] = 'other_block'
    elif mutation == 'wrong_commit':
        state['execution_conditions']['object_definition_repo_commit'] = '0' * 40
    eval_pipeline.run_manifest.write_manifest(output_dir / 'pipeline_state.json', state)

    reason = eval_pipeline.run_pipeline(path, _unexpected_runner)
    assert expected_msg in reason
    assert _state(output_dir) == state


def test_repro_provenance_mismatch_fails_stage(executor_run, monkeypatch):
    plan, path, output_dir = executor_run
    plan['stages'] = [{'id': 'compare', 'kind': 'repro', 'task_set': 'layer1'}]
    path.write_text(json.dumps(plan), encoding='utf-8')
    monkeypatch.setattr(eval_pipeline, '_check_code_hashes', lambda reg: None)
    calls = []

    def run(command, *, cwd, env, stdout, stderr):
        calls.append(command)
        prov = deepcopy(_FAKE_EXECUTION_CONDITIONS)
        if len(calls) == 2:
            prov['object_definition_repo_commit'] = '9' * 40
        Path(_flag(command, '--out')).write_text(json.dumps({'summary': _reference_summary(prov)}))
        return subprocess.CompletedProcess(command, 0)

    monkeypatch.setattr(eval_pipeline.subprocess, 'run', run)
    monkeypatch.setattr(
        eval_pipeline.repro_check, 'compare_outputs',
        lambda first, second, strict=False: {
            'ok': True, 'n_tasks': 1, 'seeds': (0, 0), 'reasons': [], 'mismatches': [],
        },
    )
    reason = eval_pipeline.run_pipeline(path)
    assert 'repro2 provenance.object_definition_repo_commit mismatch' in reason
    assert _state(output_dir)['stages']['compare']['state'] == 'failed'


def _eval_stage(stage_id, kind='record_eval', **extra):
    return {'id': stage_id, 'kind': kind, 'task_set': 'main', **extra}


@pytest.mark.parametrize(('stages', 'message'), [
    # 大文字小文字だけの違い、評価ログ、状態ファイル、出力先内の入力、
    # 固定名の生成物、再現の出力は、どれも段の出力先として取り合えない。
    ([_eval_stage('contrast'), _eval_stage('Contrast')], 'output name collision'),
    ([_eval_stage('formal', 'formal_eval'), _eval_stage('formal.stdout.log')],
     'output name collision'),
    ([_eval_stage('formal', 'formal_eval'), _eval_stage('formal.stderr.log')],
     'output name collision'),
    ([_eval_stage('pipeline_state.json')], 'the pipeline itself'),
    ([_eval_stage('Pipeline_Status.Log')], 'the pipeline itself'),
    ([_eval_stage('.pipeline.lock')], 'the pipeline itself'),
    ([_eval_stage('pipeline_run.json')], 'the pipeline itself'),
    ([_eval_stage('pipeline_detached.log')], 'the pipeline itself'),
    ([_eval_stage('.pipeline.launch.lock')], 'the pipeline itself'),
    ([_eval_stage('formal_registration.json')], 'formal_registration input'),
    ([_eval_stage('formal', 'formal_eval'), _eval_stage('analysis.json'),
      {'id': 'analysis', 'kind': 'analysis',
       'layers': dict.fromkeys(('L1', 'L2', 'L3'), 'layer1')}], 'output name collision'),
    ([_eval_stage('repro1'), {'id': 'compare', 'kind': 'repro', 'task_set': 'main'}],
     'output name collision'),
    ([_eval_stage('formal')], 'reserved for formal_eval'),
    ([{'id': 'Formal', 'kind': 'train_complete'}], 'reserved for formal_eval'),
])
def test_output_name_collisions_and_role_swaps_are_rejected(plan_file, stages, message):
    plan, _ = plan_file
    plan['stages'] = stages
    with pytest.raises(ValueError, match=message):
        eval_pipeline.validate_plan(plan)


@pytest.mark.parametrize('stage_id', ['contrast', 'english_ref', 'intermediate_010000',
                                      'Intermediate_x', 'repro1', 'repro2'])
def test_formal_eval_must_not_use_reference_output_names(plan_file, stage_id):
    plan, _ = plan_file
    plan['stages'] = [_eval_stage(stage_id, 'formal_eval')]
    with pytest.raises(ValueError, match='reference output names'):
        eval_pipeline.validate_plan(plan)


def test_input_nested_under_a_stage_output_is_rejected(plan_file):
    plan, _ = plan_file
    nested = Path(plan['output_dir']).expanduser() / 'formal' / 'registration.json'
    nested.parent.mkdir()
    nested.write_text('{}', encoding='utf-8')
    plan['formal_registration'] = {
        'path': 'formal/registration.json', 'sha256': task_registry.file_sha256(nested)}
    plan['stages'] = [_eval_stage('formal', 'formal_eval')]
    with pytest.raises(ValueError, match='formal_registration input'):
        eval_pipeline.validate_plan(plan)


def test_separated_formal_and_reference_outputs_are_accepted(plan_file):
    plan, _ = plan_file
    # 入力同士が同じ直下の場所を共有するのは衝突ではない。
    plan['floor_criteria'] = dict(plan['formal_registration'])
    plan['stages'] = [
        _eval_stage('formal', 'formal_eval'), _eval_stage('contrast'),
        _eval_stage('english_ref'),
        _eval_stage('sweep', foreach='intermediate'),
        {'id': 'compare', 'kind': 'repro', 'task_set': 'main'},
    ]
    eval_pipeline.validate_plan(plan)


@pytest.mark.parametrize(('kind', 'change', 'message'), [
    ('formal_eval', {'purpose': 'fixed_diagnostic'}, 'purpose mismatch'),
    ('formal_eval', {'official_outcome': None}, 'no official_outcome'),
    ('record_eval', {'purpose': 'formal'}, 'purpose mismatch'),
    ('record_eval', {'formal_registration': {}}, 'carries formal fields'),
    ('record_eval', {'official_outcome': {'pass': True}}, 'carries formal fields'),
    ('record_eval', {'formal_qualification': {'qualified': True}}, 'carries formal fields'),
])
def test_result_role_swap_fails_the_stage(pipeline_run, kind, change, message):
    plan, path, output_dir = pipeline_run
    stage_id = 'formal' if kind == 'formal_eval' else 'diagnostic'
    plan['stages'] = [_eval_stage(stage_id, kind)]
    path.write_text(json.dumps(plan), encoding='utf-8')

    def run(stage, info):
        _write_result(info)
        result_path = info['output_dir'] / 'result.json'
        result = json.loads(result_path.read_text())
        result['summary'].update(change)
        result_path.write_text(json.dumps(result), encoding='utf-8')
        return 0

    assert message in eval_pipeline.run_pipeline(path, run)
    assert _state(output_dir)['stages'][stage_id]['state'] == 'failed'


def test_result_provenance_purpose_swap_fails_the_stage(pipeline_run):
    plan, path, _ = pipeline_run
    plan['stages'] = [_eval_stage('diagnostic')]
    path.write_text(json.dumps(plan), encoding='utf-8')

    def run(stage, info):
        _write_result(info)
        result_path = info['output_dir'] / 'result.json'
        result = json.loads(result_path.read_text())
        result['summary']['provenance']['purpose'] = 'formal'
        result_path.write_text(json.dumps(result), encoding='utf-8')
        return 0

    assert 'purpose mismatch' in eval_pipeline.run_pipeline(path, run)


def test_input_link_name_inside_the_output_is_reserved(plan_file, tmp_path):
    plan, _ = plan_file
    outside = tmp_path / 'registration.json'
    outside.write_text('{}', encoding='utf-8')
    (Path(plan['output_dir']).expanduser() / 'formal.stdout.log').symlink_to(outside)
    plan['formal_registration'] = {
        'path': 'formal.stdout.log', 'sha256': task_registry.file_sha256(outside)}
    plan['stages'] = [_eval_stage('formal', 'formal_eval')]
    with pytest.raises(ValueError, match='formal_registration input'):
        eval_pipeline.validate_plan(plan)


@pytest.mark.parametrize(('log_name', 'key', 'link'), [
    ('formal.stdout.log', 'formal_registration', 'relative_symlink'),
    ('intermediate_020000.stderr.log', 'floor_criteria', 'symlink'),
    ('english_ref.stdout.log', 'registry', 'hardlink'),
])
def test_eval_log_aliasing_an_input_is_rejected(plan_file, tmp_path, log_name, key, link):
    plan, path = plan_file
    output_dir = tmp_path / 'eval output'
    target = {'formal_registration': output_dir / 'formal_registration.json',
              'floor_criteria': tmp_path / 'floor.json',
              'registry': tmp_path / 'registry.json'}[key]
    before = target.read_bytes()
    log = output_dir / log_name
    if link == 'hardlink':
        os.link(target, log)
    else:
        log.symlink_to(target.name if link == 'relative_symlink' else target)
    message = f"eval log '{log_name}' is the same file as the {key} input"
    with pytest.raises(ValueError, match=message):
        eval_pipeline.validate_plan(plan)
    assert message in eval_pipeline.run_pipeline(path, _unexpected_runner)
    assert target.read_bytes() == before
    assert not (output_dir / 'pipeline_state.json').exists()


def test_existing_eval_logs_that_are_not_inputs_are_accepted(plan_file, tmp_path):
    plan, _ = plan_file
    output_dir = tmp_path / 'eval output'
    # 再開時に残っている通常のログ。内容が入力と同じでも別の実体なら止めない。
    (output_dir / 'formal.stdout.log').write_bytes((tmp_path / 'floor.json').read_bytes())
    (output_dir / 'formal.stderr.log').write_text('previous run', encoding='utf-8')
    eval_pipeline.validate_plan(plan)


@pytest.mark.parametrize('relative', ['contrast', 'english_ref', 'intermediate_010000'])
def test_analysis_inputs_reject_a_formal_result_under_a_reference_name(tmp_path, relative):
    result = tmp_path / relative / 'result.json'
    result.parent.mkdir()
    summary = _reference_summary()
    summary['official_outcome'] = {'pass': True}
    result.write_text(json.dumps({'summary': summary}), encoding='utf-8')
    with pytest.raises(ValueError, match='carries formal fields'):
        eval_pipeline._verify_analysis_inputs(tmp_path)
    summary['official_outcome'] = None
    result.write_text(json.dumps({'summary': summary}), encoding='utf-8')
    eval_pipeline._verify_analysis_inputs(tmp_path)


@pytest.mark.parametrize(('log_name', 'input_name', 'hardlink'), [
    ('formal.stdout.log', 'tasks.json', False),
    ('intermediate_020000.stderr.log', 'plan.json', True),
    ('pipeline_status.log', 'plan.json', False),
    ('pipeline_status.log', 'registry.json', True),
])
def test_pipeline_log_input_alias_stops_at_each_entry(
        plan_file, tmp_path, monkeypatch, capsys, log_name, input_name, hardlink):
    _, plan_path = plan_file
    target = tmp_path / input_name
    before = target.read_bytes()
    output = tmp_path / 'eval output'
    log = output / log_name
    if hardlink:
        os.link(target, log)
    else:
        log.symlink_to(Path('..') / input_name)

    monkeypatch.setattr(eval_pipeline.detached_run, 'launch', _unexpected_runner)
    monkeypatch.setattr(eval_pipeline, '_validate_registry_inputs', _unexpected_runner)
    message = f"log '{log_name}' is the same file as"
    with pytest.raises(SystemExit) as exc:
        eval_pipeline.main(['check', '--plan', str(plan_path)])
    assert exc.value.code == 1
    assert message in capsys.readouterr().err
    assert message in eval_pipeline.run_pipeline(plan_path, _unexpected_runner)
    with pytest.raises(ValueError, match=message):
        eval_pipeline.run_pipeline_detached(plan_path)
    assert target.read_bytes() == before
    assert not (output / 'pipeline_state.json').exists()


@pytest.mark.parametrize(('input_name', 'hardlink'), [('plan.json', True), ('floor.json', False)])
def test_detached_log_input_alias_only_stops_detach(
        plan_file, tmp_path, monkeypatch, input_name, hardlink):
    plan, plan_path = plan_file
    plan['stages'] = []
    plan_path.write_text(json.dumps(plan), encoding='utf-8')
    target = tmp_path / input_name
    before = target.read_bytes()
    log = tmp_path / 'eval output' / 'pipeline_detached.log'
    if hardlink:
        os.link(target, log)
    else:
        log.symlink_to(Path('..') / input_name)

    monkeypatch.setattr(eval_pipeline, '_git_state', lambda _: {})
    monkeypatch.setattr(eval_pipeline.detached_run, 'launch', _unexpected_runner)
    assert eval_pipeline.main(['check', '--plan', str(plan_path)]) == 0
    assert eval_pipeline.run_pipeline(plan_path, _unexpected_runner) is None
    with pytest.raises(ValueError, match="log 'pipeline_detached.log' is the same file as"):
        eval_pipeline.run_pipeline_detached(plan_path)
    assert target.read_bytes() == before


def test_empty_foreach_does_not_claim_eval_logs(plan_file, tmp_path):
    plan, plan_path = plan_file
    plan['checkpoints']['intermediate'] = []
    plan_path.write_text(json.dumps(plan), encoding='utf-8')
    (tmp_path / 'eval output' / 'intermediate_020000.stderr.log').symlink_to(plan_path)
    eval_pipeline.load_plan(plan_path)


def test_existing_append_logs_are_accepted_when_separate_from_inputs(plan_file, tmp_path):
    _, plan_path = plan_file
    output = tmp_path / 'eval output'
    for name in ('pipeline_status.log', 'pipeline_detached.log'):
        (output / name).write_bytes(plan_path.read_bytes())
    eval_pipeline.load_plan(plan_path)


@pytest.mark.parametrize('layout', [
    'direct', 'relative_path', 'symlink', 'intermediate_file_link', 'intermediate_dir_link',
    'external_hardlink', 'external_output_target', 'no_old_output',
])
def test_retry_preserves_plan_inside_failed_output(pipeline_run, monkeypatch, layout):
    _, plan_path, output = pipeline_run
    tmp_path = plan_path.parent
    stage_dir = output / 'formal'
    nested_plan = stage_dir / 'plan.json'

    def fail(stage, info):
        if layout != 'no_old_output':
            info['output_dir'].mkdir()
        return 7

    assert 'code 7' in eval_pipeline.run_pipeline(plan_path, fail)

    if layout in {'direct', 'relative_path', 'symlink', 'external_hardlink'}:
        plan_path.rename(nested_plan)
        if layout == 'symlink':
            plan_path.symlink_to(nested_plan.relative_to(tmp_path))
        elif layout == 'external_hardlink':
            os.link(nested_plan, plan_path)
        elif layout == 'relative_path':
            monkeypatch.chdir(tmp_path)
            plan_path = nested_plan.relative_to(tmp_path)
        else:
            plan_path = nested_plan
    elif layout == 'intermediate_file_link':
        (stage_dir / 'hop').symlink_to('../../plan.json')
        plan_path = tmp_path / 'entry'
        plan_path.symlink_to((stage_dir / 'hop').relative_to(tmp_path))
    elif layout == 'intermediate_dir_link':
        (stage_dir / 'hop').symlink_to('../..', target_is_directory=True)
        entry = tmp_path / 'entry'
        entry.symlink_to((stage_dir / 'hop').relative_to(tmp_path), target_is_directory=True)
        plan_path = entry / 'plan.json'
    elif layout == 'external_output_target':
        stage_dir.rmdir()
        stage_dir.symlink_to(tmp_path, target_is_directory=True)

    before = _state(output)
    if layout in {'external_hardlink', 'external_output_target', 'no_old_output'}:
        raw = plan_path.read_bytes()
        assert eval_pipeline.run_pipeline(plan_path, lambda _, info: _write_result(info), ['formal']) is None
        assert plan_path.read_bytes() == raw
    else:
        reason = eval_pipeline.run_pipeline(plan_path, _unexpected_runner, ['formal'])
        assert 'retry would archive the plan input' in reason
        assert plan_path.is_file()
        assert _state(output) == before
        assert not list(output.glob('formal.failed-*'))


@pytest.mark.parametrize('via_directory_link', [False, True])
def test_root_status_rejects_lookup_through_state(pipeline_run, via_directory_link):
    plan, plan_path, output = pipeline_run
    plan['stages'] = []
    plan_path.write_text(json.dumps(plan), encoding='utf-8')
    state = output / 'pipeline_state.json'
    target = state.name
    if via_directory_link:
        (plan_path.parent / 'back').symlink_to(output.name, target_is_directory=True)
        target = f'../back/{target}'
    (output / 'pipeline_status.log').symlink_to(target)

    message = 'output file collision'
    with pytest.raises(ValueError, match=message):
        eval_pipeline.load_plan(plan_path)
    assert message in (eval_pipeline.run_pipeline(plan_path, _unexpected_runner) or '')
    assert not state.exists()


def test_detached_output_alias_only_stops_detach(pipeline_run, monkeypatch):
    plan, plan_path, output = pipeline_run
    plan['stages'] = []
    plan_path.write_text(json.dumps(plan), encoding='utf-8')
    (output / 'pipeline_detached.log').symlink_to('pipeline_status.log')
    launches = []
    monkeypatch.setattr(eval_pipeline.detached_run, 'launch',
                        lambda *_args, **_kwargs: launches.append(True))
    eval_pipeline.load_plan(plan_path)
    assert eval_pipeline.run_pipeline(plan_path, _unexpected_runner) is None
    with pytest.raises(ValueError, match='output file collision'):
        eval_pipeline.run_pipeline_detached(plan_path)
    assert not launches


def test_resume_skips_completed_foreach_with_result_aliased_to_log(pipeline_run):
    plan, plan_path, output = pipeline_run
    plan['stages'] = [
        {'id': 'sweep', 'kind': 'record_eval', 'task_set': 'main', 'foreach': 'intermediate'},
    ]
    plan_path.write_text(json.dumps(plan), encoding='utf-8')
    assert eval_pipeline.run_pipeline(plan_path, lambda _, info: _write_result(info)) is None
    result = output / 'intermediate_010000/result.json'
    raw = result.read_bytes()
    os.link(result, output / 'intermediate_010000.stdout.log')

    assert eval_pipeline.run_pipeline(plan_path, _unexpected_runner) is None
    assert result.read_bytes() == raw


def test_retry_archives_failed_repro_report_aliased_to_tasks(executor_run, monkeypatch):
    plan, plan_path, output = executor_run
    plan['stages'] = [{'id': 'compare', 'kind': 'repro', 'task_set': 'layer1'}]
    plan_path.write_text(json.dumps(plan), encoding='utf-8')
    tasks = plan_path.parent / 'tasks.json'
    raw = tasks.read_bytes()
    report = output / 'repro_check.txt'
    assert 'code 7' in eval_pipeline.run_pipeline(plan_path, lambda *_: 7)
    os.link(tasks, report)

    def run(command, **_kwargs):
        Path(_flag(command, '--out')).write_text(json.dumps({'summary': _reference_summary()}))
        return subprocess.CompletedProcess(command, 0)

    monkeypatch.setattr(eval_pipeline, '_check_code_hashes', lambda _: None)
    monkeypatch.setattr(eval_pipeline.subprocess, 'run', run)
    monkeypatch.setattr(eval_pipeline.repro_check, 'compare_outputs',
                        lambda *_args, **_kwargs: {'ok': True, 'n_tasks': 1, 'seeds': (0, 0),
                                                  'reasons': [], 'mismatches': []})
    assert eval_pipeline.run_pipeline(plan_path, retry_ids=['compare']) is None
    archived, = output.glob('repro_check.txt.failed-*')
    assert archived.samefile(tasks)
    assert tasks.read_bytes() == raw
    assert report.is_file() and not report.samefile(tasks)


def test_status_hardlink_to_old_state_survives_atomic_replacement(pipeline_run):
    _, plan_path, output = pipeline_run
    assert eval_pipeline.run_pipeline(plan_path, lambda _, info: _write_result(info)) is None
    status_log = output / 'pipeline_status.log'
    state = output / 'pipeline_state.json'
    status_log.unlink()
    os.link(state, status_log)

    assert eval_pipeline.run_pipeline(plan_path, _unexpected_runner) is None
    assert _state(output)['stages']['formal']['state'] == 'done'
    assert not status_log.samefile(state)


@pytest.mark.parametrize(('log_name', 'target', 'message'), [
    ('english_ref.stdout.log', 'formal/result.json', "follows 'formal'"),
    ('formal.stderr.log', 'repro_check.txt', "follows 'repro_check.txt'"),
    ('pipeline_status.log', 'safety_record.json', "follows 'safety_record.json'"),
    ('intermediate_010000.stdout.log', 'pipeline_status.log',
     "is the same file as 'pipeline_status.log'"),
])
def test_log_linked_to_an_output_or_status_log_is_rejected(
        plan_file, log_name, target, message):
    plan, path = plan_file
    output_dir = Path(plan['output_dir']).expanduser()
    (output_dir / log_name).symlink_to(target)
    expected = f"output file collision: '{log_name}' {message}"
    with pytest.raises(ValueError, match=expected):
        eval_pipeline.validate_plan(plan)
    assert expected in eval_pipeline.run_pipeline(path, _unexpected_runner)
    assert not (output_dir / 'pipeline_state.json').exists()


@pytest.mark.parametrize('log_name', ['ref.stdout.log', 'ref.stderr.log', 'pipeline_status.log'])
def test_log_hardlinked_to_a_completed_output_stops_before_writing(pipeline_run, log_name):
    plan, path, output_dir = pipeline_run
    plan['stages'].append(
        {'id': 'ref', 'kind': 'record_eval', 'task_set': 'main', 'needs': ['formal']})
    path.write_text(json.dumps(plan), encoding='utf-8')

    def fail_ref(stage, info):
        return 7 if info['id'] == 'ref' else _write_result(info)

    assert 'code 7' in eval_pipeline.run_pipeline(path, fail_ref)
    result = output_dir / 'formal/result.json'
    before = result.read_bytes()
    state = _state(output_dir)
    log = output_dir / log_name
    log.unlink(missing_ok=True)
    os.link(result, log)

    assert eval_pipeline.run_pipeline(path, _unexpected_runner, ['ref']) == (
        f"output file collision: '{log_name}' is the same file as 'formal/result.json'")
    assert result.read_bytes() == before
    assert _state(output_dir) == state


@pytest.mark.parametrize('layout', ['direct', 'symlink', 'tasks'])
def test_detached_record_does_not_replace_an_input(pipeline_run, monkeypatch, layout):
    plan, path, output_dir = pipeline_run
    record = output_dir / 'pipeline_run.json'
    key = 'plan'
    if layout == 'tasks':
        key = "task_set 'main'"
        registry_path = path.parent / 'registry.json'
        registry = task_registry.load_registry(registry_path)
        (path.parent / 'tasks.json').rename(record)
        registry['task_sets']['main']['source_path'] = str(record)
        task_registry.save_registry(registry_path, registry)
        victim = record
    else:
        path.rename(record)
        if layout == 'symlink':
            path.symlink_to(record)
        else:
            path = record
        victim = path
    before = victim.read_bytes()
    monkeypatch.setattr(eval_pipeline.detached_run, 'launch', _unexpected_runner)
    with pytest.raises(ValueError, match=f'detached run would replace the {key} input'):
        eval_pipeline.run_pipeline_detached(path)
    assert victim.read_bytes() == before
    # 実行記録を書かない入口は従来どおり受け付ける。
    eval_pipeline.load_plan(path)


@pytest.mark.parametrize('layout', ['hardlink', 'record_links_to_plan'])
def test_detached_record_accepts_links_that_keep_the_plan(pipeline_run, monkeypatch, layout):
    _, path, output_dir = pipeline_run
    record = output_dir / 'pipeline_run.json'
    if layout == 'hardlink':
        os.link(path, record)
    else:
        record.symlink_to(path)
    launches = []
    monkeypatch.setattr(eval_pipeline.detached_run, 'launch',
                        lambda *_args, **_kwargs: launches.append(True))
    eval_pipeline.run_pipeline_detached(path)
    assert launches == [True]


@pytest.mark.parametrize(('log_name', 'layout'), [
    ('formal.stdout.log', 'relative'),
    ('formal.stderr.log', 'absolute'),
    ('intermediate_020000.stdout.log', 'via_directory_link'),
    ('intermediate_010000.stderr.log', 'chain'),
])
def test_eval_log_rejects_lookup_through_state(
        pipeline_run, monkeypatch, log_name, layout):
    plan, plan_path, output = pipeline_run
    plan['stages'].append(
        {'id': 'sweep', 'kind': 'record_eval', 'task_set': 'main', 'foreach': 'intermediate'})
    plan_path.write_text(json.dumps(plan), encoding='utf-8')
    state = output / 'pipeline_state.json'
    target = state.name
    if layout == 'absolute':
        target = state
    elif layout == 'via_directory_link':
        (plan_path.parent / 'back').symlink_to(output.name, target_is_directory=True)
        target = f'../back/{state.name}'
    elif layout == 'chain':
        (output / 'hop').symlink_to(state.name)
        target = 'hop'
    (output / log_name).symlink_to(target)
    monkeypatch.setattr(eval_pipeline.detached_run, 'launch', _unexpected_runner)

    message = f"output file collision: '{log_name}' follows 'pipeline_state.json'"
    with pytest.raises(ValueError, match=message):
        eval_pipeline.load_plan(plan_path)
    with pytest.raises(ValueError, match=message):
        eval_pipeline.run_pipeline_detached(plan_path)
    assert eval_pipeline.run_pipeline(plan_path, _unexpected_runner) == message
    assert not state.exists()


def test_completed_stage_log_linked_to_state_stops_until_unlinked(pipeline_run):
    _, plan_path, output = pipeline_run
    assert eval_pipeline.run_pipeline(plan_path, lambda _, info: _write_result(info)) is None
    state = output / 'pipeline_state.json'
    before = state.read_bytes()
    log = output / 'formal.stdout.log'
    log.symlink_to(state.name)

    assert eval_pipeline.run_pipeline(plan_path, _unexpected_runner) == (
        "output file collision: 'formal.stdout.log' follows 'pipeline_state.json'")
    assert state.read_bytes() == before
    log.unlink()
    assert eval_pipeline.run_pipeline(plan_path, _unexpected_runner) is None


@pytest.mark.parametrize('layout', ['hardlink_to_old_state', 'unrelated_symlink'])
def test_eval_log_links_that_keep_the_state_are_accepted(
        executor_run, monkeypatch, layout):
    _, plan_path, output = executor_run
    assert 'code 7' in eval_pipeline.run_pipeline(plan_path, lambda *_: 7)
    state = output / 'pipeline_state.json'
    log = output / 'formal.stdout.log'
    if layout == 'hardlink_to_old_state':
        os.link(state, log)
    else:
        log.symlink_to(plan_path.parent / 'elsewhere.log')

    def run(command, *, stdout, **_kwargs):
        stdout.write(b'eval output')
        stdout.flush()
        assert _state(output)['stages']['formal']['state'] == 'running'
        _write_result({'output_dir': Path(_flag(command, '--out')).parent, 'command': command})
        return subprocess.CompletedProcess(command, 0)

    monkeypatch.setattr(eval_pipeline, '_check_code_hashes', lambda _: None)
    monkeypatch.setattr(eval_pipeline.subprocess, 'run', run)
    assert eval_pipeline.run_pipeline(plan_path, retry_ids=['formal']) is None
    assert _state(output)['stages']['formal']['state'] == 'done'
    assert log.read_bytes() == b'eval output'


@pytest.mark.parametrize('layout', ['relative', 'absolute', 'via_directory_link', 'chain'])
def test_detached_log_rejects_lookup_through_state(pipeline_run, monkeypatch, layout):
    plan, plan_path, output = pipeline_run
    state = output / 'pipeline_state.json'
    target = state.name
    if layout == 'absolute':
        target = state
    elif layout == 'via_directory_link':
        (plan_path.parent / 'back').symlink_to(output.name, target_is_directory=True)
        target = f'../back/{state.name}'
    elif layout == 'chain':
        (output / 'hop').symlink_to(state.name)
        target = 'hop'
    (output / 'pipeline_detached.log').symlink_to(target)
    launches = []
    monkeypatch.setattr(eval_pipeline.detached_run, 'launch',
                        lambda *_args, **_kwargs: launches.append(True))

    with pytest.raises(ValueError, match="'pipeline_detached.log' follows 'pipeline_state.json'"):
        eval_pipeline.run_pipeline_detached(plan_path)
    assert eval_pipeline.main(['run', '--plan', str(plan_path), '--detach']) == 1
    assert not launches
    assert not state.exists()
    assert not (output / 'pipeline_run.json').exists()
    # デタッチログを書かない入口は従来どおり受け付け、状態は壊れない。
    eval_pipeline.load_plan(plan_path)
    assert eval_pipeline.run_pipeline(plan_path, lambda _, info: _write_result(info)) is None
    assert _state(output)['stages']['formal']['state'] == 'done'


def test_detached_log_stops_for_completed_state_until_unlinked(pipeline_run, monkeypatch):
    _, plan_path, output = pipeline_run
    assert eval_pipeline.run_pipeline(plan_path, lambda _, info: _write_result(info)) is None
    state = output / 'pipeline_state.json'
    before = state.read_bytes()
    log = output / 'pipeline_detached.log'
    log.symlink_to(state.name)
    launches = []
    monkeypatch.setattr(eval_pipeline.detached_run, 'launch',
                        lambda *_args, **_kwargs: launches.append(True))

    with pytest.raises(ValueError, match="'pipeline_detached.log' follows 'pipeline_state.json'"):
        eval_pipeline.run_pipeline_detached(plan_path)
    assert not launches
    assert state.read_bytes() == before
    log.unlink()
    eval_pipeline.run_pipeline_detached(plan_path)
    assert launches == [True]


@pytest.mark.parametrize('layout', ['unrelated_symlink', 'existing_log', 'no_log'])
def test_detached_log_that_keeps_the_state_is_accepted(pipeline_run, monkeypatch, layout):
    _, plan_path, output = pipeline_run
    log = output / 'pipeline_detached.log'
    if layout == 'unrelated_symlink':
        log.symlink_to(plan_path.parent / 'elsewhere.log')
    elif layout == 'existing_log':
        log.write_text('earlier run\n', encoding='utf-8')
    launches = []
    monkeypatch.setattr(eval_pipeline.detached_run, 'launch',
                        lambda *_args, **_kwargs: launches.append(True))
    eval_pipeline.run_pipeline_detached(plan_path)
    assert launches == [True]


def test_detached_log_hardlinked_to_state_stops_only_detach(pipeline_run, monkeypatch):
    _, plan_path, output = pipeline_run
    assert eval_pipeline.run_pipeline(plan_path, lambda _, info: _write_result(info)) is None
    state = output / 'pipeline_state.json'
    before = state.read_bytes()
    log = output / 'pipeline_detached.log'
    os.link(state, log)
    launches = []
    monkeypatch.setattr(eval_pipeline.detached_run, 'launch',
                        lambda *_args, **_kwargs: launches.append(True))

    with pytest.raises(ValueError, match="'pipeline_detached.log' is the same file as "
                                         "'pipeline_state.json'"):
        eval_pipeline.run_pipeline_detached(plan_path)
    assert not launches
    assert state.read_bytes() == before
    # check と通常 run（デタッチログを書かない入口）は受け付ける。
    eval_pipeline.load_plan(plan_path)
    assert eval_pipeline.run_pipeline(plan_path, lambda _, info: _write_result(info)) is None
    log.unlink()
    eval_pipeline.run_pipeline_detached(plan_path)
    assert launches == [True]


def _failing_ref(stage, info):
    code = _write_result(info)
    return 7 if info['id'] == 'ref' else code


def _run_with_failed_ref(pipeline_run):
    """formal を完了させ、結果を書いて失敗した ref を残した出力先を作る。"""
    plan, path, output_dir = pipeline_run
    plan['stages'].append(
        {'id': 'ref', 'kind': 'record_eval', 'task_set': 'main', 'needs': ['formal']})
    path.write_text(json.dumps(plan), encoding='utf-8')

    assert 'code 7' in eval_pipeline.run_pipeline(path, _failing_ref)
    return path, output_dir


@pytest.mark.parametrize(('log_name', 'retry'), [
    ('ref.stdout.log', ['ref']), ('pipeline_status.log', []), ('pipeline_status.log', ['ref']),
])
def test_log_hardlinked_to_a_failed_output_stops_before_writing(pipeline_run, log_name, retry):
    path, output_dir = _run_with_failed_ref(pipeline_run)
    result = output_dir / 'ref/result.json'
    before = result.read_bytes()
    state = _state(output_dir)
    log = output_dir / log_name
    log.unlink(missing_ok=True)
    os.link(result, log)

    assert eval_pipeline.run_pipeline(path, _unexpected_runner, retry) == (
        f"output file collision: '{log_name}' is the same file as 'ref/result.json'")
    assert result.read_bytes() == before
    assert _state(output_dir) == state


def test_log_hardlinked_to_an_unfinished_output_is_found_on_disk(pipeline_run):
    path, output_dir = _run_with_failed_ref(pipeline_run)
    state = _state(output_dir)
    state['stages']['ref']['outputs'] = {}
    eval_pipeline.run_manifest.write_manifest(output_dir / 'pipeline_state.json', state)
    (output_dir / 'pipeline_status.log').unlink()
    os.link(output_dir / 'ref/result.json', output_dir / 'pipeline_status.log')

    assert eval_pipeline.run_pipeline(path, _unexpected_runner) == (
        "output file collision: 'pipeline_status.log' is the same file as 'ref/result.json'")


def test_retry_with_separate_logs_still_runs_after_a_failed_output(pipeline_run):
    path, output_dir = _run_with_failed_ref(pipeline_run)
    assert eval_pipeline.run_pipeline(
        path, lambda _, info: _write_result(info), ['ref']) is None
    assert _state(output_dir)['stages']['ref']['state'] == 'done'


@pytest.mark.parametrize('target', ['formal/result.json', 'ref/result.json'])
def test_detached_log_hardlinked_to_a_stage_output_stops_only_detach(
        pipeline_run, monkeypatch, target):
    path, output_dir = _run_with_failed_ref(pipeline_run)
    result = output_dir / target
    before = result.read_bytes()
    log = output_dir / 'pipeline_detached.log'
    os.link(result, log)
    launches = []
    monkeypatch.setattr(eval_pipeline.detached_run, 'launch',
                        lambda *_args, **_kwargs: launches.append(True))

    with pytest.raises(ValueError, match=f"'pipeline_detached.log' is the same file as '{target}'"):
        eval_pipeline.run_pipeline_detached(path)
    assert not launches
    assert result.read_bytes() == before
    # デタッチログを書かない check と通常 run は受け付ける。
    eval_pipeline.load_plan(path)
    assert eval_pipeline.run_pipeline(
        path, lambda _, info: _write_result(info), ['ref']) is None
    log.unlink()
    eval_pipeline.run_pipeline_detached(path)
    assert launches == [True]


def test_detached_log_hardlinked_to_an_output_left_running_stops_only_detach(
        pipeline_run, monkeypatch):
    path, output_dir = _run_with_failed_ref(pipeline_run)
    state = _state(output_dir)
    state['stages']['ref']['state'] = 'running'
    eval_pipeline.run_manifest.write_manifest(output_dir / 'pipeline_state.json', state)
    partial = output_dir / 'ref/partial.json'
    partial.write_text('p' * 900, encoding='utf-8')
    os.link(partial, output_dir / 'pipeline_detached.log')
    launches = []
    monkeypatch.setattr(eval_pipeline.detached_run, 'launch',
                        lambda *_args, **_kwargs: launches.append(True))

    with pytest.raises(ValueError, match="'pipeline_detached.log' is the same file as "
                                         "'ref/partial.json'"):
        eval_pipeline.run_pipeline_detached(path)
    assert not launches
    assert partial.read_text(encoding='utf-8') == 'p' * 900


@pytest.mark.parametrize('log_name', ['pipeline_status.log', 'ref.stdout.log'])
def test_log_hardlinked_to_an_archived_failed_output_stops_before_writing(
        pipeline_run, log_name):
    path, output_dir = _run_with_failed_ref(pipeline_run)
    (output_dir / 'ref/old.json').write_text('o' * 900, encoding='utf-8')
    assert 'code 7' in eval_pipeline.run_pipeline(path, _failing_ref, ['ref'])
    archived = next(output_dir.glob('ref.failed-*')) / 'old.json'
    log = output_dir / log_name
    log.unlink(missing_ok=True)
    os.link(archived, log)

    assert eval_pipeline.run_pipeline(path, _unexpected_runner, ['ref']) == (
        f"output file collision: '{log_name}' is the same file as "
        f"'{archived.parent.name}/old.json'")
    assert archived.read_text(encoding='utf-8') == 'o' * 900


def test_retry_archives_and_reruns_when_an_earlier_archive_exists(pipeline_run, monkeypatch):
    path, output_dir = _run_with_failed_ref(pipeline_run)
    assert 'code 7' in eval_pipeline.run_pipeline(path, _failing_ref, ['ref'])
    assert eval_pipeline.run_pipeline(path, lambda _, info: _write_result(info), ['ref']) is None
    assert len(list(output_dir.glob('ref.failed-*'))) == 2
    assert _state(output_dir)['stages']['ref']['state'] == 'done'
    # 退避物が残っているだけの通常の状態では、デタッチ起動を止めない。
    monkeypatch.setattr(eval_pipeline.detached_run, 'launch', lambda *_a, **_k: None)
    eval_pipeline.run_pipeline_detached(path)


@pytest.mark.parametrize('state_text', ['not json', '{"stages": []}',
                                        '{"stages": {"formal": {"state": "done"}}}'])
def test_detached_launch_stops_for_an_unreadable_state(pipeline_run, monkeypatch, state_text):
    _, path, output_dir = pipeline_run
    (output_dir / 'pipeline_state.json').write_text(state_text, encoding='utf-8')
    launches = []
    monkeypatch.setattr(eval_pipeline.detached_run, 'launch',
                        lambda *_args, **_kwargs: launches.append(True))

    with pytest.raises(ValueError):
        eval_pipeline.run_pipeline_detached(path)
    assert eval_pipeline.main(['run', '--plan', str(path), '--detach']) == 1
    assert not launches


@pytest.mark.parametrize('layout', ['no_state', 'unrelated_hardlink', 'null_device'])
def test_detached_launch_accepts_logs_that_keep_stage_outputs(pipeline_run, monkeypatch, layout):
    path, output_dir = _run_with_failed_ref(pipeline_run) if layout != 'no_state' else (
        pipeline_run[1], pipeline_run[2])
    log = output_dir / 'pipeline_detached.log'
    if layout == 'unrelated_hardlink':
        (output_dir / 'earlier.log').write_text('earlier run\n', encoding='utf-8')
        os.link(output_dir / 'earlier.log', log)
    elif layout == 'null_device':
        log.symlink_to('/dev/null')
    launches = []
    monkeypatch.setattr(eval_pipeline.detached_run, 'launch',
                        lambda *_args, **_kwargs: launches.append(True))
    eval_pipeline.run_pipeline_detached(path)
    assert launches == [True]


def _run_record(output_dir):
    record = output_dir / 'pipeline_run.json'
    record.write_text('{"state": "finished"}\n', encoding='utf-8')
    return record


@pytest.mark.parametrize('log_name', ['pipeline_status.log', 'formal.stdout.log'])
@pytest.mark.parametrize(('link', 'message'), [
    ('symlink', "follows 'pipeline_run.json'"),
    ('hardlink', "is the same file as 'pipeline_run.json'"),
])
def test_log_linked_to_the_run_record_is_rejected(pipeline_run, log_name, link, message):
    _, path, output_dir = pipeline_run
    record = _run_record(output_dir)
    log = output_dir / log_name
    if link == 'symlink':
        log.symlink_to(record.name)
    else:
        os.link(record, log)

    expected = f"output file collision: '{log_name}' {message}"
    with pytest.raises(ValueError, match=expected):
        eval_pipeline.load_plan(path)
    assert expected in eval_pipeline.run_pipeline(path, _unexpected_runner)
    assert record.read_text(encoding='utf-8') == '{"state": "finished"}\n'
    assert not (output_dir / 'pipeline_state.json').exists()


def test_detached_log_linked_to_the_run_record_stops_only_detach(pipeline_run, monkeypatch):
    _, path, output_dir = pipeline_run
    record = _run_record(output_dir)
    (output_dir / 'pipeline_detached.log').symlink_to(record.name)
    launches = []
    monkeypatch.setattr(eval_pipeline.detached_run, 'launch',
                        lambda *_args, **_kwargs: launches.append(True))

    with pytest.raises(ValueError, match="'pipeline_detached.log' follows 'pipeline_run.json'"):
        eval_pipeline.run_pipeline_detached(path)
    assert not launches
    eval_pipeline.load_plan(path)


def test_separate_logs_are_accepted_next_to_an_earlier_run_record(pipeline_run):
    _, path, output_dir = pipeline_run
    record = _run_record(output_dir)
    eval_pipeline.load_plan(path)
    assert eval_pipeline.run_pipeline(path, lambda _, info: _write_result(info)) is None
    assert record.read_text(encoding='utf-8') == '{"state": "finished"}\n'


def _two_stage_plan(pipeline_run):
    plan, path, output_dir = pipeline_run
    plan['stages'].append(
        {'id': 'ref', 'kind': 'record_eval', 'task_set': 'main', 'needs': ['formal']})
    path.write_text(json.dumps(plan), encoding='utf-8')
    return path, output_dir


@pytest.mark.parametrize(('first', 'second', 'link'), [
    ('formal.stdout.log', 'formal.stderr.log', 'symlink'),
    ('formal.stdout.log', 'formal.stderr.log', 'hardlink'),
    ('formal.stdout.log', 'ref.stdout.log', 'symlink'),
    ('formal.stderr.log', 'ref.stderr.log', 'hardlink'),
])
def test_eval_logs_that_are_the_same_file_stop_before_writing(
        pipeline_run, first, second, link):
    path, output_dir = _two_stage_plan(pipeline_run)
    if link == 'symlink':
        (output_dir / second).symlink_to(first)
    else:
        (output_dir / first).write_bytes(b'earlier')
        os.link(output_dir / first, output_dir / second)

    eval_pipeline.load_plan(path)
    assert eval_pipeline.run_pipeline(path, _unexpected_runner) == (
        f"output file collision: '{second}' is the same file as '{first}'")
    assert not (output_dir / 'pipeline_state.json').exists()
    assert not (output_dir / 'formal').exists()


@pytest.mark.parametrize('layout', ['null_device', 'completed_stage_logs'])
def test_logs_that_are_not_both_written_regular_files_are_accepted(pipeline_run, layout):
    path, output_dir = _two_stage_plan(pipeline_run)
    if layout == 'null_device':
        for name in ('ref.stdout.log', 'ref.stderr.log'):
            (output_dir / name).symlink_to('/dev/null')
        runner = lambda _, info: _write_result(info)  # noqa: E731
    else:
        # 完了した段のログは今回は書かないので、同一でも従来どおり受け付ける。
        assert 'code 7' in eval_pipeline.run_pipeline(
            path, lambda _, info: 7 if info['id'] == 'ref' else _write_result(info))
        (output_dir / 'formal.stderr.log').unlink(missing_ok=True)
        (output_dir / 'formal.stdout.log').write_bytes(b'')
        (output_dir / 'formal.stderr.log').symlink_to('formal.stdout.log')
        runner = lambda _, info: _write_result(info)  # noqa: E731
    retry = ['ref'] if layout == 'completed_stage_logs' else []
    assert eval_pipeline.run_pipeline(path, runner, retry) is None


@pytest.mark.parametrize(('key', 'section', 'name', 'link'), [
    ('dataset.root', 'dataset', 'formal', 'direct'),
    ('dataset.root', 'dataset', 'analysis.json', 'symlink'),
    ('training.run_dir', 'training', 'pipeline_state.json', 'symlink'),
    ('training.run_dir', 'training', 'repro_check.txt', 'direct'),
    ('runtime.src_dir', 'runtime', 'intermediate_010000.stdout.log', 'hardlink'),
    ('runtime.src_dir', 'runtime', 'pipeline_status.log', 'symlink'),
])
def test_external_dependency_aliasing_an_output_is_rejected(
        plan_file, tmp_path, key, section, name, link):
    plan, path = plan_file
    output_dir = Path(plan['output_dir']).expanduser()
    target = output_dir / name
    field = {'dataset': 'root', 'training': 'run_dir', 'runtime': 'src_dir'}[section]
    if link == 'direct':
        plan[section][field] = str(target)
    else:
        alias = tmp_path / 'alias'
        if link == 'symlink':
            alias.symlink_to(target)
        else:
            target.write_bytes(b'log')
            os.link(target, alias)
        plan[section][field] = str(alias)
    path.write_text(json.dumps(plan), encoding='utf-8')

    expected = f'output file collision: {name!r} is also the {key} dependency'
    with pytest.raises(ValueError, match=expected):
        eval_pipeline.validate_plan(plan)
    assert expected in eval_pipeline.run_pipeline(path, _unexpected_runner)
    assert not (output_dir / 'pipeline_state.json').exists()


def _fake_definition_repo(root):
    (root / '.git').mkdir(parents=True)
    (root / 'object_definitions').mkdir()
    (root / 'object_definitions/index.yaml').write_text('{}', encoding='utf-8')
    cli = root / 'tools/sim2real/object_definition_compat.py'
    cli.parent.mkdir(parents=True)
    cli.write_text('', encoding='utf-8')
    return root


@pytest.mark.parametrize(('name', 'link'), [
    ('formal', 'direct'), ('analysis.json', 'symlink'), ('pipeline_state.json', 'symlink')])
def test_object_definition_repo_aliasing_an_output_is_rejected(
        plan_file, tmp_path, monkeypatch, name, link):
    plan, path = plan_file
    output_dir = Path(plan['output_dir']).expanduser()
    if link == 'direct':
        repo = _fake_definition_repo(output_dir / name)
    else:
        repo = _fake_definition_repo(tmp_path / 'repo')
        (output_dir / name).symlink_to(repo)
    monkeypatch.setenv('SO101_OBJECT_DEFINITION_REPO', str(repo))
    path.write_text(json.dumps(plan), encoding='utf-8')

    expected = f'output file collision: {name!r} is also the object definition repository'
    with pytest.raises(ValueError, match=expected):
        eval_pipeline.validate_plan(plan)
    assert expected in eval_pipeline.run_pipeline(path, _unexpected_runner)
    assert not list(repo.glob('pipeline_*'))


@pytest.mark.parametrize('layout', ['beside_output', 'unresolvable', 'invalid_env', 'unset'])
def test_object_definition_repo_that_is_not_an_alias_or_unresolved_is_accepted(
        plan_file, tmp_path, monkeypatch, layout):
    plan, path = plan_file
    monkeypatch.delenv('SO101_OBJECT_DEFINITION_REPO', raising=False)
    if layout == 'beside_output':
        monkeypatch.setenv('SO101_OBJECT_DEFINITION_REPO',
                           str(_fake_definition_repo(tmp_path / 'repo')))
    elif layout == 'invalid_env':
        monkeypatch.setenv('SO101_OBJECT_DEFINITION_REPO', str(tmp_path / 'missing'))
    elif layout == 'unresolvable':
        monkeypatch.setattr(eval_pipeline.object_definition_client, '_discover_repo_root',
                            lambda source: (_ for _ in ()).throw(OSError('no access')))
    eval_pipeline.validate_plan(plan)
    eval_pipeline.validate_plan(plan, detached=True)


def test_detached_files_only_collide_with_an_external_dependency_when_detached(
        plan_file, monkeypatch):
    plan, path = plan_file
    plan['dataset']['root'] = str(Path(plan['output_dir']).expanduser() / 'pipeline_run.json')
    path.write_text(json.dumps(plan), encoding='utf-8')
    eval_pipeline.validate_plan(plan)
    with pytest.raises(ValueError, match="'pipeline_run.json' is also the dataset.root"):
        eval_pipeline.validate_plan(plan, detached=True)


def test_external_dependencies_beside_the_output_are_accepted(plan_file, tmp_path):
    plan, path = plan_file
    (tmp_path / 'dataset').mkdir()
    plan['dataset']['root'] = str(tmp_path / 'dataset')
    plan['training']['run_dir'] = str(Path(plan['output_dir']).expanduser() / 'training_run')
    path.write_text(json.dumps(plan), encoding='utf-8')
    eval_pipeline.validate_plan(plan)


class _FixedClock(eval_pipeline.datetime):
    @classmethod
    def now(cls, tz=None):
        return cls(2026, 12, 12, tzinfo=tz)


@pytest.mark.parametrize('kind', ['directory', 'file'])
def test_retry_does_not_overwrite_an_existing_archive_target(pipeline_run, monkeypatch, kind):
    plan, path, output_dir = pipeline_run
    if kind == 'file':
        plan['stages'].append(
            {'id': 'safety', 'kind': 'safety_check', 'target': 'formal', 'needs': ['formal']})
        path.write_text(json.dumps(plan), encoding='utf-8')
    monkeypatch.setattr(eval_pipeline, 'datetime', _FixedClock)

    def fail(stage, info):
        if stage['kind'] == 'safety_check':
            (output_dir / 'ANOMALY.txt').write_text('anomaly', encoding='utf-8')
            return 1
        if kind == 'file':
            return _write_result(info)
        info['output_dir'].mkdir()
        return 7

    assert eval_pipeline.run_pipeline(path, fail)
    failed = 'formal' if kind == 'directory' else 'ANOMALY.txt'
    old = output_dir / failed
    archive = output_dir / f'{failed}.failed-20261212T000000000000Z'
    if kind == 'directory':
        archive.mkdir()
    else:
        archive.write_text('earlier archive', encoding='utf-8')
    before = _state(output_dir)

    def retry(stage, info):
        return 0 if stage['kind'] == 'safety_check' else _write_result(info)

    reason = eval_pipeline.run_pipeline(
        path, retry, ['formal' if kind == 'directory' else 'safety'])
    assert reason.startswith('retry archive target already exists')
    assert old.exists() and archive.exists()
    if kind == 'file':
        assert archive.read_text(encoding='utf-8') == 'earlier archive'
        assert old.read_text(encoding='utf-8') == 'anomaly'
    assert _state(output_dir)['stages'] == before['stages']
