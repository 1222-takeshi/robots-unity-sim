"""ファイル経路入口の対象定義ローダ接続・解決済み置き場中心の結合テスト。"""

import json
from pathlib import Path
import sys
import types

import numpy as np
import pytest

from so101_rl_env import (
    collect_demos,
    collect_recovery,
    eval_handover,
    eval_vla,
)
from so101_rl_env.collect_demos import RecordingEnv
from so101_rl_env.object_definition_client import (
    GenerationContext,
    ObjectDefinitionError,
    RESOLVED_OBJECT_KEY,
)
from so101_rl_env.pickplace import (
    BLOCK_REST_Z,
    PickPlaceEnv,
    generate_tasks,
    tasks_to_jsonable,
)
from so101_rl_env.task_registry import (
    load_registry,
    register_task_set,
    save_registry,
)
from so101_rl_env.teacher import Teacher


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
    from so101_rl_env.object_definition_client import REPO_ENV_VAR
    monkeypatch.setenv(REPO_ENV_VAR, str(_repo_root()))


def _sample_tasks(count=2, seed=7):
    tasks, _ = generate_tasks(PickPlaceEnv().chain, seed=seed, count=count)
    return tasks


def _write_tasks(path: Path, tasks, *, seed=None):
    payload = {'tasks': tasks_to_jsonable(tasks)}
    if seed is not None:
        payload['seed'] = seed
    path.write_text(json.dumps(payload), encoding='utf-8')
    return path


def _resolved_task(base, *, zone_color='blue', zone_center_m=(0.22, -0.05, 0.06)):
    return {
        **base,
        'zone_color': zone_color,
        RESOLVED_OBJECT_KEY: {
            'start_center_m': base['block_pos'].tolist(),
            'start_rest_center_height_m': float(base['block_pos'][2]),
            'release_rest_center_height_m': float(zone_center_m[2]),
            'zone_center_m': list(zone_center_m),
            'start_surface_id': 'reference_desk',
            'release_surface_id': 'tray_release',
        },
    }


def _fake_context(rest_z=0.05):
    return GenerationContext(
        repo_root=Path('/tmp/fake-repo'),
        start_rest_center_height_m=rest_z,
        rest_center_height_m={'reference_desk': rest_z},
        legacy_reference={
            'type_id': 'block_cube_40',
            'schema_version': 1,
            'definition_version': 1,
            'normalized_text_sha256': 'a' * 64,
        },
        provenance={
            'object_definition': {
                'type_id': 'block_cube_40',
                'schema_version': 1,
                'definition_version': 1,
                'normalized_text_sha256': 'a' * 64,
                'repository': '1222-takeshi/robots-unity-sim-public',
                'index_path': 'object_definitions/index.yaml',
            },
            'object_definition_repo_commit': 'b' * 40,
        },
    )


def _install_fake_ppo(monkeypatch):
    class _FakePPO:
        @staticmethod
        def load(path, **kwargs):
            return None

    module = types.ModuleType('stable_baselines3')
    module.PPO = _FakePPO
    monkeypatch.setitem(sys.modules, 'stable_baselines3', module)



def _must_not_be_called(label):
    def forbidden(*args, **kwargs):
        raise AssertionError(f'{label} must not be called')

    return forbidden


def _write_unresolvable_tasks(path: Path) -> Path:
    path.write_text(json.dumps({
        'tasks': [{'color': 'red', 'block_pos': [0.1, 0.1, 0.99]}],
    }), encoding='utf-8')
    return path


def _forbid_lerobot_loads(monkeypatch):
    ds_mod = sys.modules['lerobot.datasets.lerobot_dataset']
    act_mod = sys.modules['lerobot.policies.act.modeling_act']
    monkeypatch.setattr(
        ds_mod, 'LeRobotDataset', _must_not_be_called('LeRobotDataset'))

    def forbidden_policy(cls, path):
        raise AssertionError('ACTPolicy.from_pretrained must not be called')

    monkeypatch.setattr(
        act_mod.ACTPolicy, 'from_pretrained', classmethod(forbidden_policy))

def test_collect_recovery_record_postgrasp_uses_task_zone_center(monkeypatch):
    base = _sample_tasks(1)[0]
    custom_zone = [0.22, -0.05, 0.06]
    task = _resolved_task(base, zone_center_m=custom_zone)

    env = PickPlaceEnv()
    env.reset(task)
    teacher = Teacher()
    assert teacher._final_approach(env, task['block_pos'], None)
    teacher._set_gripper(env, 1.0, 100)
    assert env.attached
    state = collect_recovery.full_state_of(env)

    seen_zones = []
    orig_finish = Teacher._finish_after_grasp

    def spy_finish(self, e, t, block, zone, plan=None):
        seen_zones.append(np.array(zone, dtype=float))
        return orig_finish(self, e, t, block, zone, plan=plan)

    monkeypatch.setattr(Teacher, '_finish_after_grasp', spy_finish)
    _, result = collect_recovery.record_postgrasp(task, state)
    assert result['success']
    np.testing.assert_allclose(seen_zones[-1], custom_zone)


def test_eval_handover_attached_uses_task_zone_center(monkeypatch):
    base = _sample_tasks(1)[0]
    custom_zone = [0.22, -0.05, 0.06]
    task = _resolved_task(base, zone_center_m=custom_zone)

    recorder = RecordingEnv(PickPlaceEnv())
    recorder.reset(task)
    teacher = Teacher()
    assert teacher._final_approach(recorder, task['block_pos'], None)
    teacher._set_gripper(recorder, 1.0, 100)
    assert recorder.attached
    actions = [a for _, a in recorder.frames]
    distance = float(np.linalg.norm(recorder.tcp() - recorder.object_pos))

    seen_zones = []
    orig_finish = teacher._finish_after_grasp

    def spy_finish(e, t, block, zone, plan=None):
        seen_zones.append(np.array(zone, dtype=float))
        return orig_finish(e, t, block, zone, plan=plan)

    monkeypatch.setattr(teacher, '_finish_after_grasp', spy_finish)
    it = iter(actions)
    result = eval_handover._handover(
        task, teacher, lambda e: next(it), lambda: None,
        len(actions), (distance, True, recorder.q[-1]))
    assert result['prefix_match']
    np.testing.assert_allclose(seen_zones[-1], custom_zone)


def test_eval_handover_main_uses_loader_and_slices_after_resolution(
        tmp_path, monkeypatch):
    _install_fake_ppo(monkeypatch)
    tasks = _sample_tasks(2)
    task_file = _write_tasks(tmp_path / 'tasks.json', tasks)
    out_file = tmp_path / 'out.json'

    seen = []
    orig_loader = eval_handover.load_resolved_tasks

    def spy_loader(*, task_path=None, registry_entry=None):
        loaded, prov = orig_loader(
            task_path=task_path, registry_entry=registry_entry)
        seen.append((Path(task_path), len(loaded)))
        return loaded, prov

    monkeypatch.setattr(eval_handover, 'load_resolved_tasks', spy_loader)
    monkeypatch.setattr(
        eval_handover, '_teacher0',
        lambda task, env, teacher: {
            't0': {'success': RESOLVED_OBJECT_KEY in task,
                   'failure_stage': None, 'steps': 1},
        })

    rc = eval_handover.main([
        '--checkpoint', 'dummy',
        '--tasks', str(task_file),
        '--out', str(out_file),
        '--mode', 'teacher0',
        '--model', str(tmp_path / 'model.zip'),
        '--max-tasks', '1',
    ])
    assert rc == 0
    assert seen == [(task_file, 2)]
    saved = json.loads(out_file.read_text(encoding='utf-8'))
    assert len(saved['results']) == 1
    assert saved['results'][0]['t0']['success'] is True


def test_eval_handover_main_fails_on_unresolvable_tasks(tmp_path):
    bad = tmp_path / 'bad.json'
    bad.write_text(json.dumps({
        'tasks': [{'color': 'red', 'block_pos': [0.1, 0.1, 0.99]}],
    }), encoding='utf-8')
    with pytest.raises(ObjectDefinitionError):
        eval_handover.main([
            '--checkpoint', 'dummy',
            '--tasks', str(bad),
            '--out', str(tmp_path / 'out.json'),
            '--mode', 'teacher0',
            '--model', str(tmp_path / 'model.zip'),
        ])


def test_collect_demos_main_uses_loader_and_generation_context(
        tmp_path, monkeypatch):
    _install_fake_ppo(monkeypatch)
    cand_tasks = _sample_tasks(1, seed=7)
    eval_tasks = _sample_tasks(1, seed=99)
    cand_file = _write_tasks(tmp_path / 'cand.json', cand_tasks, seed=12345)
    eval_file = _write_tasks(tmp_path / 'eval.json', eval_tasks)
    out_dir = tmp_path / 'out'

    ctx = _fake_context(rest_z=0.05)
    ctx_calls = []
    gen_rest_zs = []
    resolve_calls = []
    collected_tasks = []

    from so101_rl_env import object_definition_client as odc
    from so101_rl_env import pickplace as pp

    def fake_load_ctx():
        ctx_calls.append(True)
        return ctx

    real_generate = pp.generate_tasks

    def spy_generate(chain, seed, count, *, start_rest_z=BLOCK_REST_Z):
        gen_rest_zs.append(start_rest_z)
        return real_generate(chain, seed, 2, start_rest_z=start_rest_z)

    def fake_resolve(rows, context):
        assert context is ctx
        assert all(isinstance(r['block_pos'], list) for r in rows)
        resolve_calls.append(len(rows))
        out = []
        for r in rows:
            t = {'block_pos': np.array(r['block_pos'], dtype=float),
                 'color': r['color'],
                 RESOLVED_OBJECT_KEY: {
                     'start_center_m': list(r['block_pos']),
                     'start_rest_center_height_m': ctx.start_rest_center_height_m,
                     'release_rest_center_height_m': ctx.start_rest_center_height_m,
                     'zone_center_m': None,
                     'start_surface_id': 'reference_desk',
                     'release_surface_id': 'reference_desk',
                 }}
            out.append(t)
        return out

    def fake_collect(tasks, rl_model, urdf_path=None, **kwargs):
        collected_tasks.extend(tasks)
        eps, results = [], []
        for t in tasks:
            assert RESOLVED_OBJECT_KEY in t
            res = {'success': True, 'failure_stage': None, 'steps': 1,
                   'object_pos': t['block_pos'].tolist(),
                   'placed_distance_m': 0.0, 'approach_plan': None,
                   'color': t['color'], 'block_pos': t['block_pos'].tolist()}
            results.append(res)
            eps.append({
                'task': t,
                'frames': [(np.zeros(20, dtype=np.float32),
                            np.zeros(6, dtype=np.float32))],
                'result': res,
            })
        return eps, results

    monkeypatch.setattr(odc, 'load_generation_context', fake_load_ctx)
    monkeypatch.setattr(odc, 'resolve_generated_tasks', fake_resolve)
    monkeypatch.setattr(pp, 'generate_tasks', spy_generate)
    monkeypatch.setattr(collect_demos, 'collect', fake_collect)

    rc = collect_demos.main([
        '--candidates', str(cand_file),
        '--eval-tasks', str(eval_file),
        '--model', str(tmp_path / 'model.zip'),
        '--out', str(out_dir),
        '--target-successes', '2',
        '--extra-seed-start', '500',
    ])
    assert rc == 0
    assert len(ctx_calls) == 1
    assert gen_rest_zs == [0.05]
    assert resolve_calls == [2]
    summary = json.loads(
        (out_dir / 'collection_summary.json').read_text(encoding='utf-8'))
    assert summary['summary']['candidate_seeds_used'] == [12345, 500]
    assert summary['summary']['successes_recorded'] == 2


def _install_fake_lerobot_for_eval_act(monkeypatch):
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


@pytest.mark.parametrize(('purpose', 'dataset_explicit'), [
    ('development', True),
    ('formal', False),
])
def test_eval_act_main_loader_and_provenance(
        tmp_path, monkeypatch, purpose, dataset_explicit):
    pytest.importorskip('torch')
    from so101_rl_env import eval_act
    _install_fake_lerobot_for_eval_act(monkeypatch)
    tasks = _sample_tasks(2)
    task_file = _write_tasks(tmp_path / 'tasks.json', tasks)
    ckpt = tmp_path / 'ckpt'
    ckpt.mkdir()
    out_file = tmp_path / 'out.json'

    registry_file = tmp_path / 'registry.json'
    reg = load_registry(registry_file)
    entry = register_task_set(reg, 'fixed', task_file, 1, ['test'], 'ref')
    save_registry(registry_file, reg)

    loader_calls = []
    orig_loader = eval_act.load_resolved_tasks

    def spy_loader(*, task_path=None, registry_entry=None):
        loaded, prov = orig_loader(
            task_path=task_path, registry_entry=registry_entry)
        loader_calls.append({
            'task_path': task_path,
            'registry_entry': registry_entry,
            'count': len(loaded),
            'provenance': prov,
        })
        return loaded, prov

    class _OneStepEnv(PickPlaceEnv):
        def step(self, action):
            obs, _, _, info = super().step(action)
            return obs, True, False, info

    monkeypatch.setattr(eval_act, 'load_resolved_tasks', spy_loader)
    monkeypatch.setattr(eval_act, 'PickPlaceEnv', _OneStepEnv)

    argv = [
        '--checkpoint', str(ckpt),
        '--tasks', str(task_file),
        '--out', str(out_file),
        '--purpose', purpose,
    ]
    if purpose == 'formal':
        argv.extend(['--registry', str(registry_file), '--registry-set', 'fixed'])
    else:
        argv.extend(['--max-tasks', '1'])

    outer_argv = ['eval_act']
    if dataset_explicit:
        dataset_root = str(tmp_path / 'dataset')
        argv.extend([f'--dataset-root={dataset_root}',
                     '--dataset-repo-id', 'fake/actual'])
        outer_argv.append('--unrelated')
    else:
        outer_argv.extend(['--dataset-root', str(tmp_path / 'ambient'),
                           '--dataset-repo-id', 'fake/ambient'])
    monkeypatch.setattr(sys, 'argv', outer_argv)

    assert eval_act.main(argv) == 0
    assert len(loader_calls) == 1
    assert loader_calls[0]['count'] == 2
    if purpose == 'formal':
        assert loader_calls[0]['registry_entry'] == entry
    else:
        assert loader_calls[0]['registry_entry'] is None

    saved = json.loads(out_file.read_text(encoding='utf-8'))
    provenance = saved['summary']['provenance']
    assert provenance['argv'] == [outer_argv[0], *argv]
    assert provenance['dataset_root_explicit'] is dataset_explicit
    assert provenance['dataset_repo_id_explicit'] is dataset_explicit
    if dataset_explicit:
        assert provenance['dataset_root'] == dataset_root
        assert provenance['dataset_repo_id'] == 'fake/actual'
    expected_prov = loader_calls[0]['provenance']
    assert provenance['object_definition'] == expected_prov['object_definition']
    assert provenance['object_definition_repo_commit'] == (
        expected_prov['object_definition_repo_commit'])
    assert len(saved['results']) == (2 if purpose == 'formal' else 1)


def test_collect_recovery_main_uses_loader_and_generation_context(
        tmp_path, monkeypatch):
    _install_fake_lerobot_for_eval_act(monkeypatch)
    eval_tasks = _sample_tasks(1, seed=99)
    eval_file = _write_tasks(tmp_path / 'eval.json', eval_tasks)
    base_dir = tmp_path / 'base_staging'
    base_dir.mkdir()
    (base_dir / 'collection_summary.json').write_text(
        json.dumps({'summary': {}, 'episodes': []}), encoding='utf-8')
    np.savez_compressed(base_dir / 'episodes.npz')
    out_dir = tmp_path / 'out_staging'

    ctx = _fake_context(rest_z=0.05)
    loader_calls = []
    ctx_calls = []
    gen_rest_zs = []
    resolve_calls = []
    harvested = []

    orig_loader = collect_recovery.load_resolved_tasks

    def spy_loader(*, task_path=None, registry_entry=None):
        loaded, prov = orig_loader(
            task_path=task_path, registry_entry=registry_entry)
        loader_calls.append(task_path)
        return loaded, prov

    def fake_load_ctx():
        ctx_calls.append(True)
        return ctx

    real_generate = collect_recovery.generate_tasks

    def spy_generate(chain, seed, count, *, start_rest_z=BLOCK_REST_Z):
        gen_rest_zs.append(start_rest_z)
        return real_generate(chain, seed, 2, start_rest_z=start_rest_z)

    def fake_resolve(rows, context):
        assert context is ctx
        assert all(isinstance(r['block_pos'], list) for r in rows)
        resolve_calls.append(len(rows))
        return [
            {'block_pos': np.array(r['block_pos'], dtype=float),
             'color': r['color'],
             RESOLVED_OBJECT_KEY: {
                 'start_center_m': list(r['block_pos']),
                 'start_rest_center_height_m': ctx.start_rest_center_height_m,
                 'release_rest_center_height_m': ctx.start_rest_center_height_m,
                 'zone_center_m': None,
                 'start_surface_id': 'reference_desk',
                 'release_surface_id': 'reference_desk',
             }}
            for r in rows
        ]

    def fake_harvest(env, task, select_action):
        assert RESOLVED_OBJECT_KEY in task
        harvested.append(task)
        return {'offset_states': [], 'recovery': None,
                'postgrasp_state': None, 'policy_success': False}

    monkeypatch.setattr(collect_recovery, 'load_resolved_tasks', spy_loader)
    monkeypatch.setattr(
        collect_recovery, 'load_generation_context', fake_load_ctx)
    monkeypatch.setattr(
        collect_recovery, 'resolve_generated_tasks', fake_resolve)
    monkeypatch.setattr(collect_recovery, 'generate_tasks', spy_generate)
    monkeypatch.setattr(collect_recovery, 'rollout_harvest', fake_harvest)
    monkeypatch.setattr(collect_recovery, 'make_stratified_state',
                        lambda *a, **kw: None)
    monkeypatch.setattr(collect_recovery, 'MAX_TASKS', 1)

    rc = collect_recovery.main([
        '--checkpoint', 'dummy',
        '--dataset-root', 'dummy',
        '--eval-tasks', str(eval_file),
        '--base-staging', str(base_dir),
        '--out', str(out_dir),
        '--merged-out', str(tmp_path / 'merged'),
    ])
    assert rc == 0
    assert loader_calls == [str(eval_file)]
    assert len(ctx_calls) == 1
    assert gen_rest_zs == [0.05]
    assert resolve_calls == [2]
    assert len(harvested) == 1
    assert harvested[0][RESOLVED_OBJECT_KEY]['start_rest_center_height_m'] == pytest.approx(0.05)


def test_eval_vla_main_uses_loader_and_slices_after_resolution(
        tmp_path, monkeypatch):
    pytest.importorskip('torch')
    bad = tmp_path / 'bad.json'
    # 2行目が不正でも、解決後に max_tasks を切るため --max-tasks 1 でも開始前に失敗する。
    bad.write_text(json.dumps({
        'tasks': [
            {'color': 'red', 'block_pos': [0.1, 0.1, 0.02]},
            {'color': 'blue', 'block_pos': [0.1, 0.1, 0.99]},
        ],
    }), encoding='utf-8')
    fake_lerobot = types.ModuleType('lerobot')
    fake_lerobot.__version__ = '0.0-test'
    fake_transformers = types.ModuleType('transformers')
    fake_transformers.__version__ = '0.0-test'
    monkeypatch.setitem(sys.modules, 'lerobot', fake_lerobot)
    monkeypatch.setitem(sys.modules, 'transformers', fake_transformers)
    monkeypatch.setattr(
        eval_vla, '_load_policy',
        lambda *a, **kw: (_ for _ in ()).throw(AssertionError('must not load')))

    with pytest.raises(ObjectDefinitionError):
        eval_vla.main([
            '--checkpoint', 'x',
            '--tasks', str(bad),
            '--max-tasks', '1',
            '--out', str(tmp_path / 'out.json'),
        ])

    # 正常な2行を --max-tasks 1 で読むと、全行解決された後に先頭1件へ切られる。
    good = _write_tasks(tmp_path / 'good.json', _sample_tasks(2))
    checked = []

    def spy_check(tasks, default='base'):
        checked.append(tasks)
        raise SystemExit('stop_after_slice')

    monkeypatch.setattr(eval_vla, '_check_template_ids', spy_check)
    with pytest.raises(SystemExit, match='stop_after_slice'):
        eval_vla.main([
            '--checkpoint', 'x',
            '--tasks', str(good),
            '--max-tasks', '1',
            '--out', str(tmp_path / 'out.json'),
        ])
    assert len(checked) == 1
    assert len(checked[0]) == 1
    assert RESOLVED_OBJECT_KEY in checked[0][0]


@pytest.mark.parametrize('bad_input', ['candidates', 'eval_tasks'])
def test_collect_demos_main_fails_before_trial_on_unresolvable_tasks(
        tmp_path, monkeypatch, bad_input):
    _install_fake_ppo(monkeypatch)
    ppo_mod = sys.modules['stable_baselines3']
    monkeypatch.setattr(
        ppo_mod.PPO, 'load', staticmethod(_must_not_be_called('PPO.load')))
    monkeypatch.setattr(collect_demos, 'collect', _must_not_be_called('collect'))
    good = _write_tasks(tmp_path / 'good.json', _sample_tasks(1), seed=12345)
    bad = _write_unresolvable_tasks(tmp_path / 'bad.json')
    candidates = bad if bad_input == 'candidates' else good
    eval_tasks = bad if bad_input == 'eval_tasks' else good

    with pytest.raises(ObjectDefinitionError):
        collect_demos.main([
            '--candidates', str(candidates),
            '--eval-tasks', str(eval_tasks),
            '--model', str(tmp_path / 'model.zip'),
            '--out', str(tmp_path / 'out'),
        ])


def test_eval_act_main_fails_before_trial_on_unresolvable_tasks(
        tmp_path, monkeypatch):
    pytest.importorskip('torch')
    from so101_rl_env import eval_act

    _install_fake_lerobot_for_eval_act(monkeypatch)
    _forbid_lerobot_loads(monkeypatch)
    monkeypatch.setattr(
        eval_act, 'PickPlaceEnv', _must_not_be_called('PickPlaceEnv'))
    bad = _write_unresolvable_tasks(tmp_path / 'bad.json')

    with pytest.raises(ObjectDefinitionError):
        eval_act.main([
            '--checkpoint', 'dummy',
            '--tasks', str(bad),
            '--out', str(tmp_path / 'out.json'),
        ])


def test_collect_recovery_main_fails_before_trial_on_unresolvable_tasks(
        tmp_path, monkeypatch):
    _install_fake_lerobot_for_eval_act(monkeypatch)
    _forbid_lerobot_loads(monkeypatch)
    monkeypatch.setattr(
        collect_recovery, 'PickPlaceEnv', _must_not_be_called('PickPlaceEnv'))
    monkeypatch.setattr(
        collect_recovery, 'rollout_harvest',
        _must_not_be_called('rollout_harvest'))
    bad = _write_unresolvable_tasks(tmp_path / 'bad.json')

    with pytest.raises(ObjectDefinitionError):
        collect_recovery.main([
            '--checkpoint', 'dummy',
            '--dataset-root', 'dummy',
            '--eval-tasks', str(bad),
            '--base-staging', str(tmp_path / 'base_staging'),
            '--out', str(tmp_path / 'out_staging'),
            '--merged-out', str(tmp_path / 'merged'),
        ])
