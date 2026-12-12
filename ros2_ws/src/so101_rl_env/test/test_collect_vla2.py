"""collect_vla2 の組み合わせ管理・割り当て・記録の形のテスト。"""

import json
from pathlib import Path
import sys
import types

import numpy as np
import pytest

from so101_rl_env import collect_vla2 as cv
from so101_rl_env.object_definition_client import (
    ObjectDefinitionError,
    REPO_ENV_VAR,
    RESOLVED_OBJECT_KEY,
)
from so101_rl_env.pickplace import ZONES
from so101_rl_env.task_templates import TRAIN_TEMPLATE_IDS, instruction_text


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


def _install_fake_ppo(monkeypatch):
    class _FakePPO:
        @staticmethod
        def load(path, **kwargs):
            return None

    module = types.ModuleType('stable_baselines3')
    module.PPO = _FakePPO
    monkeypatch.setitem(sys.modules, 'stable_baselines3', module)


def _positions():
    i = 0
    while True:
        i += 1
        yield np.array([0.2, i * 1e-3, 0.02])


def _fake_episode(task):
    result = {'success': True, 'failure_stage': None, 'steps': 2,
              'object_pos': [0.0, 0.0, 0.02], 'placed_distance_m': 0.01}
    frames = [(np.zeros(20), np.zeros(6))] * 2
    return {'task': task, 'frames': frames, 'result': result}, result


def _run(per_combo, max_tries=10, fail=lambda task, n: None):
    tasks = []

    def attempt(task):
        tasks.append(task)
        stage = fail(task, len(tasks))
        if stage:
            return None, {'success': False, 'failure_stage': stage}
        return _fake_episode(task)

    source = _positions()
    out = cv.run_collection(attempt, lambda: next(source), per_combo,
                            max_tries)
    return tasks, out


def test_combinations_are_ordered_without_held_out():
    assert len(cv.COMBINATIONS) == 12
    assert cv.COMBINATIONS[:4] == (
        ('red', 'red'), ('red', 'blue'), ('red', 'yellow'), ('green', 'red'))
    assert cv.COMBINATIONS[-1] == ('yellow', 'yellow')
    assert not set(cv.COMBINATIONS) & set(cv.HELD_OUT_COMBINATIONS)


def test_templates_are_balanced_at_registered_size():
    per_combo = {c: [cv.template_id_for(c, k) for k in range(50)]
                 for c in range(12)}
    assert per_combo[1][:5] == ['train_p1', 'train_p2', 'train_p3', 'base',
                                'train_p1']
    for ids in per_combo.values():
        assert sorted(ids.count(t) for t in TRAIN_TEMPLATE_IDS) == [
            12, 12, 13, 13]
    flat = [t for ids in per_combo.values() for t in ids]
    assert [flat.count(t) for t in TRAIN_TEMPLATE_IDS] == [150] * 4


def test_round_robin_skips_completed_and_assigns_by_success_index():
    first = cv.COMBINATIONS[0]

    # 先頭の組み合わせだけ、1 回目の試行を失敗させる。
    def fail(task, n):
        return 'color' if n == 1 else None

    tasks, (episodes, by_combo, stopped) = _run(2, fail=fail)
    order = [(t['color'], t['zone_color']) for t in tasks]
    assert order == (list(cv.COMBINATIONS) * 2) + [first]
    assert len({tuple(t['block_pos']) for t in tasks}) == len(tasks)
    assert stopped is None and len(episodes) == 24
    assert by_combo['red->red'] == {
        'color': 'red', 'zone_color': 'red', 'tried': 3, 'successes': 2,
        'failure_breakdown': {'color': 1}}
    for c, combo in enumerate(cv.COMBINATIONS):
        mine = [e for e in episodes
                if (e['task']['color'], e['task']['zone_color']) == combo]
        assert [e['template_id'] for e in mine] == [
            cv.template_id_for(c, k) for k in range(2)]
        for e in mine:
            assert e['task_text'] == instruction_text(
                e['task'], e['template_id'])


def test_try_limit_stops_everything():
    def fail(task, n):
        bad = (task['color'], task['zone_color']) == ('red', 'blue')
        return 'grasp' if bad else None

    tasks, (episodes, by_combo, stopped) = _run(3, max_tries=3, fail=fail)
    assert stopped == 'red->blue'
    assert by_combo['red->blue']['tried'] == 3
    assert by_combo['red->blue']['successes'] == 0
    # 上限に達した試行で止まり、後ろの組み合わせは実行しない。
    assert len(tasks) == 12 * 2 + 2
    assert len(episodes) == sum(e['successes'] for e in by_combo.values())


def test_success_on_last_allowed_try_is_not_a_stop():
    _, (episodes, _, stopped) = _run(3, max_tries=3)
    assert stopped is None and len(episodes) == 36


def test_candidate_pool_excludes_and_advances_seed():
    def generate(seed, count):
        base = (seed - 100) * count
        return ([{'block_pos': np.array([base + i, 0.0, 0.02]),
                  'color': 'red'} for i in range(count)], count + 1)

    excluded = {cv.position_key([1.0 + 1e-12, 0.0, 0.02])}
    pool = cv.CandidatePool(generate, 100, 3, excluded)
    got = [pool.next_position()[0] for _ in range(4)]
    assert got == [0, 2, 3, 4]
    assert pool.seeds_used == [100, 101]
    assert pool.candidates_drawn == 8 and pool.pool_tasks == 6
    assert pool.excluded_removed == 1


def test_candidate_pool_does_not_loop_when_all_excluded():
    pool = cv.CandidatePool(
        lambda seed, count: ([{'block_pos': np.zeros(3)}], 1), 1, 1,
        {cv.position_key(np.zeros(3))})
    with pytest.raises(RuntimeError):
        pool.next_position()


def test_staging_layout_and_records(tmp_path):
    def fail(task, n):
        return 'lift' if n == 2 else None

    _, (episodes, by_combo, stopped) = _run(1, fail=fail)
    pool = cv.CandidatePool(None, 20261215, 1)
    summary = cv.build_summary(
        by_combo, pool, stopped, per_combo=1, max_tries_per_combo=10,
        model_path='m.zip', exclude_paths=['a.json'])
    assert (summary['tried'], summary['successes_recorded'],
            summary['failures']) == (13, 12, 1)
    assert summary['failure_breakdown'] == {'lift': 1}
    assert summary['completed'] and summary['plan_mode'] == 'none'
    assert summary['model'] == 'm.zip'

    out = tmp_path / 'staging'
    cv.write_staging(str(out), episodes, summary)
    sidecar = json.loads((out / 'collection_summary.json').read_text())
    assert sidecar['language_split'] == {
        'templates_version': 'vla2-1',
        'train_template_ids': ['base', 'train_p1', 'train_p2', 'train_p3'],
        'eval_only_template_ids': ['eval_e1', 'eval_e2'],
        'held_out_combinations': [['red', 'green'], ['green', 'blue'],
                                  ['blue', 'yellow'], ['yellow', 'red']],
    }
    assert set(sidecar['episodes'][0]) == {
        'color', 'zone_color', 'block_pos', 'steps', 'object_pos',
        'placed_distance_m', 'task', 'template_id', 'language'}
    with np.load(out / 'episodes.npz') as arrays:
        assert set(arrays.files) == {
            f'ep{i}_{k}' for i in range(12) for k in ('obs', 'act')}
    with pytest.raises(FileExistsError):
        cv.write_staging(str(out), episodes, summary)


def test_main_refuses_existing_output_before_loading_model(tmp_path):
    with pytest.raises(SystemExit, match='既にあります'):
        cv.main(['--model', 'missing.zip', '--out', str(tmp_path)])


def test_main_uses_generation_context_and_records_provenance(
        tmp_path, monkeypatch):
    _install_fake_ppo(monkeypatch)
    out = tmp_path / 'staging'
    ctx_calls = []
    gen_rest_zs = []
    resolve_calls = []
    collected_tasks = []

    orig_load_ctx = cv.load_generation_context
    orig_generate = cv.generate_tasks
    orig_resolve = cv.resolve_generated_tasks

    def spy_load_ctx():
        ctx = orig_load_ctx()
        ctx_calls.append(ctx)
        return ctx

    def spy_generate(chain, seed, count, **kwargs):
        assert 'start_rest_z' in kwargs
        gen_rest_zs.append(kwargs['start_rest_z'])
        return orig_generate(chain, seed=seed, count=count,
                             start_rest_z=kwargs['start_rest_z'])

    def spy_resolve(rows, context):
        assert context is ctx_calls[0]
        assert all(isinstance(r['block_pos'], list) for r in rows)
        resolved = orig_resolve(rows, context)
        resolve_calls.append(len(resolved))
        return resolved

    def fake_collect(tasks, model, urdf_path=None, **kwargs):
        assert len(tasks) == 1
        task = tasks[0]
        assert RESOLVED_OBJECT_KEY in task
        collected_tasks.append(task)
        ep, res = _fake_episode(task)
        return [ep], [res]

    monkeypatch.setattr(cv, 'load_generation_context', spy_load_ctx)
    monkeypatch.setattr(cv, 'generate_tasks', spy_generate)
    monkeypatch.setattr(cv, 'resolve_generated_tasks', spy_resolve)
    monkeypatch.setattr(cv, 'collect', fake_collect)

    rc = cv.main([
        '--model', 'dummy.zip',
        '--per-combo', '1',
        '--max-tries-per-combo', '1',
        '--out', str(out),
    ])
    assert rc == 0
    assert len(ctx_calls) == 1
    ctx = ctx_calls[0]
    assert gen_rest_zs and all(
        z == pytest.approx(ctx.start_rest_center_height_m)
        for z in gen_rest_zs)
    assert len(collected_tasks) == len(cv.COMBINATIONS)
    assert resolve_calls == [1] * len(cv.COMBINATIONS)
    for task in collected_tasks:
        resolved = task[RESOLVED_OBJECT_KEY]
        assert resolved['start_rest_center_height_m'] == pytest.approx(
            ctx.start_rest_center_height_m)
        assert resolved['start_center_m'][2] == pytest.approx(
            ctx.start_rest_center_height_m)

    sidecar = json.loads(
        (out / 'collection_summary.json').read_text(encoding='utf-8'))
    assert sidecar['summary']['object_definition'] == (
        ctx.provenance['object_definition'])
    assert sidecar['summary']['object_definition_repo_commit'] == (
        ctx.provenance['object_definition_repo_commit'])


def test_main_fails_before_collect_when_resolution_fails(
        tmp_path, monkeypatch):
    _install_fake_ppo(monkeypatch)
    out = tmp_path / 'staging'

    monkeypatch.setattr(
        cv, 'generate_tasks',
        lambda chain, seed, count, *, start_rest_z: (
            [{'block_pos': np.array([0.2, 0.0, 0.99]), 'color': 'red'}
             for _ in range(count)], count))
    monkeypatch.setattr(
        cv, 'collect',
        lambda *a, **kw: (_ for _ in ()).throw(
            AssertionError('collect must not be called')))

    with pytest.raises(ObjectDefinitionError):
        cv.main([
            '--model', 'dummy.zip',
            '--per-combo', '1',
            '--max-tries-per-combo', '1',
            '--out', str(out),
        ])
    assert not out.exists()


def test_real_teacher_collects_every_combination():
    """到達の方策なし（決め打ちの寄せだけ）で実際に収集する。"""
    from so101_rl_env.collect_demos import collect
    from so101_rl_env.kinematics import load_chain
    from so101_rl_env.pickplace import generate_tasks
    from so101_rl_env.urdf import default_urdf_path

    chain = load_chain(default_urdf_path())
    pool = cv.CandidatePool(
        lambda seed, count: generate_tasks(chain, seed=seed, count=count),
        cv.DEFAULT_SEED, 40)

    def attempt(task):
        episodes, results = collect([task], None)
        return (episodes[0] if episodes else None), results[0]

    episodes, _, stopped = cv.run_collection(
        attempt, pool.next_position, 1, 5)
    assert stopped is None and len(episodes) == 12
    for ep in episodes:
        obs = ep['frames'][0][0]
        np.testing.assert_array_equal(
            obs[16:19], ZONES[ep['task']['zone_color']])
