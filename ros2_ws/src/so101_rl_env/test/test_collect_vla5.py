"""候補生成と先生役を差し替えて VLA-5 の層化収集を検証する。"""

import json
import math
from pathlib import Path
import sys
import types

import numpy as np
import pytest

from so101_rl_env import collect_vla5 as cv
from so101_rl_env.object_definition_client import (
    ObjectDefinitionError,
    REPO_ENV_VAR,
    RESOLVED_OBJECT_KEY,
)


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


@pytest.mark.parametrize(('x', 'y', 'expected'), [
    (math.nextafter(0.25, 0), 0, ('near', 'front')),
    (0.25, 0, ('middle', 'front')),
    (math.nextafter(0.32, 0), 0, ('middle', 'front')),
    (0.32, 0, ('far', 'front')),
    (0, 0.25, ('middle', 'rear')),
    (0, -0.32, ('far', 'rear')),
    (1e-6, -0.25, ('middle', 'front')),
    (-0.25, 0, ('middle', 'rear')),
])
def test_position_boundaries(x, y, expected):
    assert cv.classify_position([x, y, 0.02]) == expected


def test_default_slot_plan():
    plans = [cv.slot_plan(c, 50) for c in range(len(cv.COMBINATIONS))]
    assert plans == [
        {'far': 25, 'middle': 13, 'near': 12, 'rear': 13},
        {'far': 25, 'middle': 12, 'near': 13, 'rear': 12},
    ] * 6
    assert {key: sum(plan[key] for plan in plans) for key in plans[0]} == {
        'far': 300, 'middle': 150, 'near': 150, 'rear': 150,
    }


def make_pool(batches, excluded=()):
    def generate(seed, count):
        positions = batches[seed - cv.DEFAULT_SEED]
        return ([{'block_pos': p} for p in positions], len(positions))

    return cv.StratifiedCandidatePool(generate, cv.DEFAULT_SEED, 10, excluded)


def test_candidates_keep_generation_order_and_skip_exclusions():
    near = (0.2, 0, 0.02)
    excluded = (-0.33, 0, 0.02)
    first_far = (0.35, 0, 0.02)
    rear_far = (-0.35, 0, 0.02)
    later_far = (0.36, 0, 0.02)
    pool = make_pool([[near, excluded, first_far, rear_far],
                      [first_far, later_far]], [cv.position_key(excluded)])
    assert pool.next_position('far', True) == rear_far
    assert pool.next_position('far', False) == first_far
    assert pool.next_position('near', False) == near
    assert pool.next_position('far', True) == later_far
    assert pool.seeds_used == [cv.DEFAULT_SEED, cv.DEFAULT_SEED + 1]
    assert pool.excluded_removed == 2


def success(task):
    result = {'success': True, 'steps': 1, 'object_pos': [0, 0, 0.02],
              'placed_distance_m': 0.01}
    return {'task': task, 'result': result,
            'frames': [(np.zeros(20), np.zeros(6))]}, result


def test_collection_fills_strata_and_assigns_templates():
    positions = [(x, i * 1e-5, 0.02)
                 for x in (0.35, 0.28, 0.20, -0.35, -0.28, -0.20)
                 for i in range(301)]
    pool = make_pool([positions])
    episodes, counts, strata, stopped = cv.run_collection(
        success, pool.next_position, 50, 400)
    assert stopped is None and len(episodes) == 600
    assert len({cv.position_key(ep['task']['block_pos'])
                for ep in episodes}) == 600
    for c, (color, zone) in enumerate(cv.COMBINATIONS):
        name = cv.combo_name((color, zone))
        plan = cv.slot_plan(c, 50)
        group = episodes[c * 50:(c + 1) * 50]
        assert all((ep['task']['color'], ep['task']['zone_color']) ==
                   (color, zone) for ep in group)
        assert [cv.classify_position(ep['task']['block_pos'])[0]
                for ep in group] == [band for band in cv.RADIAL_BANDS
                                     for _ in range(plan[band])]
        assert [ep['template_id'] for ep in group] == [
            cv.template_id_for(c, k) for k in range(50)]
        assert counts[name]['successes'] == 50
        assert strata['stratum_target_delta_by_combo'][name] == dict.fromkeys(
            plan, 0)
    for key, expected in {'far': 300, 'middle': 150, 'near': 150,
                          'rear': 150, 'front': 450}.items():
        assert strata['by_stratum'][key] == {
            'tried': expected, 'successes': expected, 'success_rate': 1.0}


def test_retry_limit_and_partial_staging(tmp_path):
    pool = make_pool([[(0.35, 0, 0.02), (-0.35, 0, 0.02),
                       (0.28, 0, 0.02), (0.20, 0, 0.02)],
                      [(0.36, 0, 0.02)]])
    tried = []

    def attempt(task):
        tried.append(tuple(task['block_pos']))
        if len(tried) == 2:
            return success(task)
        return None, {'success': False, 'failure_stage': 'grasp'}

    episodes, counts, strata, stopped = cv.run_collection(
        attempt, pool.next_position, 4, 3)
    assert tried == [(0.35, 0, 0.02), (-0.35, 0, 0.02), (0.36, 0, 0.02)]
    assert stopped == 'red->red'
    assert counts[stopped]['failure_breakdown'] == {'grasp': 2}
    assert counts['red->blue']['tried'] == 0
    assert strata['by_stratum']['far'] == {
        'tried': 3, 'successes': 1, 'success_rate': 1 / 3}
    assert strata['by_stratum']['near']['success_rate'] is None
    summary = cv.build_summary(
        counts, pool, stopped, per_combo=4, max_tries_per_combo=3,
        model_path='model.zip', exclude_paths=[])
    summary.update(strata)
    out = tmp_path / 'staging'
    cv.write_staging(out, episodes, summary)
    sidecar = json.loads((out / 'collection_summary.json').read_text())
    assert set(sidecar) == {'summary', 'language_split', 'episodes'}
    assert sidecar['summary'] == summary
    assert sidecar['episodes'] == [cv.episode_record(episodes[0])]
    assert sidecar['episodes'][0]['language'] == 'ja'
    with np.load(out / 'episodes.npz') as arrays:
        assert set(arrays.files) == {'ep0_obs', 'ep0_act'}


def test_fallback_reports_actual_strata_and_target_deltas():
    batches = [[(0.27, (seed * 20 + i) * 1e-5, 0.02) for i in range(20)]
               for seed in range(49)]
    pool = make_pool(batches)
    episodes, _, strata, stopped = cv.run_collection(
        success, pool.next_position, 4, 4)
    assert stopped is None and len(episodes) == 48
    assert strata['by_stratum']['middle']['successes'] == 48
    assert strata['stratum_fallback_attempts'] == {'radius': 36, 'rear': 36}
    assert strata['stratum_target_delta_by_combo']['red->red'] == {
        'far': -2, 'middle': 3, 'near': -1, 'rear': -1}


def test_main_refuses_existing_output(tmp_path):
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
        ep, res = success(task)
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
    assert 'by_stratum' in sidecar['summary']
    assert 'stratum_targets_by_combo' in sidecar['summary']
    assert 'stratum_fallback_attempts' in sidecar['summary']


def test_main_fails_before_collect_when_resolution_fails(
        tmp_path, monkeypatch):
    _install_fake_ppo(monkeypatch)
    out = tmp_path / 'staging'

    monkeypatch.setattr(
        cv, 'generate_tasks',
        lambda chain, seed, count, *, start_rest_z: (
            [{'block_pos': np.array([0.28, 0.0, 0.99]), 'color': 'red'}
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
