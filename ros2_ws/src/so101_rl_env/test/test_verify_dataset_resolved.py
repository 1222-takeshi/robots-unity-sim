"""verify_dataset 再生入口の対象定義解決・来歴記録の実 CLI 結合テスト。"""

import json
from pathlib import Path
import sys
import types

import numpy as np
import pytest

from so101_rl_env import collect_corrections, collect_recovery, verify_dataset
from so101_rl_env.collect_corrections import Float32RecordingEnv, state_of
from so101_rl_env.collect_demos import split_obs
from so101_rl_env.collect_recovery import full_state_of
from so101_rl_env.object_definition_client import (
    ObjectDefinitionError,
    REPO_ENV_VAR,
    RESOLVED_OBJECT_KEY,
    load_generation_context,
)
from so101_rl_env.pickplace import (
    ZONES,
    PickPlaceEnv,
    color_fields,
    generate_tasks,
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
    monkeypatch.setenv(REPO_ENV_VAR, str(_repo_root()))


@pytest.fixture(scope='module')
def sample_block_pos():
    return generate_tasks(PickPlaceEnv().chain, seed=7, count=1)[0][0][
        'block_pos']


def _task(block_pos, color='red', zone_color=None, template_id=None):
    task = {'block_pos': np.array(block_pos, dtype=float), 'color': color}
    if zone_color is not None:
        task['zone_color'] = zone_color
    if template_id is not None:
        task['template_id'] = template_id
    return task


def _record_normal_episode(task):
    env = Float32RecordingEnv(PickPlaceEnv())
    result = Teacher().run(env, task)
    assert result['success']
    obs = np.stack([o for o, _ in env.frames]).astype(np.float32)
    actions = np.stack([a for _, a in env.frames]).astype(np.float32)
    entry = {
        **color_fields(task),
        'block_pos': [float(v) for v in task['block_pos']],
        'steps': len(actions),
        'object_pos': result['object_pos'],
    }
    if 'template_id' in task:
        entry['template_id'] = task['template_id']
    return obs, actions, entry


def _record_pregrasp_handover_episode(task):
    base = PickPlaceEnv()
    base.reset(task)
    # ブロック手前まで少し進めた未掴み状態から引き継ぐ。
    teacher = Teacher()
    assert teacher._move_jt(
        base, np.array(task['block_pos']) + np.array([0.03, 0.0, 0.04]),
        250, 0.01)
    state = state_of(base)
    state['steps'] = 12
    env, result = collect_recovery.record_takeover(task, state)
    assert result['success']
    obs = np.stack([o for o, _ in env.frames]).astype(np.float32)
    actions = np.stack([a for _, a in env.frames]).astype(np.float32)
    entry = {
        **color_fields(task),
        'block_pos': [float(v) for v in task['block_pos']],
        'steps': len(actions),
        'object_pos': result['object_pos'],
        'handover': {
            'q': state['q'].tolist(),
            'object_pos': state['object_pos'].tolist(),
            'env_step': state['steps'],
        },
    }
    return obs, actions, entry


def _record_postgrasp_handover_episode(task):
    base = PickPlaceEnv()
    base.reset(task)
    teacher = Teacher()
    assert teacher._final_approach(base, task['block_pos'], None)
    teacher._set_gripper(base, 1.0, 100)
    assert base.attached
    state = full_state_of(base)
    state['steps'] = 34
    env, result = collect_recovery.record_postgrasp(task, state)
    assert result['success']
    obs = np.stack([o for o, _ in env.frames]).astype(np.float32)
    actions = np.stack([a for _, a in env.frames]).astype(np.float32)
    entry = {
        **color_fields(task),
        'block_pos': [float(v) for v in task['block_pos']],
        'steps': len(actions),
        'object_pos': result['object_pos'],
        'handover': {
            'q': state['q'].tolist(),
            'object_pos': state['object_pos'].tolist(),
            'env_step': state['steps'],
            'grasp_offset': state['grasp_offset'].tolist(),
        },
    }
    return obs, actions, entry


def _install_fake_dataset(monkeypatch, root: Path, episodes):
    """episodes: [(obs, actions, entry), ...] を偽 LeRobotDataset として配置する。"""
    ep_indices = []
    all_actions = []
    all_states = []
    entries = []
    for idx, (obs, actions, entry) in enumerate(episodes):
        split = [split_obs(o) for o in obs]
        ep_indices.append(np.full(len(actions), idx, dtype=int))
        all_actions.append(actions)
        all_states.append(np.stack([s for s, _ in split]))
        entries.append(entry)

    n_episodes = len(episodes)
    n_frames = sum(len(a) for a in all_actions)
    hf_data = {
        'episode_index': np.concatenate(ep_indices),
        'action': np.concatenate(all_actions),
        'observation.state': np.concatenate(all_states),
    }

    class _FakeLeRobotDataset:
        num_episodes = n_episodes
        num_frames = n_frames
        meta = types.SimpleNamespace(info={
            'fps': 50,
            'features': {
                'observation.state': {'shape': (6,)},
                'observation.object_state': {'shape': (7,)},
                'action': {'shape': (6,)},
            },
        })
        hf_dataset = hf_data

        def __init__(self, **kwargs):
            pass

    for parent in ('lerobot', 'lerobot.datasets'):
        monkeypatch.setitem(sys.modules, parent, types.ModuleType(parent))
    ds_mod = types.ModuleType('lerobot.datasets.lerobot_dataset')
    ds_mod.LeRobotDataset = _FakeLeRobotDataset
    monkeypatch.setitem(sys.modules, 'lerobot.datasets.lerobot_dataset', ds_mod)

    summary_path = root / 'collection_summary.json'
    summary_text = json.dumps({'episodes': entries}, ensure_ascii=False)
    summary_path.write_text(summary_text, encoding='utf-8')
    return summary_path, summary_text


def _parse_stdout_json(captured: str) -> dict:
    start = captured.index('{\n')
    end = captured.rindex('\n}') + 2
    return json.loads(captured[start:end])


def test_verify_dataset_resolves_legacy_episodes_and_records_provenance(
        sample_block_pos, tmp_path, monkeypatch, capsys):
    ep0 = _record_normal_episode(_task(sample_block_pos, 'red'))
    ep1 = _record_normal_episode(
        _task(sample_block_pos, 'green', zone_color='blue', template_id='base'))
    summary_path, summary_before = _install_fake_dataset(
        monkeypatch, tmp_path, [ep0, ep1])

    events = []
    seen_tasks = []
    orig_load_ctx = verify_dataset.load_generation_context
    orig_resolve = verify_dataset.resolve_generated_tasks
    orig_reset = PickPlaceEnv.reset

    def spy_load_ctx():
        events.append('load_ctx')
        return orig_load_ctx()

    def spy_resolve(rows, ctx):
        events.append(('resolve', len(rows)))
        return orig_resolve(rows, ctx)

    def spy_reset(self, task):
        events.append('reset')
        seen_tasks.append(task)
        return orig_reset(self, task)

    monkeypatch.setattr(verify_dataset, 'load_generation_context', spy_load_ctx)
    monkeypatch.setattr(verify_dataset, 'resolve_generated_tasks', spy_resolve)
    monkeypatch.setattr(PickPlaceEnv, 'reset', spy_reset)

    rc = verify_dataset.main(['--dataset', str(tmp_path), '--replay-count', '2'])
    assert rc == 0
    assert events == ['load_ctx', ('resolve', 2), 'reset', 'reset']
    assert len(seen_tasks) == 2
    for task in seen_tasks:
        resolved = task[RESOLVED_OBJECT_KEY]
        assert resolved['start_rest_center_height_m'] == pytest.approx(0.02)
        assert resolved['release_rest_center_height_m'] == pytest.approx(0.02)
        assert resolved['start_surface_id'] == 'reference_desk'
        assert resolved['release_surface_id'] == 'reference_desk'

    expected_prov = load_generation_context().provenance
    saved = json.loads((tmp_path / 'verification.json').read_text(encoding='utf-8'))
    printed = _parse_stdout_json(capsys.readouterr().out)
    assert printed == saved
    assert all(saved['readback'].values())
    assert saved['episode_lengths_first5'] == [ep0[2]['steps'], ep1[2]['steps']]
    assert saved['replay_all_success'] is True
    assert len(saved['replay']) == 2
    assert all(r['success'] for r in saved['replay'])
    assert saved['object_definition'] == expected_prov['object_definition']
    assert saved['object_definition_repo_commit'] == (
        expected_prov['object_definition_repo_commit'])
    assert summary_path.read_text(encoding='utf-8') == summary_before


def test_verify_dataset_passes_resolved_task_to_handover_restorers(
        sample_block_pos, tmp_path, monkeypatch):
    ep_pre = _record_pregrasp_handover_episode(
        _task(sample_block_pos, 'red', zone_color='blue'))
    ep_post = _record_postgrasp_handover_episode(
        _task(sample_block_pos, 'yellow', zone_color='green'))
    _install_fake_dataset(monkeypatch, tmp_path, [ep_pre, ep_post])

    restored_pre = []
    restored_post = []
    orig_restore = collect_corrections.restore_env
    orig_restore_full = collect_recovery.restore_full_env

    def spy_restore(env, task, state):
        out = orig_restore(env, task, state)
        restored_pre.append((task, state, out.steps, out.attached,
                             out.q.copy(), out.object_pos.copy(),
                             out.start_rest_z, out.release_rest_z))
        return out

    def spy_restore_full(env, task, state):
        out = orig_restore_full(env, task, state)
        restored_post.append((task, state, out.steps, out.attached,
                              out.q.copy(), out.object_pos.copy(),
                              out.grasp_offset.copy(),
                              out.start_rest_z, out.release_rest_z))
        return out

    monkeypatch.setattr(collect_corrections, 'restore_env', spy_restore)
    monkeypatch.setattr(collect_recovery, 'restore_full_env', spy_restore_full)

    rc = verify_dataset.main(['--dataset', str(tmp_path), '--replay-count', '2'])
    assert rc == 0

    assert len(restored_pre) == 1
    pre_task, pre_state, pre_steps, pre_attached, pre_q, pre_obj, pre_sz, pre_rz = restored_pre[0]
    assert RESOLVED_OBJECT_KEY in pre_task
    assert pre_steps == 12
    assert pre_attached is False
    np.testing.assert_allclose(pre_q, pre_state['q'])
    np.testing.assert_allclose(pre_obj, pre_state['object_pos'])
    assert pre_sz == pytest.approx(0.02)
    assert pre_rz == pytest.approx(0.02)

    assert len(restored_post) == 1
    (post_task, post_state, post_steps, post_attached,
     post_q, post_obj, post_off, post_sz, post_rz) = restored_post[0]
    assert RESOLVED_OBJECT_KEY in post_task
    assert post_steps == 34
    assert post_attached is True
    np.testing.assert_allclose(post_q, post_state['q'])
    np.testing.assert_allclose(post_obj, post_state['object_pos'])
    np.testing.assert_allclose(post_off, post_state['grasp_offset'])
    assert post_sz == pytest.approx(0.02)
    assert post_rz == pytest.approx(0.02)

    saved = json.loads((tmp_path / 'verification.json').read_text(encoding='utf-8'))
    assert saved['replay_all_success'] is True
    assert [r['replay_from_handover'] for r in saved['replay']] == [True, True]
    assert all(r['final_object_pos_error_m'] < 1e-6 for r in saved['replay'])
    assert 'object_definition' in saved
    assert 'object_definition_repo_commit' in saved


@pytest.mark.parametrize('override', [
    {'block_pos': [0.2, 0.0, 0.09]},
    {'type_id': 'block_cube_40'},
    {
        'type_id': 'block_cube_40',
        'schema_version': 1,
        'definition_version': 1,
        'normalized_text_sha256': '0' * 64,
    },
    {'start_surface_id': 'unknown_surface'},
    {'release_surface_id': 'unknown_surface'},
    {'start_rest_center_height_m': 0.05},
    {'release_rest_center_height_m': 0.05},
    {'zone_center_m': [0.22, -0.05, 0.09]},
])
def test_verify_dataset_fails_before_replay_on_invalid_row(
        sample_block_pos, tmp_path, monkeypatch, override):
    ep0 = _record_normal_episode(_task(sample_block_pos, 'red'))
    obs1, act1, entry1 = _record_normal_episode(_task(sample_block_pos, 'blue'))
    bad_entry = {**entry1, **override}
    _install_fake_dataset(monkeypatch, tmp_path, [ep0, (obs1, act1, bad_entry)])

    replay_started = []

    def forbid_reset(self, task):
        replay_started.append(task)
        raise AssertionError('検証失敗時に再生を開始してはいけません')

    monkeypatch.setattr(PickPlaceEnv, 'reset', forbid_reset)

    with pytest.raises(ObjectDefinitionError):
        verify_dataset.main(['--dataset', str(tmp_path), '--replay-count', '2'])
    assert replay_started == []
    assert not (tmp_path / 'verification.json').exists()


def test_verify_dataset_preserves_explicit_reference_and_surface_fields(
        sample_block_pos, tmp_path, monkeypatch):
    ctx = load_generation_context()
    obs, actions, entry = _record_normal_episode(
        _task(sample_block_pos, 'red', zone_color='blue', template_id='base'))
    explicit_fields = {
        'type_id': ctx.legacy_reference['type_id'],
        'schema_version': ctx.legacy_reference['schema_version'],
        'definition_version': ctx.legacy_reference['definition_version'],
        'normalized_text_sha256': ctx.legacy_reference['normalized_text_sha256'],
        'start_surface_id': 'reference_desk',
        'release_surface_id': 'reference_desk',
        'start_rest_center_height_m': 0.02,
        'release_rest_center_height_m': 0.02,
        'zone_center_m': ZONES['blue'].tolist(),
    }
    entry.update(explicit_fields)
    entry['source'] = 'test_explicit'
    summary_path, summary_before = _install_fake_dataset(
        monkeypatch, tmp_path, [(obs, actions, entry)])

    captured_rows = []
    orig_resolve = verify_dataset.resolve_generated_tasks

    def spy_resolve(rows, context):
        captured_rows.extend(rows)
        return orig_resolve(rows, context)

    monkeypatch.setattr(verify_dataset, 'resolve_generated_tasks', spy_resolve)

    rc = verify_dataset.main(['--dataset', str(tmp_path), '--replay-count', '1'])
    assert rc == 0
    assert len(captured_rows) == 1
    row = captured_rows[0]
    for key, expected in explicit_fields.items():
        assert row[key] == expected
    assert row['zone_color'] == 'blue'
    assert row['template_id'] == 'base'
    assert 'source' not in row
    assert 'steps' not in row
    assert 'object_pos' not in row

    saved = json.loads((tmp_path / 'verification.json').read_text(encoding='utf-8'))
    assert saved['replay_all_success'] is True
    assert saved['object_definition'] == ctx.provenance['object_definition']
    assert saved['object_definition_repo_commit'] == (
        ctx.provenance['object_definition_repo_commit'])
    assert summary_path.read_text(encoding='utf-8') == summary_before


def test_verify_dataset_replay_indices_resolves_only_selected_episodes(
        sample_block_pos, tmp_path, monkeypatch):
    obs0, act0, entry0 = _record_normal_episode(_task(sample_block_pos, 'red'))
    entry0['block_pos'] = [0.2, 0.0, 0.99]  # 非対象エピソード
    ep1 = _record_normal_episode(_task(sample_block_pos, 'green'))
    _install_fake_dataset(monkeypatch, tmp_path, [(obs0, act0, entry0), ep1])

    rc = verify_dataset.main(['--dataset', str(tmp_path), '--replay-indices', '1'])
    assert rc == 0
    saved = json.loads((tmp_path / 'verification.json').read_text(encoding='utf-8'))
    assert [r['episode'] for r in saved['replay']] == [1]
    assert saved['replay_all_success'] is True


def test_verify_dataset_render_check_uses_replay_states(
        sample_block_pos, tmp_path, monkeypatch):
    ep0 = _record_normal_episode(_task(sample_block_pos, 'red'))
    _install_fake_dataset(monkeypatch, tmp_path, [ep0])
    provenance = load_generation_context().provenance
    frames = []

    class FakeRenderer:
        object_definition = types.SimpleNamespace(provenance=provenance)

        def __enter__(self):
            return self

        def __exit__(self, *exc):
            pass

        def render(self, frame):
            frames.append(frame)
            return np.full((4, 4, 3), len(frames), dtype=np.uint8)

        def scene_settings(self):
            return {'object_definition': provenance['object_definition'],
                    'target_size_m': [0.02, 0.02, 0.02]}

    monkeypatch.setattr(verify_dataset, 'EpisodeRenderer', FakeRenderer)
    rc = verify_dataset.main([
        '--dataset', str(tmp_path), '--replay-count', '1', '--render-check'])
    assert rc == 0
    assert [frame.index for frame in frames] == [0, ep0[2]['steps']]
    saved = json.loads((tmp_path / 'verification.json').read_text(encoding='utf-8'))
    check = saved['render_check']
    assert check['scene_settings']['target_size_m'] == [0.02, 0.02, 0.02]
    assert check['episodes'][0]['episode'] == 0
    assert check['episodes'][0]['initial']['steps'] == 0
    assert check['episodes'][0]['final']['steps'] == ep0[2]['steps']
    assert check['episodes'][0]['initial']['image_shape'] == [4, 4, 3]
    assert (check['episodes'][0]['initial']['image_sha256']
            != check['episodes'][0]['final']['image_sha256'])
    assert saved['replay_all_success'] is True
