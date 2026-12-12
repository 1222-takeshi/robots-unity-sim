"""評価・検証・変換の入口が指定置き場（zone_color）を扱うことのテスト。"""

import json
from pathlib import Path
import sys
import types

import numpy as np
import pytest

from so101_rl_env import (collect_recovery, eval_handover, eval_teacher,
                          eval_vla, verify_dataset, write_lerobot)
from so101_rl_env.act_common import (judge_rollout, judge_rollout_for_task,
                                     judge_rollout_zone)
from so101_rl_env.collect_corrections import state_of
from so101_rl_env.collect_demos import RecordingEnv, split_obs, task_text
from so101_rl_env.collect_recovery import full_state_of
from so101_rl_env.eval_records import verify_row_output
from so101_rl_env.object_definition_client import REPO_ENV_VAR
from so101_rl_env.pickplace import (ZONES, PickPlaceEnv, color_fields,
                                    generate_tasks, tasks_to_jsonable)
from so101_rl_env.task_templates import instruction_text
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
def block_pos():
    return generate_tasks(PickPlaceEnv().chain, seed=7, count=1)[0][0][
        'block_pos']


def _task(block_pos, color='red', zone_color=None):
    task = {'block_pos': np.array(block_pos), 'color': color}
    if zone_color is not None:
        task['zone_color'] = zone_color
    return task


def _placed_env(zone):
    env = PickPlaceEnv()
    env.object_pos = np.array(ZONES[zone])
    env.released = env.lift_achieved = True
    env.steps = 100
    return env


@pytest.mark.parametrize('zone_color', [None, 'red'])
@pytest.mark.parametrize('placed', ['red', 'blue'])
def test_judge_for_same_color_task_matches_existing_judge(
        block_pos, zone_color, placed):
    task = _task(block_pos, 'red', zone_color)
    env = _placed_env(placed)
    # 従来判定は時間超過を見ないため、超過させて取り違えを検出する。
    env.steps = 10_000
    assert judge_rollout_for_task(env, task, True) == judge_rollout(
        env, task, True)


@pytest.mark.parametrize('placed', ['red', 'blue'])
def test_judge_for_other_zone_task_uses_zone_judge(block_pos, placed):
    task = _task(block_pos, 'red', 'blue')
    env = _placed_env(placed)
    result = judge_rollout_for_task(env, task, True)
    assert result == judge_rollout_zone(env, task, True)
    assert result['success'] == (placed == 'blue')


def test_color_fields_adds_zone_color_only_when_present(block_pos):
    assert color_fields(_task(block_pos)) == {'color': 'red'}
    assert color_fields(_task(block_pos, 'red', 'blue')) == {
        'color': 'red', 'zone_color': 'blue'}


def test_recorded_fields_match_registered_rows(block_pos):
    task = _task(block_pos, 'red', 'blue')
    row = tasks_to_jsonable([task])[0]
    result = {'index': 0, **color_fields(task),
              'block_pos': row['block_pos'], 'success': True}
    assert verify_row_output([result], expected_count=1,
                             registered_rows=[row])['ok']


# -- eval_teacher -------------------------------------------------------------

def test_summarize_by_combo():
    rows = [('red', 'red', None), ('red', 'blue', None),
            ('red', 'blue', 'color'), ('red', 'blue', 'color'),
            ('red', 'blue', 'grasp')]
    combos = eval_teacher.summarize_by_combo([
        {'color': c, 'zone_color': z, 'success': stage is None,
         'failure_stage': stage} for c, z, stage in rows])
    assert list(combos) == ['red->red', 'red->blue']
    assert combos['red->blue'] == {
        'color': 'red', 'zone_color': 'blue', 'episodes': 4,
        'successes': 1, 'success_rate': 0.25,
        'failure_breakdown': {'color': 2, 'grasp': 1}}
    assert combos['red->red']['success_rate'] == 1.0
    assert combos['red->red']['failure_breakdown'] == {}


def test_eval_teacher_measures_tasks_from_file(block_pos, tmp_path):
    path = tmp_path / 'tasks.json'
    out = tmp_path / 'out.json'
    path.write_text(json.dumps({'tasks': tasks_to_jsonable(
        [_task(block_pos, 'red', 'blue'), _task(block_pos, 'green')])}))
    assert eval_teacher.main(['--tasks', str(path), '--out', str(out)]) == 0
    data = json.loads(out.read_text())
    assert data['summary']['tasks_source'] == 'file'
    assert data['summary']['episodes'] == 2
    assert list(data['summary']['by_combo']) == [
        'red->blue', 'green->green']
    assert [r['zone_color'] for r in data['results']] == ['blue', 'green']
    np.testing.assert_allclose(
        data['results'][0]['object_pos'][:2], ZONES['blue'][:2], atol=0.05)


# -- verify_dataset -----------------------------------------------------------

def _demonstration(task):
    env = RecordingEnv(PickPlaceEnv())
    result = Teacher().run(env, task)
    assert result['success']
    obs = np.stack([o for o, _ in env.frames]).astype(np.float32)
    actions = np.stack([a for _, a in env.frames]).astype(np.float32)
    entry = {**color_fields(task),
             'block_pos': [float(v) for v in task['block_pos']],
             'steps': len(actions), 'object_pos': result['object_pos']}
    return obs, actions, entry


def _fake_lerobot(monkeypatch, dataset_class):
    name = 'lerobot.datasets.lerobot_dataset'
    for parent in ('lerobot', 'lerobot.datasets'):
        monkeypatch.setitem(sys.modules, parent, types.ModuleType(parent))
    module = types.ModuleType(name)
    module.LeRobotDataset = dataset_class
    monkeypatch.setitem(sys.modules, name, module)


def _run_verify(monkeypatch, root, obs, actions, entry):
    split = [split_obs(o) for o in obs]

    class Dataset:
        num_episodes = 1
        num_frames = len(actions)
        meta = types.SimpleNamespace(info={'fps': 50, 'features': {
            key: {'shape': (dim,)} for key, dim in (
                ('observation.state', 6),
                ('observation.object_state', 7), ('action', 6))}})
        hf_dataset = {
            'episode_index': np.zeros(len(actions), dtype=int),
            'action': actions,
            'observation.state': np.stack([s for s, _ in split])}

        def __init__(self, **kwargs):
            pass

    _fake_lerobot(monkeypatch, Dataset)
    (root / 'collection_summary.json').write_text(
        json.dumps({'episodes': [entry]}))
    code = verify_dataset.main(['--dataset', str(root)])
    return code, json.loads((root / 'verification.json').read_text())


@pytest.mark.parametrize('zone_color', [None, 'blue'])
def test_verify_dataset_replays_with_recorded_zone(
        block_pos, zone_color, tmp_path, monkeypatch):
    obs, actions, entry = _demonstration(
        _task(block_pos, 'red', zone_color))
    code, result = _run_verify(monkeypatch, tmp_path, obs, actions, entry)
    assert code == 0
    replay = result['replay'][0]
    assert replay['success']
    assert replay['placed_distance_m'] <= 0.05
    assert replay.get('zone_color') == zone_color
    assert ('zone_color' in replay) == (zone_color is not None)


def test_verify_dataset_fails_when_placed_in_other_zone(
        block_pos, tmp_path, monkeypatch):
    # 同色の置き場へ運んだ実演を、異色の指定として検証すると不合格。
    obs, actions, entry = _demonstration(_task(block_pos, 'red'))
    entry['zone_color'] = 'blue'
    code, result = _run_verify(monkeypatch, tmp_path, obs, actions, entry)
    assert code == 1
    assert not result['replay'][0]['success']


# -- write_lerobot ------------------------------------------------------------

def test_episode_task_text():
    text = write_lerobot.episode_task_text
    assert text({'color': 'red'}, 0) == task_text('red')
    assert text({'color': 'red', 'zone_color': 'red'}, 0) == task_text('red')
    assert text({'color': 'red', 'zone_color': 'blue',
                 'task': '記録した文'}, 0) == '記録した文'
    assert text({'color': 'red', 'task': '記録した文'}, 0) == '記録した文'
    with pytest.raises(SystemExit, match='エピソード 3'):
        text({'color': 'red', 'zone_color': 'blue'}, 3)


def _write(monkeypatch, tmp_path, episodes):
    created, texts = [], []

    class Dataset:
        num_frames = 0

        @classmethod
        def create(cls, **kwargs):
            created.append(kwargs)
            (tmp_path / 'out').mkdir()
            return cls()

        def add_frame(self, frame):
            texts.append(frame['task'])

        def save_episode(self):
            pass

    _fake_lerobot(monkeypatch, Dataset)
    np.savez(tmp_path / 'episodes.npz', **{
        f'ep{i}_{key}': np.zeros((1, dim), dtype=np.float32)
        for i in range(len(episodes))
        for key, dim in (('obs', 20), ('act', 6))})
    (tmp_path / 'collection_summary.json').write_text(json.dumps(
        {'episodes': [dict(ep, steps=1) for ep in episodes]}))
    argv = ['--staging', str(tmp_path), '--out', str(tmp_path / 'out')]
    return argv, created, texts


def test_write_lerobot_uses_recorded_task(tmp_path, monkeypatch):
    argv, _, texts = _write(monkeypatch, tmp_path, [
        {'color': 'red', 'zone_color': 'blue', 'task': '記録した文'},
        {'color': 'green'}])
    assert write_lerobot.main(argv) == 0
    assert texts == ['記録した文', task_text('green')]


def test_write_lerobot_stops_before_creating_dataset(tmp_path, monkeypatch):
    argv, created, _ = _write(monkeypatch, tmp_path, [
        {'color': 'green'}, {'color': 'red', 'zone_color': 'blue'}])
    with pytest.raises(SystemExit, match='task の記録がありません'):
        write_lerobot.main(argv)
    assert created == []
    assert not (tmp_path / 'out').exists()


# -- eval_vla -----------------------------------------------------------------

def test_eval_vla_instruction(block_pos):
    for zone_color in (None, 'red'):
        task = _task(block_pos, 'red', zone_color)
        assert eval_vla._task_instruction(task) == task_text('red')
    task = _task(block_pos, 'red', 'blue')
    assert eval_vla._task_instruction(task) == instruction_text(task, 'base')
    assert eval_vla._task_instruction(task) == (
        '赤色のブロックを青色の置き場へ運ぶ')


# -- eval_handover / collect_recovery -----------------------------------------

def _grasped_env(task):
    env = PickPlaceEnv()
    env.reset(task)
    teacher = Teacher()
    assert teacher._final_approach(env, task['block_pos'], None)
    teacher._set_gripper(env, 1.0, 100)
    assert env.attached
    return env


@pytest.fixture
def judged_positions(monkeypatch):
    """eval_handover が判定した時点の対象物の (x, y) を控える。"""
    positions = []
    judge = eval_handover.judge_rollout_for_task

    def spy(env, task, ever_attached):
        positions.append(env.object_pos[:2].copy())
        return judge(env, task, ever_attached)

    monkeypatch.setattr(eval_handover, 'judge_rollout_for_task', spy)
    return positions


def test_handover_after_grasp_goes_to_designated_zone(
        block_pos, judged_positions):
    task = _task(block_pos, 'red', 'blue')
    source = _grasped_env(task)
    # 掴んだ時点までの行動列を方策として再生する。
    recorder = RecordingEnv(PickPlaceEnv())
    recorder.reset(task)
    teacher = Teacher()
    teacher._final_approach(recorder, task['block_pos'], None)
    teacher._set_gripper(recorder, 1.0, 100)
    actions = [a for _, a in recorder.frames]
    iterator = iter(actions)
    distance = float(np.linalg.norm(source.tcp() - source.object_pos))
    result = eval_handover._handover(
        task, teacher, lambda env: next(iterator), lambda: None,
        len(actions), (distance, True, source.q[-1]))
    assert result['prefix_match']
    assert result['success']
    np.testing.assert_allclose(
        judged_positions[-1], ZONES['blue'][:2], atol=0.05)


def test_handover_teacher0_succeeds_for_other_zone(
        block_pos, judged_positions):
    task = _task(block_pos, 'red', 'blue')
    result = eval_handover._teacher0(task, PickPlaceEnv(), Teacher())
    assert result['t0']['success']
    np.testing.assert_allclose(
        judged_positions[-1], ZONES['blue'][:2], atol=0.05)


def test_record_postgrasp_goes_to_designated_zone(block_pos):
    task = _task(block_pos, 'red', 'blue')
    state = full_state_of(_grasped_env(task))
    env, result = collect_recovery.record_postgrasp(task, state)
    assert result['success']
    assert env.zone_color == 'blue'
    np.testing.assert_allclose(
        result['object_pos'][:2], ZONES['blue'][:2], atol=0.05)
    entry = collect_recovery.episode_entry(
        task, 'postgrasp', None, result, env.frames, {})
    assert entry['zone_color'] == 'blue'


def test_record_takeover_keeps_designated_zone(block_pos):
    task = _task(block_pos, 'red', 'blue')
    env = PickPlaceEnv()
    env.reset(task)
    recording, result = collect_recovery.record_takeover(task, state_of(env))
    assert result['success']
    assert recording.zone_color == 'blue'
    np.testing.assert_allclose(
        recording.frames[0][0][16:19], ZONES['blue'], atol=1e-6)
    np.testing.assert_allclose(
        result['object_pos'][:2], ZONES['blue'][:2], atol=0.05)
