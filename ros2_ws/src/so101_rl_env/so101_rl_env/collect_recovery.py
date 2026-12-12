"""第11ラウンド段階Bのデータ側対処の統合収集（lerobot 専用 venv）。

使い方（ACT の推論が要るため lerobot 専用 venv で実行する）:
  # 収集前の受入確認（データは保存しない）
  PYTHONPATH=ros2_ws/src/so101_rl_env \
    ~/so101_lerobot_venv/bin/python -m so101_rl_env.collect_recovery \
      --acceptance --acceptance-out <受入確認の結果 JSON>

  # 収集
  PYTHONPATH=ros2_ws/src/so101_rl_env \
    ~/so101_lerobot_venv/bin/python -m so101_rl_env.collect_recovery \
      --out ~/so101_il_datasets/pick_place_sim_v8_recovery_staging \
      --base-staging ~/so101_il_datasets/pick_place_sim_v6_staging \
      --merged-out ~/so101_il_datasets/pick_place_sim_v8_staging

設計（事前登録記録（ミラーには含めない） の第11ラウンド段階Bの事前登録
どおり）:

- 凍結した第10ラウンド方策を新しい配置で実行し、採取した開始
  状態から決め打ちの教師（Teacher.takeover、掴んだ後は
  _finish_after_grasp）で完遂させ、成功した軌道だけを記録する。
  方策の実行区間は記録しない。
- 要素は3つ: offset_correction（方策ハーベストによる水平ずれ
  状態からの補正＋層化初期化。層化分の半数には DART 型ノイズを
  実行側だけに加え、記録する行動はノイズなしの教師行動とする）、
  recovery（空振り直後・後退直後からの立て直し）、postgrasp
  （掴み成立直後の状態から教師が完遂）。
- 配置候補は固定評価タスク集と既存の全学習配置（v6
  ステージングの block_pos）と完全一致するものを採用しない。
- 出力は collect_demos.py と同じ中間形式（episodes.npz ＋
  collection_summary.json）。--base-staging と --merged-out を
  両方指定すると、base の後ろに新規エピソードを結合した
  ステージングも書く。
- 教師の行動は、記録形式（float32）と同じ精度に丸めてから
  環境へ渡す（Float32RecordingEnv、collect_corrections と同じ
  手当て）。

torch / lerobot は main() の中で読み込む（モジュールの import
だけでは引かない）。
"""

import argparse
import json
import os

import numpy as np

from .act_common import judge_rollout_for_task
from .collect_corrections import (Float32RecordingEnv,
                                  classify_takeover_failure,
                                  restore_env, state_of, write_staging)
from .env import JOINT_NAMES
from .object_definition_client import (load_generation_context,
                                       load_resolved_tasks,
                                       resolve_generated_tasks)
from .pickplace import (PickPlaceEnv, color_fields, generate_tasks,
                        task_zone_center, tasks_to_jsonable)
from .teacher import Teacher

N_ACTION_STEPS = 50          # 事前登録の実行条件（チャンクの実行長）
# offset_correction（方策ハーベスト）の採取帯
OFFSET_H_MIN_M = 0.03
OFFSET_H_MAX_M = 0.055
OFFSET_DIST_MAX_M = 0.08
OFFSET_PER_TASK = 2
# 層化初期化の格子
STRAT_RADII_M = (0.03, 0.045, 0.06)
STRAT_AZIMUTHS = 8
STRAT_DZS_M = (0.0, 0.02, 0.04)
STRAT_PER_TASK = 2
STRAT_BUDGET = 600
STRAT_TOL_M = 0.01
# recovery（後退）の検出
RETREAT_MIN_DIST_M = 0.05
RETREAT_DIST_M = 0.08
# DART 型ノイズ（アーム次元のみ）
DART_RHO = 0.9
DART_SIGMA_RAD = 0.01
# 要素ごとの目標件数（成功記録）と上限
TARGETS = {'offset_correction': 300, 'recovery': 200, 'postgrasp': 150}
MAX_TASKS = 1500
MAX_SEEDS = 6
FIRST_SEED = 20261213
_GRIPPER_IDX = JOINT_NAMES.index('gripper')
_ARM_DIMS = [i for i in range(len(JOINT_NAMES)) if i != _GRIPPER_IDX]


# -- 状態の控えと復元 --------------------------------------------------------

def full_state_of(env):
    """掴んだ後の状態を含む、環境の全属性の控え。"""
    return {'q': np.array(env.q, dtype=float),
            'object_pos': np.array(env.object_pos, dtype=float),
            'steps': int(env.steps),
            'attached': bool(env.attached),
            'grasp_offset': np.array(env.grasp_offset, dtype=float),
            'lift_streak': int(env.lift_streak),
            'lift_achieved': bool(env.lift_achieved),
            'released': bool(env.released)}


def restore_full_env(env, task, state):
    """full_state_of の控えを env に復元する（掴んだ後も含む）。"""
    env.reset(task)
    env.q = np.array(state['q'], dtype=float)
    env.object_pos = np.array(state['object_pos'], dtype=float)
    env.steps = int(state['steps'])
    env.attached = bool(state['attached'])
    env.grasp_offset = np.array(state['grasp_offset'], dtype=float)
    env.lift_streak = int(state['lift_streak'])
    env.lift_achieved = bool(state['lift_achieved'])
    env.released = bool(state['released'])
    return env


def env_attrs(env):
    """復元の完全性の確認に使う属性の控え（full_state_of と同じ）。"""
    return full_state_of(env)


def attrs_differ(a, b):
    """2つの控えで完全一致しないキーの列。"""
    return [k for k in a if not np.array_equal(a[k], b[k])]


# -- DART 型ノイズ ------------------------------------------------------------

class NoiseEnv:
    """実行する行動のアーム次元へ AR(1) ノイズを加える包み。

    記録は外側の RecordingEnv が担うため、記録される行動は
    ノイズなしの教師行動になる（DART）。属性の読み書きは
    内側の環境へ委譲する。
    """

    def __init__(self, env, rng, sigma=DART_SIGMA_RAD, rho=DART_RHO):
        object.__setattr__(self, '_env', env)
        object.__setattr__(self, '_rng', rng)
        object.__setattr__(self, '_sigma', float(sigma))
        object.__setattr__(self, '_rho', float(rho))
        object.__setattr__(self, '_noise', np.zeros(len(_ARM_DIMS)))

    def __getattr__(self, name):
        return getattr(object.__getattribute__(self, '_env'), name)

    def __setattr__(self, name, value):
        if name.startswith('_'):
            object.__setattr__(self, name, value)
        else:
            setattr(object.__getattribute__(self, '_env'), name, value)

    def step(self, action):
        action = np.asarray(action, dtype=float).copy()
        rho = object.__getattribute__(self, '_rho')
        sigma = object.__getattribute__(self, '_sigma')
        rng = object.__getattribute__(self, '_rng')
        noise = (rho * object.__getattribute__(self, '_noise')
                 + np.sqrt(1.0 - rho ** 2) * sigma
                 * rng.standard_normal(len(_ARM_DIMS)))
        object.__setattr__(self, '_noise', noise)
        action[_ARM_DIMS] += noise
        return object.__getattribute__(self, '_env').step(action)


# -- 教師による記録 ------------------------------------------------------------

def record_takeover(task, state, urdf_path=None, dart_rng=None):
    """起点状態から教師に引き継ぎ、(記録用 env, 結果) を返す。"""
    base = PickPlaceEnv(urdf_path)
    inner = NoiseEnv(base, dart_rng) if dart_rng is not None else base
    env = Float32RecordingEnv(inner)
    env.reset(task)
    restore_env(base, task, state)
    env._obs = base._obs()
    result = Teacher(rl_model=None).takeover(env, task)
    return env, result


def record_postgrasp(task, state, urdf_path=None):
    """掴み成立直後の状態から教師の掴んだ後手順で完遂させる。"""
    base = PickPlaceEnv(urdf_path)
    env = Float32RecordingEnv(base)
    env.reset(task)
    restore_full_env(base, task, state)
    env._obs = base._obs()
    block = np.array(task['block_pos'], dtype=float)
    result = Teacher(rl_model=None)._finish_after_grasp(
        env, task, block, task_zone_center(task))
    return env, result


# -- 層化初期化 -----------------------------------------------------------------

def stratified_combos():
    """層化初期化の組み合わせ列（半径 × 方位 × dz、決定的な順序）。"""
    combos = []
    for radius in STRAT_RADII_M:
        for k in range(STRAT_AZIMUTHS):
            for dz in STRAT_DZS_M:
                combos.append((radius, 2.0 * np.pi * k / STRAT_AZIMUTHS,
                               dz))
    return combos


def make_stratified_state(task, combo, urdf_path=None):
    """対象物中心＋オフセットへ手先を寄せた開始状態を作る。

    作れなければ None。開始状態のステップは 0 とする（その状態が
    エピソードの開始であるため）。
    """
    radius, azimuth, dz = combo
    block = np.array(task['block_pos'], dtype=float)
    target = block + np.array([radius * np.cos(azimuth),
                               radius * np.sin(azimuth), dz])
    env = PickPlaceEnv(urdf_path)
    env.reset(task)
    if not Teacher(rl_model=None)._move_jt(env, target, STRAT_BUDGET,
                                           STRAT_TOL_M):
        return None
    state = state_of(env)
    state['steps'] = 0
    return state


# -- 方策ロールアウトと採取 ------------------------------------------------------

def rollout_harvest(env, task, select_action):
    """方策を1タスク実行し、採取候補を集める（記録はしない）。

    戻り値は offset_states（チャンク開始状態の列、最大
    OFFSET_PER_TASK 件）、recovery（(種別, 状態) または None）、
    postgrasp_state（掴み成立直後の全状態または None）、
    policy_success（参考: 方策単独で成功したか）。
    """
    env.reset(task)
    block = np.array(task['block_pos'], dtype=float)
    offset_states = []
    recovery = None
    postgrasp_state = None
    min_dist = float('inf')
    ever_attached = False
    step = 0
    while True:
        if (step % N_ACTION_STEPS == 0
                and len(offset_states) < OFFSET_PER_TASK):
            tcp = env.tcp()
            horiz = float(np.hypot(tcp[0] - env.object_pos[0],
                                   tcp[1] - env.object_pos[1]))
            dist = float(np.linalg.norm(tcp - env.object_pos))
            if (not env.attached
                    and np.array_equal(env.object_pos, block)
                    and OFFSET_H_MIN_M <= horiz <= OFFSET_H_MAX_M
                    and dist <= OFFSET_DIST_MAX_M):
                offset_states.append(state_of(env))
        action = select_action(env)
        _, terminated, truncated, info = env.step(action)
        step += 1
        ever_attached = ever_attached or bool(info['attached'])
        dist_now = float(np.linalg.norm(env.tcp() - env.object_pos))
        min_dist = min(min_dist, dist_now)
        if info['grasp_event'] and not info['attached']:
            if recovery is None:
                recovery = ('empty_close', state_of(env))
        elif info['attached'] and postgrasp_state is None:
            postgrasp_state = full_state_of(env)
        if (recovery is None and not env.attached
                and min_dist <= RETREAT_MIN_DIST_M
                and dist_now > RETREAT_DIST_M):
            recovery = ('retreat', state_of(env))
        if terminated or truncated:
            break
    judged = judge_rollout_for_task(env, task, ever_attached)
    return {'offset_states': offset_states,
            'recovery': recovery,
            'postgrasp_state': postgrasp_state,
            'policy_success': bool(judged['success'])}


# -- 受入確認 ---------------------------------------------------------------------

def acceptance_rollout(env, task, select_action, checks, urdf_path=None):
    """受入確認用のロールアウト（復元チェックを途中で挟む）。

    checks は {'pregrasp': bool, 'postgrasp': bool} で、未実施の
    チェックがあれば最初の機会に fork して同一行動で 100
    ステップ比較する。戻り値は judge_rollout_for_task の結果。
    """
    env.reset(task)
    forks = []  # (種別, 復元した環境, 残りステップ)
    ever_attached = False
    step = 0
    while True:
        if checks.get('pregrasp') is True and step % N_ACTION_STEPS == 0 \
                and not env.attached and not forks:
            fork = PickPlaceEnv(urdf_path)
            restore_env(fork, task, state_of(env))
            forks.append(('pregrasp', fork, 100))
            checks['pregrasp'] = 'started'
        action = select_action(env)
        _, terminated, truncated, info = env.step(action)
        step += 1
        ever_attached = ever_attached or bool(info['attached'])
        remaining = []
        for kind, fork, left in forks:
            fork.step(action)
            differ = attrs_differ(env_attrs(env), env_attrs(fork))
            if differ:
                checks[kind] = {'pass': False, 'differing': differ,
                                'at_step': step}
            elif left - 1 <= 0 or terminated or truncated:
                checks[kind] = {'pass': True, 'steps_compared': 101 - left}
            else:
                remaining.append((kind, fork, left - 1))
        forks = remaining
        # 掴んだ後の fork はステップ後の状態から作るため、この
        # イテレーションでは進めない（次から同一行動で進める）。
        if checks.get('postgrasp') is True and info['attached'] \
                and not forks:
            fork = PickPlaceEnv(urdf_path)
            restore_full_env(fork, task, full_state_of(env))
            forks.append(('postgrasp', fork, 100))
            checks['postgrasp'] = 'started'
        if terminated or truncated:
            break
    for kind, fork, left in forks:
        compared = 100 - left
        if compared > 0:
            checks[kind] = {'pass': True, 'steps_compared': compared}
        else:
            checks[kind] = True  # 比較できなかったので次のタスクで再試行
    return judge_rollout_for_task(env, task, ever_attached)


def run_acceptance(env, tasks, select_action, reference, urdf_path=None,
                   reset_hook=None):
    """受入確認: 固定評価の再現と状態復元の完全性。"""
    checks = {'pregrasp': True, 'postgrasp': True}
    results = []
    for task in tasks:
        if reset_hook is not None:
            reset_hook()
        results.append(acceptance_rollout(env, task, select_action,
                                          checks, urdf_path))
    ref = {r['index']: r for r in reference['results']}
    matched = sum(
        1 for i, r in enumerate(results)
        if r['success'] == ref[i]['success']
        and r['failure_stage'] == ref[i]['failure_stage'])
    successes = sum(1 for r in results if r['success'])
    restore = {}
    for kind in ('pregrasp', 'postgrasp'):
        value = checks[kind]
        restore[kind] = value if isinstance(value, dict) else {
            'pass': False, 'differing': ['not_checked']}
    passed = (successes == reference['summary']['successes']
              and matched == len(tasks)
              and all(restore[k]['pass'] for k in restore))
    return {'fixed_eval': {'successes': successes,
                           'expected_successes':
                               reference['summary']['successes'],
                           'per_task_match': matched,
                           'total': len(tasks)},
            'restore': restore,
            'pass': bool(passed)}


# -- 集計とステージング -------------------------------------------------------------

def new_summary():
    return {'tasks_tried': 0,
            'recorded': {k: 0 for k in TARGETS},
            'recorded_frames': {k: 0 for k in TARGETS},
            'teacher_failures': {k: {} for k in TARGETS},
            'stratified_failed_to_make': 0,
            'candidate_seeds_used': [],
            'policy_successes': 0}


def add_failure(summary, element, kind):
    failures = summary['teacher_failures'][element]
    failures[kind] = failures.get(kind, 0) + 1


def episode_entry(task, element, subtype, result, frames, extra):
    entry = {**color_fields(task),
             'block_pos': [float(v) for v in task['block_pos']],
             'steps': len(frames),
             'env_steps': result['steps'],
             'object_pos': result['object_pos'],
             'placed_distance_m': result['placed_distance_m'],
             'approach_plan': None,
             'source': element,
             'subtype': subtype}
    entry.update(extra)
    return entry


def merge_staging(base_dir, arrays, sidecar, merged_out):
    """base の後ろに新規エピソードを足したステージングを書く。"""
    with open(os.path.join(base_dir, 'collection_summary.json')) as f:
        base = json.load(f)
    n_base = len(base['episodes'])
    merged = {}
    with np.load(os.path.join(base_dir, 'episodes.npz')) as data:
        for i in range(n_base):
            for key in ('obs', 'act'):
                merged[f'ep{i}_{key}'] = data[f'ep{i}_{key}']
    n_new = len(sidecar['episodes'])
    for i in range(n_new):
        for key in ('obs', 'act'):
            merged[f'ep{n_base + i}_{key}'] = arrays[f'ep{i}_{key}']

    summary = dict(base['summary'])
    if 'composition' in summary:
        summary['base_composition'] = summary['composition']
    summary['successes_recorded'] = n_base + n_new
    summary['composition'] = {'base_episodes': n_base,
                              'added_episodes': n_new,
                              'added_generation': sidecar['summary']}
    write_staging(merged_out, merged,
                  {'summary': summary,
                   'episodes': base['episodes'] + sidecar['episodes']})


def record_episode(arrays, entries, summary, task, element, subtype,
                   rec_env, result, extra):
    """成功した記録をステージング用に積む。"""
    frames = list(rec_env.frames)
    i = len(entries)
    arrays[f'ep{i}_obs'] = np.stack(
        [o for o, _ in frames]).astype(np.float32)
    arrays[f'ep{i}_act'] = np.stack(
        [a for _, a in frames]).astype(np.float32)
    entries.append(episode_entry(task, element, subtype, result,
                                 frames, extra))
    summary['recorded'][element] += 1
    summary['recorded_frames'][element] += len(frames)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--checkpoint',
                        default=os.path.expanduser(
                            '~/so101_il_runs/act_pickplace_v10_readiness/'
                            'checkpoints_cpu/step-078000'),
                        help='実行する ACT 方策のチェックポイント'
                             '（第10ラウンド最終、device=cpu のコピー）')
    parser.add_argument('--dataset-root',
                        default=os.path.expanduser(
                            '~/so101_il_datasets/pick_place_sim_v7'),
                        help='正規化の統計を取るデータセット')
    parser.add_argument('--dataset-repo-id', default='pick_place_sim_v7')
    parser.add_argument('--eval-tasks',
                        default=os.path.expanduser(
                            '~/so101_il_datasets/'
                            'eval_tasks_seed20261128.json'),
                        help='排除照合と受入確認に使う固定評価タスク集')
    parser.add_argument('--reference-eval',
                        default=os.path.expanduser(
                            '~/so101_il_runs/act_pickplace_v10/'
                            'eval_final.json'),
                        help='受入確認の照合先（第10ラウンド固定評価）')
    parser.add_argument('--base-staging',
                        default=os.path.expanduser(
                            '~/so101_il_datasets/pick_place_sim_v6_staging'),
                        help='既存の全学習配置の排除と結合に使う'
                             'ステージング')
    parser.add_argument('--out',
                        default=os.path.expanduser(
                            '~/so101_il_datasets/'
                            'pick_place_sim_v8_recovery_staging'),
                        help='新規分のステージング先')
    parser.add_argument('--merged-out',
                        default=os.path.expanduser(
                            '~/so101_il_datasets/pick_place_sim_v8_staging'),
                        help='結合したステージングの出力先')
    parser.add_argument('--acceptance', action='store_true',
                        help='受入確認だけを行い、収集しない')
    parser.add_argument('--acceptance-out', default=None,
                        help='受入確認の結果 JSON の出力先')
    parser.add_argument('--seed-start', type=int, default=FIRST_SEED)
    parser.add_argument('--urdf', default=None)
    args = parser.parse_args(argv)

    import torch
    from lerobot.datasets.lerobot_dataset import LeRobotDataset
    from lerobot.policies.act.modeling_act import ACTPolicy
    from lerobot.policies.act.processor_act import \
        make_act_pre_post_processors

    from .act_common import (include_relative_from_shape,
                             policy_observation, renamed_stats)

    eval_tasks, _ = load_resolved_tasks(task_path=args.eval_tasks)
    excluded = {tuple(np.round(t['block_pos'], 9)) for t in eval_tasks}
    with open(os.path.join(args.base_staging,
                           'collection_summary.json')) as f:
        base_sidecar = json.load(f)
    for ep in base_sidecar['episodes']:
        excluded.add(tuple(np.round(ep['block_pos'], 9)))

    base_ds = LeRobotDataset(args.dataset_repo_id, root=args.dataset_root)
    stats = renamed_stats(base_ds)
    policy = ACTPolicy.from_pretrained(args.checkpoint)
    policy.config.n_action_steps = N_ACTION_STEPS
    policy.eval()
    include_relative = include_relative_from_shape(
        policy.config.input_features['observation.environment_state']
        .shape)
    preprocessor, postprocessor = make_act_pre_post_processors(
        policy.config, dataset_stats=stats)

    def select_action(env):
        obs = policy_observation(env, include_relative=include_relative)
        batch = {k: torch.from_numpy(v).unsqueeze(0)
                 for k, v in obs.items()}
        action = postprocessor(policy.select_action(preprocessor(batch)))
        return action.squeeze(0).cpu().numpy().astype(float)

    env = PickPlaceEnv(args.urdf)

    if args.acceptance:
        with open(args.reference_eval) as f:
            reference = json.load(f)
        result = run_acceptance(env, eval_tasks, select_action,
                                reference, args.urdf,
                                reset_hook=policy.reset)
        print(json.dumps(result, indent=2, ensure_ascii=False))
        if args.acceptance_out:
            with open(args.acceptance_out, 'w') as f:
                json.dump(result, f, indent=2, ensure_ascii=False)
        return 0 if result['pass'] else 1

    arrays = {}
    entries = []
    summary = new_summary()
    used_positions = set()
    combos = stratified_combos()
    combo_cursor = 0
    stratified_trials = 0
    dart_rng = np.random.default_rng(20261213)
    gen_ctx = load_generation_context()
    seed = args.seed_start
    pool = []
    pool_pos = 0

    def next_task():
        nonlocal seed, pool, pool_pos
        while True:
            while pool_pos < len(pool):
                task = pool[pool_pos]
                pool_pos += 1
                key = tuple(np.round(task['block_pos'], 9))
                if key in excluded or key in used_positions:
                    continue
                used_positions.add(key)
                return task
            if len(summary['candidate_seeds_used']) >= MAX_SEEDS:
                return None
            raw_pool, _ = generate_tasks(
                env.chain, seed=seed, count=400,
                start_rest_z=gen_ctx.start_rest_center_height_m)
            pool = resolve_generated_tasks(
                tasks_to_jsonable(raw_pool), gen_ctx)
            summary['candidate_seeds_used'].append(seed)
            seed += 1
            pool_pos = 0

    while summary['tasks_tried'] < MAX_TASKS:
        if all(summary['recorded'][k] >= TARGETS[k] for k in TARGETS):
            break
        task = next_task()
        if task is None:
            break
        summary['tasks_tried'] += 1
        policy.reset()
        harvest = rollout_harvest(env, task, select_action)
        summary['policy_successes'] += int(harvest['policy_success'])

        # offset_correction: 方策ハーベスト分
        for state in harvest['offset_states']:
            if summary['recorded']['offset_correction'] \
                    >= TARGETS['offset_correction']:
                break
            rec_env, result = record_takeover(task, state, args.urdf)
            if result['success']:
                record_episode(
                    arrays, entries, summary, task, 'offset_correction',
                    'harvest', rec_env, result,
                    {'handover': {
                        'q': [float(v) for v in state['q']],
                        'object_pos': [float(v)
                                       for v in state['object_pos']],
                        'env_step': state['steps']},
                     'dart': False})
            else:
                grasped = any(o[-1] > 0.5 for o, _ in rec_env.frames)
                add_failure(summary, 'offset_correction',
                            classify_takeover_failure(
                                result['reached_tol'], grasped))
        # offset_correction: 層化初期化分
        for _ in range(STRAT_PER_TASK):
            if summary['recorded']['offset_correction'] \
                    >= TARGETS['offset_correction']:
                break
            combo = combos[combo_cursor % len(combos)]
            combo_cursor += 1
            state = make_stratified_state(task, combo, args.urdf)
            if state is None:
                summary['stratified_failed_to_make'] += 1
                continue
            dart = (stratified_trials % 2 == 1)
            stratified_trials += 1
            rec_env, result = record_takeover(
                task, state, args.urdf,
                dart_rng=dart_rng if dart else None)
            radius, azimuth, dz = combo
            extra = {'start_offset': [
                float(radius * np.cos(azimuth)),
                float(radius * np.sin(azimuth)), float(dz)],
                'handover': {
                    'q': [float(v) for v in state['q']],
                    'object_pos': [float(v)
                                   for v in state['object_pos']],
                    'env_step': state['steps']},
                'dart': dart}
            if result['success']:
                record_episode(arrays, entries, summary, task,
                               'offset_correction', 'stratified',
                               rec_env, result, extra)
            else:
                grasped = any(o[-1] > 0.5 for o, _ in rec_env.frames)
                add_failure(summary, 'offset_correction',
                            classify_takeover_failure(
                                result['reached_tol'], grasped))
        # recovery
        if harvest['recovery'] is not None and \
                summary['recorded']['recovery'] < TARGETS['recovery']:
            kind, state = harvest['recovery']
            rec_env, result = record_takeover(task, state, args.urdf)
            if result['success']:
                record_episode(
                    arrays, entries, summary, task, 'recovery', kind,
                    rec_env, result,
                    {'handover': {
                        'q': [float(v) for v in state['q']],
                        'object_pos': [float(v)
                                       for v in state['object_pos']],
                        'env_step': state['steps']},
                     'dart': False})
            else:
                grasped = any(o[-1] > 0.5 for o, _ in rec_env.frames)
                add_failure(summary, 'recovery',
                            classify_takeover_failure(
                                result['reached_tol'], grasped))
        # postgrasp
        if harvest['postgrasp_state'] is not None and \
                summary['recorded']['postgrasp'] < TARGETS['postgrasp']:
            state = harvest['postgrasp_state']
            rec_env, result = record_postgrasp(task, state, args.urdf)
            if result['success']:
                record_episode(
                    arrays, entries, summary, task, 'postgrasp',
                    'grasp_point', rec_env, result,
                    {'handover': {
                        'q': [float(v) for v in state['q']],
                        'object_pos': [float(v)
                                       for v in state['object_pos']],
                        'env_step': state['steps'],
                        'grasp_offset': [float(v)
                                         for v in state['grasp_offset']]},
                     'dart': False})
            else:
                add_failure(summary, 'postgrasp',
                            result['failure_stage'] or 'unknown')
        if summary['tasks_tried'] % 20 == 0:
            print(f"tried={summary['tasks_tried']} "
                  f"recorded={summary['recorded']}", flush=True)

    print(json.dumps(summary, indent=2, ensure_ascii=False))
    sidecar = {'summary': summary, 'episodes': entries}
    write_staging(args.out, arrays, sidecar)
    print(f'staged {len(entries)} episodes to {args.out}')
    if args.base_staging is not None and args.merged_out is not None:
        merge_staging(args.base_staging, arrays, sidecar,
                      args.merged_out)
        print(f'merged staging written to {args.merged_out}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
