"""第20ラウンド段階Aの引き継ぎ梯子を固定タスク集で実行する。"""

import argparse
from contextlib import nullcontext
import json
from pathlib import Path

import numpy as np

from .act_common import (GRIPPER_DIM, POLICY_ENV_KEY, GraspElapsedTracker,
                         checkpoint_image_keys, env_mode_from_shape,
                         image_feature_keys, image_stats,
                         judge_rollout_for_task, policy_observation, renamed_stats,
                         task_state_env_stats, task_state_features)
from .env import MAX_STEP_RAD
from .handover import handover_points
from .object_definition_client import load_resolved_tasks
from .pickplace import (GRIPPER_CLOSED_THRESH, GRIPPER_OPEN_Q, MAX_STEPS,
                        PickPlaceEnv, color_fields, task_zone_center)
from .teacher import BUDGETS, Teacher

PREFIX_DIST_TOL_M = 1e-6
LATE_ARRIVAL_STEP = 1000


class TaskStateFeatureRecorder:
    """ロールアウト中のタスク状態特徴を観測ごとに計算して記録する。"""

    def __init__(self, enabled, drop_place=False):
        self.enabled = enabled
        self.drop_place = drop_place
        self.tracker = GraspElapsedTracker() if enabled else None
        self.features = []

    def reset(self):
        if self.tracker is not None:
            self.tracker.reset()
        self.features.clear()

    def compute(self, env):
        if self.tracker is None:
            return None
        features = task_state_features(
            env, self.tracker, drop_place=self.drop_place)
        self.features.append(features)
        return features


def _policy_rollout(task, select_action, reset_policy, stop_step=MAX_STEPS):
    env = PickPlaceEnv()
    env.reset(task)
    reset_policy()
    trace = []
    for _ in range(stop_step):
        _, terminated, truncated, info = env.step(select_action(env))
        distance = float(np.linalg.norm(info['tcp'] - info['object_pos']))
        trace.append((distance, bool(info['attached']), env.q[GRIPPER_DIM]))
        if terminated or truncated:
            break
    return env, trace


def _reopen_gripper(env):
    """腕を止めて開目標まで動かし、操作を実行したか返す。"""
    start_steps = env.steps
    for _ in range(BUDGETS['close']):
        delta = GRIPPER_OPEN_Q - env.q[GRIPPER_DIM]
        if env.steps >= MAX_STEPS or abs(delta) < 1e-9:
            break
        action = np.zeros_like(env.q)
        action[GRIPPER_DIM] = np.clip(delta, -MAX_STEP_RAD, MAX_STEP_RAD)
        _, terminated, truncated, _ = env.step(action)
        if terminated or truncated:
            break
    return env.steps > start_steps


def _judgment(env, task, ever_attached):
    result = judge_rollout_for_task(env, task, ever_attached)
    return {key: result[key] for key in ('success', 'failure_stage', 'steps')}


def _handover(task, teacher, select_action, reset_policy, point_step,
              expected):
    env, trace = _policy_rollout(task, select_action, reset_policy, point_step)
    distance, attached, gripper = trace[-1]
    expected_distance, expected_attached, _ = expected
    result = {
        'point_step': point_step,
        'late_arrival': point_step > LATE_ARRIVAL_STEP,
        'prefix_match': False,
        'reopened': False,
    }
    if env.steps != point_step:
        reason = 'prefix_ended_early'
    elif attached != expected_attached:
        reason = 'attachment_mismatch'
    elif not abs(distance - expected_distance) <= PREFIX_DIST_TOL_M:
        reason = 'distance_mismatch'
    else:
        reason = None
    if reason is not None:
        return dict(result, success=False, failure_stage='prefix_mismatch',
                    steps=env.steps, reason=reason)

    result['prefix_match'] = True
    ever_attached = any(sample[1] for sample in trace)
    if env.steps < MAX_STEPS and not env.released:
        if attached:
            teacher._finish_after_grasp(
                env, task, task['block_pos'], task_zone_center(task))
        else:
            if gripper >= GRIPPER_CLOSED_THRESH:
                result['reopened'] = _reopen_gripper(env)
            if env.steps < MAX_STEPS:
                teacher.takeover(env, task)
    # 教師区間で掴んだ物体は、付着中か解放済みのどちらかになる。
    ever_attached = ever_attached or env.attached or env.released
    result.update(_judgment(env, task, ever_attached))
    return result


def _ladder(task, teacher, select_action, reset_policy, recorder=None):
    env, trace = _policy_rollout(task, select_action, reset_policy)
    distances, attached, _ = zip(*trace)
    points = handover_points(distances, attached)
    policy_result = _judgment(env, task, any(attached))
    policy_result['points'] = points
    # 引き継ぎの再実行で記録を初期化する前に、方策のみの特徴を残す。
    if recorder is not None and recorder.enabled:
        policy_result['features'] = [f.tolist() for f in recorder.features]

    handovers = {}
    for point, step in points.items():
        handovers[point] = None if step is None else _handover(
            task, teacher, select_action, reset_policy, step, trace[step - 1])
    return {'policy': policy_result, 'handover': handovers}


def _teacher0(task, env, teacher):
    result = teacher.run(env, task)
    ever_attached = (result['success']
                     or result['failure_stage'] not in ('reach', 'grasp'))
    return {'t0': _judgment(env, task, ever_attached)}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--checkpoint', required=True)
    parser.add_argument('--tasks', type=Path, required=True)
    parser.add_argument('--dataset-root', type=Path,
                        default='~/so101_il_datasets/pick_place_sim_v10')
    parser.add_argument('--dataset-repo-id', default='pick_place_sim_v10')
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--mode', choices=('ladder', 'teacher0'),
                        default='ladder')
    parser.add_argument('--model', type=Path, help='teacher0 用の PPO モデル')
    parser.add_argument('--n-action-steps', type=int, default=50)
    parser.add_argument('--drop-place-relative', action='store_true')
    parser.add_argument('--use-images', action='store_true',
                        help='環境を描画し、画像あり ACT の入力に加える')
    parser.add_argument('--urdf', default=None)
    parser.add_argument('--max-tasks', type=int,
                        help='動作確認用に先頭から指定した件数だけ実行する')
    args = parser.parse_args(argv)
    if args.mode == 'teacher0' and args.use_images:
        parser.error('--mode teacher0 と --use-images は併用できません')
    if args.mode == 'teacher0' and args.model is None:
        parser.error('--mode teacher0 には --model が必要です')
    if args.max_tasks is not None and args.max_tasks < 0:
        parser.error('--max-tasks は 0 以上を指定してください')

    tasks, _ = load_resolved_tasks(task_path=args.tasks)
    tasks = tasks[:args.max_tasks]

    image_keys = []
    renderer_context = nullcontext()

    if args.mode == 'teacher0':
        from stable_baselines3 import PPO

        include_task_state = False
        teacher = Teacher(PPO.load(args.model.expanduser(), device='cpu'))
        env = PickPlaceEnv()

        def evaluate(task):
            return _teacher0(task, env, teacher)
    else:
        import torch
        from lerobot.configs import PreTrainedConfig
        from lerobot.datasets.lerobot_dataset import LeRobotDataset
        from lerobot.policies.act.modeling_act import ACTPolicy
        from lerobot.policies.act.processor_act import \
            make_act_pre_post_processors

        checkpoint = Path(args.checkpoint).expanduser()
        config = PreTrainedConfig.from_pretrained(checkpoint)
        config.device = 'cpu'
        if not 1 <= args.n_action_steps <= config.chunk_size:
            parser.error(f'--n-action-steps は 1〜{config.chunk_size} を'
                         '指定してください')
        config.n_action_steps = args.n_action_steps
        policy = ACTPolicy.from_pretrained(checkpoint, config=config)
        policy.eval()
        image_keys = checkpoint_image_keys(config.input_features)
        if image_keys and not args.use_images:
            raise SystemExit(
                '画像ありチェックポイントには --use-images を指定してください')
        if args.use_images and not image_keys:
            raise SystemExit(
                '--use-images を指定しましたがチェックポイントに画像キーがありません')
        include_relative, include_task_state = env_mode_from_shape(
            config.input_features[POLICY_ENV_KEY].shape,
            drop_place=args.drop_place_relative)
        dataset = LeRobotDataset(args.dataset_repo_id,
                                 root=args.dataset_root.expanduser())
        stats = renamed_stats(dataset)
        if include_task_state:
            stats[POLICY_ENV_KEY] = task_state_env_stats(
                dataset, drop_place=args.drop_place_relative)
        if args.use_images:
            dataset_image_keys = image_feature_keys(dataset.meta.features)
            if dataset_image_keys != image_keys:
                raise SystemExit(
                    'データセットとチェックポイントの画像キーが一致しません'
                    f'（データセット: {dataset_image_keys}、'
                    f'チェックポイント: {image_keys}）')
            stats.update(image_stats(dataset))
        preprocessor, postprocessor = make_act_pre_post_processors(
            config, dataset_stats=stats)
        if args.use_images:
            from . import render_episode

            image_shape = tuple(config.input_features[image_keys[0]].shape)
            if (len(image_shape) != 3 or image_shape[0] != 3
                    or image_shape[1] <= 0 or image_shape[1] != image_shape[2]):
                raise SystemExit(
                    f'チェックポイントの画像形状は正方形の RGB (3, H, H) が必要です: '
                    f'{image_keys[0]}={image_shape}')
            for key in image_keys[1:]:
                if tuple(config.input_features[key].shape) != image_shape:
                    raise SystemExit(
                        f'チェックポイントの画像形状は全キーで共通である必要があります: {key}')
            renderer_context = render_episode.EpisodeRenderer(
                size=image_shape[1], description_path=args.urdf)
        teacher = Teacher()
        recorder = TaskStateFeatureRecorder(
            include_task_state, drop_place=args.drop_place_relative)

        def reset_policy():
            policy.reset()
            recorder.reset()

        @torch.inference_mode()
        def select_action(env):
            obs = policy_observation(env, include_relative=include_relative,
                                     task_state=recorder.compute(env))
            if renderer is not None:
                obs.update(render_episode.render_policy_images(
                    env, renderer, image_keys))
            batch = {key: torch.from_numpy(value).unsqueeze(0)
                     for key, value in obs.items()}
            action = policy.select_action(preprocessor(batch))
            return postprocessor(action).squeeze(0).cpu().numpy().astype(float)

        def evaluate(task):
            return _ladder(task, teacher, select_action, reset_policy,
                           recorder=recorder)

    results = []
    with renderer_context as renderer:
        for index, task in enumerate(tasks):
            result = {'index': index, **color_fields(task),
                      'block_pos': task['block_pos'].tolist()}
            result.update(evaluate(task))
            results.append(result)
            scores = result['t0'] if args.mode == 'teacher0' else result['policy']
            print(f"task {index}: success={scores['success']} "
                  f"stage={scores['failure_stage']} steps={scores['steps']}",
                  flush=True)

    out = args.out.expanduser()
    with out.open('w', encoding='utf-8') as f:
        json.dump({'checkpoint': args.checkpoint, 'tasks': str(args.tasks),
                   'mode': args.mode, 'task_state_features': include_task_state,
                   'drop_place_relative': (args.mode == 'ladder'
                                           and args.drop_place_relative),
                   'use_images': bool(args.use_images), 'image_keys': image_keys,
                   'results': results},
                  f, indent=2, ensure_ascii=False)
        f.write('\n')
    print('wrote', out)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
