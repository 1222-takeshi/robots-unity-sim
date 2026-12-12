"""ACT の診断用ロールアウトを実行し、ステップ単位のトレースを保存する。

環境状態の次元からタスク状態特徴の有無を判定する。
画像ありチェックポイントは --use-images を指定して実行する。
"""

import argparse
from contextlib import nullcontext
from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path
import sys
import time

from . import act_common, task_registry
from .eval_provenance import PURPOSES, build_provenance, code_fingerprints

GRIP_IDX = 5


def _diagnostic_purpose(value):
    if value == 'formal':
        raise argparse.ArgumentTypeError(
            '診断入口では正式評価を実行できません。正式評価には eval_act を使用してください')
    return value


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument('--checkpoint', required=True)
    parser.add_argument('--tasks', required=True)
    parser.add_argument('--dataset-root',
                        default='~/so101_il_datasets/pick_place_sim_v10')
    parser.add_argument('--dataset-repo-id', default='pick_place_sim_v10')
    parser.add_argument('--n-action-steps', type=int, default=50)
    parser.add_argument('--drop-place-relative', action='store_true',
                        help='タスク状態特徴から置き場への相対ベクトルを除く')
    parser.add_argument('--use-images', action='store_true',
                        help='環境を描画し、画像あり ACT の入力に加える')
    act_common.add_exec_rule_arguments(parser)
    parser.add_argument('--urdf', default=None)
    parser.add_argument('--out', required=True)
    parser.add_argument('--purpose', type=_diagnostic_purpose,
                        choices=tuple(p for p in PURPOSES if p != 'formal'),
                        default='fixed_diagnostic')
    parser.add_argument('--registry')
    parser.add_argument('--registry-set', default='fixed')
    command_line = sys.argv.copy() if argv is None else [sys.argv[0], *argv]
    args = parser.parse_args(command_line[1:])
    exec_rules = {'version': act_common.EXEC_RULES_VERSION,
                  'gate_radius': args.close_gate_radius,
                  'reopen': args.reopen_after_miss}
    started_utc = datetime.now(timezone.utc).isoformat()
    started_monotonic = time.monotonic()
    cli_options = {arg.partition('=')[0] for arg in command_line[1:]}
    dataset_root = os.path.expanduser(args.dataset_root)

    entry = None
    verification = None
    if args.registry is not None:
        try:
            registry = task_registry.load_registry(args.registry)
            entry = registry['task_sets'].get(args.registry_set)
            if entry is None:
                raise ValueError(f'タスク集合 {args.registry_set!r} は未登録です')
            verification = task_registry.verify_task_file(args.tasks, entry)
        except (OSError, ValueError, KeyError, TypeError) as exc:
            raise SystemExit(f'registry_mismatch: {exc}') from exc
        if not verification['ok']:
            reasons = ', '.join(f'registry:{r}' for r in verification['reasons'])
            raise SystemExit(f'registry_mismatch: {reasons}')

    raw_tasks = Path(args.tasks).expanduser().read_bytes()
    tasks_sha256 = hashlib.sha256(raw_tasks).hexdigest()
    if (verification is not None
            and tasks_sha256 != verification['observed_sha256']):
        raise SystemExit('registry_mismatch: タスクファイルが照合後に変更されました')

    import lerobot
    import numpy as np
    import torch
    from lerobot.datasets.lerobot_dataset import LeRobotDataset
    from lerobot.policies.act.modeling_act import ACTPolicy
    from lerobot.policies.act.processor_act import make_act_pre_post_processors

    from .act_common import (POLICY_ENV_KEY, GraspElapsedTracker,
                             checkpoint_image_keys, env_mode_from_shape,
                             image_feature_keys, image_stats,
                             judge_rollout_for_task, policy_observation, renamed_stats,
                             task_state_env_stats, task_state_features)
    from .close_head import CLOSE_HEAD_FILENAME
    from .object_definition_client import load_resolved_tasks
    from .pickplace import PickPlaceEnv, color_fields

    if entry is not None:
        tasks, object_provenance = load_resolved_tasks(
            task_path=args.tasks, registry_entry=entry)
    else:
        tasks, object_provenance = load_resolved_tasks(task_path=args.tasks)

    policy = ACTPolicy.from_pretrained(args.checkpoint)
    n_action_steps_config = policy.config.n_action_steps
    policy.config.n_action_steps = args.n_action_steps
    policy.eval()
    image_keys = checkpoint_image_keys(policy.config.input_features)
    if image_keys and not args.use_images:
        raise SystemExit(
            '画像ありチェックポイントには --use-images を指定してください')
    if args.use_images and not image_keys:
        raise SystemExit(
            '--use-images を指定しましたがチェックポイントに画像キーがありません')
    include_relative, include_task_state = env_mode_from_shape(
        policy.config.input_features[POLICY_ENV_KEY].shape,
        drop_place=args.drop_place_relative)
    rule_controller = act_common.make_exec_rule_controller(
        exec_rules, include_relative=include_relative,
        include_task_state=include_task_state, drop_place=args.drop_place_relative,
        absolute_actions=False,
        close_head_enabled=(Path(args.checkpoint) / CLOSE_HEAD_FILENAME).is_file())
    ds = LeRobotDataset(args.dataset_repo_id, root=dataset_root)
    stats = renamed_stats(ds)
    if include_task_state:
        stats[POLICY_ENV_KEY] = task_state_env_stats(
            ds, drop_place=args.drop_place_relative)
    if args.use_images:
        dataset_image_keys = image_feature_keys(ds.meta.features)
        if dataset_image_keys != image_keys:
            raise SystemExit(
                'データセットとチェックポイントの画像キーが一致しません'
                f'（データセット: {dataset_image_keys}、'
                f'チェックポイント: {image_keys}）')
        stats.update(image_stats(ds))
    preprocessor, postprocessor = make_act_pre_post_processors(
        policy.config, dataset_stats=stats)

    env = PickPlaceEnv(args.urdf)
    fingerprint_paths = [__file__, act_common.__file__]
    renderer_context = nullcontext()
    if args.use_images:
        from . import render_episode

        image_shape = tuple(policy.config.input_features[image_keys[0]].shape)
        if (len(image_shape) != 3 or image_shape[0] != 3
                or image_shape[1] <= 0 or image_shape[1] != image_shape[2]):
            raise SystemExit(
                f'チェックポイントの画像形状は正方形の RGB (3, H, H) が必要です: '
                f'{image_keys[0]}={image_shape}')
        for key in image_keys[1:]:
            if tuple(policy.config.input_features[key].shape) != image_shape:
                raise SystemExit(
                    f'チェックポイントの画像形状は全キーで共通である必要があります: {key}')
        renderer_context = render_episode.EpisodeRenderer(
            size=image_shape[1], description_path=args.urdf)
        fingerprint_paths.append(render_episode.__file__)

    results = []
    with renderer_context as renderer:
        for i, task in enumerate(tasks):
            env.reset(task)
            rule_controller.reset()
            tracker = GraspElapsedTracker()
            obj0 = np.asarray(env.object_pos, dtype=float).copy()
            policy.reset()
            trace = {'dist': [], 'dist_xy': [], 'dz': [], 'grip': [],
                     'gate_suppressed': [], 'reopen_active': []}
            grasp_events = []
            step = 0
            while True:
                task_state = None
                if include_task_state:
                    task_state = task_state_features(
                        env, tracker, drop_place=args.drop_place_relative)
                obs = policy_observation(
                    env, include_relative=include_relative, task_state=task_state)
                if renderer is not None:
                    obs.update(render_episode.render_policy_images(
                        env, renderer, image_keys))
                env_state = obs[POLICY_ENV_KEY]
                if rule_controller.observe(env_state, obs[act_common.STATE_KEY]):
                    policy.reset()
                batch = {k: torch.from_numpy(v).unsqueeze(0)
                         for k, v in obs.items()}
                batch = preprocessor(batch)
                action = policy.select_action(batch)
                action = postprocessor(action)
                a = action.squeeze(0).cpu().numpy().astype(float)
                a = rule_controller.apply(env_state, a)
                _, terminated, truncated, info = env.step(a)
                tcp = np.asarray(info['tcp'], dtype=float)
                obj = np.asarray(info['object_pos'], dtype=float)
                d = float(np.linalg.norm(tcp - obj))
                dxy = float(np.linalg.norm(tcp[:2] - obj[:2]))
                dz = float(tcp[2] - obj[2])
                trace['dist'].append(round(d, 4))
                trace['dist_xy'].append(round(dxy, 4))
                trace['dz'].append(round(dz, 4))
                trace['grip'].append(round(float(env.q[GRIP_IDX]), 4))
                trace['gate_suppressed'].append(int(rule_controller.last_suppressed))
                trace['reopen_active'].append(int(rule_controller.last_intervening))
                if info.get('grasp_event'):
                    grasp_events.append({
                        'step': step, 'dist': round(d, 4),
                        'dist_xy': round(dxy, 4), 'dz': round(dz, 4),
                        'attached_after': bool(info['attached'])})
                step += 1
                if terminated or truncated:
                    break
            r = judge_rollout_for_task(env, task, any(
                event['attached_after'] for event in grasp_events))
            dist = np.asarray(trace['dist'])
            grip = np.asarray(trace['grip'])
            t_min = int(np.argmin(dist))
            s = {'index': i, **color_fields(task),
                 'object_pos': [float(v) for v in obj0],
                 'success': bool(r['success']),
                 'failure_stage': r['failure_stage'],
                 'steps': step,
                 'min_dist': float(dist[t_min]), 't_min': t_min,
                 'dist_xy_at_min': float(trace['dist_xy'][t_min]),
                 'dz_at_min': float(trace['dz'][t_min]),
                 'max_gripper': float(np.max(grip)),
                 'n_grasp_events': len(grasp_events),
                 'grasp_events': grasp_events,
                 'rule_gate_suppressed_steps': rule_controller.suppressed_steps,
                 'rule_reopen_activations': rule_controller.activations,
                 'rule_reopen_cap_hits': rule_controller.cap_hits,
                 'trace': trace}
            if grasp_events:
                ge = grasp_events[0]
                s['dist_at_first_grasp_event'] = ge['dist']
                s['dist_xy_at_first_grasp_event'] = ge['dist_xy']
                s['dz_at_first_grasp_event'] = ge['dz']
                s['t_first_grasp_event'] = ge['step']
                s['lag_grasp_minus_tmin'] = ge['step'] - t_min
                s['close_excess'] = ge['dist'] - float(dist[t_min])
            results.append(s)
            print('task {}: success={} stage={} min={:.3f}@{} '
                  'grasp_ev={} dist@ge={}'.format(
                      i, s['success'], s['failure_stage'], s['min_dist'],
                      t_min, len(grasp_events),
                      s.get('dist_at_first_grasp_event')), flush=True)

    fingerprints = code_fingerprints(fingerprint_paths)
    ended_utc = datetime.now(timezone.utc).isoformat()
    provenance = build_provenance(
        argv=command_line,
        purpose=args.purpose,
        tasks_path=args.tasks,
        tasks_sha256=tasks_sha256,
        n_tasks_planned=len(tasks),
        dataset_root=dataset_root,
        dataset_repo_id=args.dataset_repo_id,
        dataset_root_explicit='--dataset-root' in cli_options,
        dataset_repo_id_explicit='--dataset-repo-id' in cli_options,
        checkpoint=args.checkpoint,
        code_fingerprints=fingerprints,
        python_version=sys.version,
        venv_prefix=sys.prefix,
        dependencies={'torch': torch.__version__, 'numpy': np.__version__,
                      'lerobot': getattr(lerobot, '__version__', None)},
        cpu_count=os.cpu_count(),
        n_action_steps_config=n_action_steps_config,
        n_action_steps_effective=args.n_action_steps,
        observation_mode={'include_relative': bool(include_relative),
                          'task_state_features': bool(include_task_state),
                          'drop_place_relative': bool(args.drop_place_relative),
                          'use_images': bool(args.use_images),
                          'image_keys': image_keys,
                          'exec_rules': exec_rules},
        close_head_enabled=False,
        started_utc=started_utc,
        ended_utc=ended_utc,
        wall_time_s=time.monotonic() - started_monotonic,
        n_results=len(results),
        object_definition=object_provenance['object_definition'],
        object_definition_repo_commit=object_provenance[
            'object_definition_repo_commit'],
    )

    out = {'diagnosis': True, 'checkpoint': args.checkpoint,
           'tasks': args.tasks,
           'n_action_steps': args.n_action_steps,
           'results': results,
           'exec_rules': exec_rules,
           'purpose': args.purpose, 'provenance': provenance}
    with open(args.out, 'w', encoding='utf-8') as f:
        json.dump(out, f, indent=2, ensure_ascii=False)
    print('wrote', args.out)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
