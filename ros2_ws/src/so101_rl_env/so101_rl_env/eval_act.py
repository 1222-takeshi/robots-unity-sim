"""学習した ACT 方策を固定評価タスク集で実行する（GPU ワークステーション・lerobot 専用 venv）。

使い方:
  PYTHONPATH=ros2_ws/src/so101_rl_env \\
    ~/so101_lerobot_venv/bin/python -m so101_rl_env.eval_act \\
      --checkpoint ~/so101_il_runs/act_pickplace_v1/checkpoints/step-030000 \\
      --tasks ~/so101_il_datasets/eval_tasks_seed20261128.json \\
      --out ~/so101_il_runs/act_pickplace_v1/eval_final.json

評価の物差しは事前登録案どおり: 固定評価タスク集（種 20261128、
50 件）を決定的に実行し、成功判定は act_common.judge_rollout、
合格線は 83%。zone_color が color と異なるタスクだけは
act_common.judge_rollout_zone で判定する。方策は推論モードで乱数を切って動かす
（ACT の推論時は潜在変数が 0 固定で、決定的になる）。

--max-tasks を付けた場合は動作確認用の部分実行であり、
合否（pass）は付けない（formal=false として記録する）。

--absolute-actions を付けると、第19ラウンド段階Bの絶対関節
角化で学習したチェックポイントとして実行する: 統計は絶対化
した行動のものを使い、方策の出力（絶対角）から現在の関節
状態を引いた増分を環境へ渡す（増分の積分はしない）。分類
ヘッド付き実行とは併用できない。

--task-state-features を付けると、第19ラウンド段階Dのタスク
状態特徴（置き場への相対ベクトル3・保持フラグ1・掴んでから
の経過1の5次元）で学習したチェックポイントとして実行する:
統計は拡張した環境状態のものを使い、特徴は環境の状態から
学習時と同じ定義で計算する。分類ヘッド付き実行・絶対関節
角化とは併用できない。

--use-images を付けると、画像あり ACT のチェックポイントとして
実行する。環境の各ステップを固定カメラで描画し、画像付き
データセットの統計を使う。絶対関節角化・分類ヘッド付き実行
とは併用できない。
"""

import argparse
from contextlib import nullcontext
from datetime import datetime, timezone
import json
import os
import sys
import time

import numpy as np
import torch

from . import act_common, task_registry
from .act_common import (ACTION_KEY, GRIPPER_DIM, POLICY_ENV_KEY,
                         GraspElapsedTracker, absolute_action_stats,
                         checkpoint_image_keys, delta_from_absolute,
                         env_mode_from_shape, image_feature_keys, image_stats,
                         include_relative_from_shape,
                         judge_rollout_for_task, policy_image_array, policy_observation, renamed_stats,
                         task_state_env_stats, task_state_features)
from .close_head import HeadedPolicyExecutor, load_close_head
from .eval_provenance import (PASS_LINE, PURPOSES, build_provenance,
                              code_fingerprints, formal_qualification,
                              official_outcome)
from .object_definition_client import load_resolved_tasks
from .pickplace import PickPlaceEnv, color_fields


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--checkpoint', required=True)
    parser.add_argument('--dataset-root',
                        default=os.path.expanduser(
                            '~/so101_il_datasets/pick_place_sim_v1'),
                        help='正規化の統計を取るデータセット')
    parser.add_argument('--dataset-repo-id', default='pick_place_sim_v1')
    parser.add_argument('--tasks',
                        default=os.path.expanduser(
                            '~/so101_il_datasets/eval_tasks_seed20261128.json'))
    parser.add_argument('--out', default=None)
    parser.add_argument('--max-tasks', type=int, default=None,
                        help='動作確認用に先頭から数件だけ実行する')
    parser.add_argument('--absolute-actions', action='store_true',
                        help='方策の出力を絶対関節角として扱う'
                             '（第19ラウンド段階Bの絶対関節角化で'
                             '学習したチェックポイント用。統計も'
                             '絶対化したものを使う）')
    parser.add_argument('--task-state-features', action='store_true',
                        help='タスク状態特徴（置き場への相対ベクトル'
                             '3・保持フラグ1・掴んでからの経過1）で'
                             '学習したチェックポイントとして実行する'
                             '（第19ラウンド段階D。統計も拡張した'
                             '環境状態のものを使う）')
    parser.add_argument('--drop-place-relative', action='store_true',
                        help='タスク状態特徴から置き場への相対ベクトルを除く')
    parser.add_argument('--use-images', action='store_true',
                        help='環境を描画し、画像あり ACT の入力に加える')
    act_common.add_exec_rule_arguments(parser)
    parser.add_argument('--urdf', default=None)
    parser.add_argument('--purpose', choices=PURPOSES, default=None)
    parser.add_argument('--registry', default=None)
    parser.add_argument('--registry-set', default='fixed')
    command_line = sys.argv.copy() if argv is None else [sys.argv[0], *argv]
    args = parser.parse_args(command_line[1:])
    exec_rules = {'version': act_common.EXEC_RULES_VERSION,
                  'gate_radius': args.close_gate_radius,
                  'reopen': args.reopen_after_miss}
    if args.drop_place_relative and not args.task_state_features:
        raise SystemExit(
            '--drop-place-relative は --task-state-features と併用してください')
    started_utc = datetime.now(timezone.utc).isoformat()
    started_monotonic = time.monotonic()
    cli_options = {arg.partition('=')[0] for arg in command_line[1:]}

    entry = None
    if args.purpose == 'formal':
        if args.max_tasks is not None:
            raise SystemExit('partial_execution: --max-tasks は指定できません')
        if args.registry is None:
            raise SystemExit('registry_mismatch: 正式目的には --registry が必須です')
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
        if not os.path.exists(args.checkpoint):
            raise SystemExit(f'checkpoint_missing: {args.checkpoint}')

    import lerobot
    from lerobot.datasets.lerobot_dataset import LeRobotDataset
    from lerobot.policies.act.modeling_act import ACTPolicy
    from lerobot.policies.act.processor_act import \
        make_act_pre_post_processors

    if args.purpose == 'formal':
        tasks, object_provenance = load_resolved_tasks(
            task_path=args.tasks, registry_entry=entry)
    else:
        tasks, object_provenance = load_resolved_tasks(task_path=args.tasks)
    tasks_sha256 = task_registry.file_sha256(args.tasks)
    if (args.purpose == 'formal'
            and tasks_sha256 != verification['observed_sha256']):
        raise SystemExit('registry_mismatch: タスクファイルが照合後に変更されました')
    formal = args.max_tasks is None
    if not formal:
        tasks = tasks[:args.max_tasks]

    policy = ACTPolicy.from_pretrained(args.checkpoint)
    policy.eval()
    image_keys = checkpoint_image_keys(policy.config.input_features)
    if image_keys and not args.use_images:
        raise SystemExit(
            '画像ありチェックポイントには --use-images を指定してください')
    if args.use_images and not image_keys:
        raise SystemExit(
            '--use-images を指定しましたがチェックポイントに画像キーがありません')
    if args.use_images and args.absolute_actions:
        raise SystemExit('--use-images と --absolute-actions は併用できません')
    if args.absolute_actions and args.task_state_features:
        raise SystemExit(
            '絶対関節角化とタスク状態特徴は併用できません')

    # 分類ヘッド付きチェックポイント（第11ラウンド段階B以降）では、
    # 登録した方策定義どおり分類ヘッド付きで実行する。close_head.pt
    # が無ければ従来の実行になる。
    head, head_config = load_close_head(
        args.checkpoint, device=str(policy.config.device))
    if args.use_images and head is not None:
        raise SystemExit('--use-images と分類ヘッド付き実行は併用できません')

    if args.task_state_features:
        include_relative, include_task_state = env_mode_from_shape(
            policy.config.input_features[POLICY_ENV_KEY].shape,
            drop_place=args.drop_place_relative)
        if not include_task_state:
            raise SystemExit(
                'チェックポイントの環境状態にタスク状態特徴が'
                '含まれていません')
    else:
        include_relative = include_relative_from_shape(
            policy.config.input_features[POLICY_ENV_KEY].shape)
        include_task_state = False
    rule_controller = act_common.make_exec_rule_controller(
        exec_rules, include_relative=include_relative,
        include_task_state=include_task_state, drop_place=args.drop_place_relative,
        absolute_actions=args.absolute_actions,
        close_head_enabled=head is not None)
    base_ds = LeRobotDataset(args.dataset_repo_id, root=args.dataset_root)
    stats = renamed_stats(base_ds)
    if args.absolute_actions:
        stats[ACTION_KEY] = absolute_action_stats(base_ds)
    if args.task_state_features:
        stats[POLICY_ENV_KEY] = task_state_env_stats(
            base_ds, drop_place=args.drop_place_relative)
    if args.use_images:
        dataset_image_keys = image_feature_keys(base_ds.meta.features)
        if dataset_image_keys != image_keys:
            raise SystemExit(
                'データセットとチェックポイントの画像キーが一致しません'
                f'（データセット: {dataset_image_keys}、'
                f'チェックポイント: {image_keys}）')
        stats.update(image_stats(base_ds))

    preprocessor, postprocessor = make_act_pre_post_processors(
        policy.config, dataset_stats=stats)

    if args.absolute_actions and head is not None:
        raise SystemExit(
            '絶対関節角化と分類ヘッド付き実行は併用できません')
    if args.task_state_features and head is not None:
        raise SystemExit(
            'タスク状態特徴と分類ヘッド付き実行は併用できません')
    executor = (HeadedPolicyExecutor(policy, head, head_config)
                if head is not None else None)

    env = PickPlaceEnv(args.urdf)
    tracker = GraspElapsedTracker()
    results = []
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

    with renderer_context as renderer:
        for i, task in enumerate(tasks):
            env.reset(task)
            rule_controller.reset()
            tracker.reset()
            if executor is not None:
                executor.reset()
            else:
                policy.reset()
            ever_attached = False
            while True:
                task_state = None
                if include_task_state:
                    task_state = task_state_features(
                        env, tracker, drop_place=args.drop_place_relative)
                obs = policy_observation(
                    env, include_relative=include_relative, task_state=task_state)
                if renderer is not None:
                    step = env.steps
                    position = env.object_pos.copy()
                    frame = render_episode.Frame(
                        index=step, timestamp=step / 50.0, joints=env.q.copy(),
                        position=position, color=task['color'],
                        relative=position - env.tcp(), attached=env.attached)
                    rgb = renderer.render(frame)
                    image = policy_image_array(rgb)
                    obs.update({key: image for key in image_keys})
                env_state = obs[POLICY_ENV_KEY]
                if rule_controller.observe(env_state, obs[act_common.STATE_KEY]):
                    policy.reset()
                batch = {k: torch.from_numpy(v).unsqueeze(0)
                         for k, v in obs.items()}
                batch = preprocessor(batch)
                if executor is not None:
                    action = executor.select_action(batch)
                else:
                    action = policy.select_action(batch)
                action = postprocessor(action)
                a = action.squeeze(0).cpu().numpy().astype(float)
                if executor is not None:
                    a[GRIPPER_DIM] = executor.gripper_increment(
                        env.q[GRIPPER_DIM])
                if args.absolute_actions:
                    # 方策の出力は絶対角。現在の関節状態からの増分へ
                    # 変換して環境へ渡す（増分の積分はしない）。
                    a = delta_from_absolute(a, env.q)
                a = rule_controller.apply(env_state, a)
                _, terminated, truncated, info = env.step(a)
                ever_attached = ever_attached or bool(info['attached'])
                if terminated or truncated:
                    break
            r = judge_rollout_for_task(env, task, ever_attached)
            r['index'] = i
            r.update(color_fields(task))
            r['block_pos'] = [float(v) for v in task['block_pos']]
            results.append(r)

    successes = sum(1 for r in results if r['success'])
    breakdown = {}
    for r in results:
        if not r['success']:
            breakdown[r['failure_stage']] = \
                breakdown.get(r['failure_stage'], 0) + 1
    rate = successes / len(results) if results else 0.0
    summary = {'successes': successes,
               'episodes': len(results),
               'success_rate': rate,
               'failure_breakdown': breakdown,
               'mean_steps': float(np.mean([r['steps'] for r in results])),
               'pass_line': PASS_LINE,
               'pass': (rate >= PASS_LINE) if formal else None,
               'formal': formal,
               'close_head': (
                   {'enabled': True,
                    'theta_on': head_config['theta_on'],
                    'theta_off': head_config['theta_off']}
                   if executor is not None else {'enabled': False}),
               'exec_rules': exec_rules,
               'use_images': bool(args.use_images),
               'image_keys': image_keys,
               'absolute_actions': bool(args.absolute_actions),
               'task_state_features': bool(args.task_state_features),
               'drop_place_relative': bool(args.drop_place_relative),
               'checkpoint': args.checkpoint,
               'tasks': args.tasks}
    qualification = {'qualified': False, 'reasons': ['not_formal']}
    outcome = None
    if args.purpose == 'formal':
        results_complete = (len(tasks) == len(results) == entry['count']
                            and [r['index'] for r in results]
                            == list(range(entry['count'])))
        qualification = formal_qualification(
            registry_verification=verification,
            max_tasks_used=args.max_tasks is not None,
            checkpoint_exists=os.path.exists(args.checkpoint),
            device_is_cpu='cpu' in str(policy.config.device),
            results_complete=results_complete,
        )
        if qualification['qualified']:
            outcome = official_outcome(successes, len(results))

    action_steps = getattr(policy.config, 'n_action_steps', None)
    fingerprints = code_fingerprints(fingerprint_paths)
    ended_utc = datetime.now(timezone.utc).isoformat()
    summary.update(
        purpose=args.purpose,
        provenance=build_provenance(
            argv=command_line,
            purpose=args.purpose,
            tasks_path=args.tasks,
            tasks_sha256=tasks_sha256,
            n_tasks_planned=len(tasks),
            dataset_root=args.dataset_root,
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
            n_action_steps_config=action_steps,
            n_action_steps_effective=action_steps,
            observation_mode={'absolute_actions': bool(args.absolute_actions),
                              'task_state_features': bool(args.task_state_features),
                              'drop_place_relative': bool(args.drop_place_relative),
                              'include_relative': bool(include_relative),
                              'use_images': bool(args.use_images),
                              'image_keys': image_keys,
                              'exec_rules': exec_rules},
            close_head_enabled=executor is not None,
            started_utc=started_utc,
            ended_utc=ended_utc,
            wall_time_s=time.monotonic() - started_monotonic,
            n_results=len(results),
            object_definition=object_provenance['object_definition'],
            object_definition_repo_commit=object_provenance[
                'object_definition_repo_commit'],
        ),
        formal_qualification=qualification,
        official_outcome=outcome,
    )
    print(json.dumps(summary, indent=2, ensure_ascii=False))
    if args.out:
        with open(args.out, 'w') as f:
            json.dump({'summary': summary, 'results': results},
                      f, indent=2, ensure_ascii=False)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
