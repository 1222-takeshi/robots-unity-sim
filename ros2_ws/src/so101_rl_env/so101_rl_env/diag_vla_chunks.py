"""観測とノイズを固定し、置き場の指示による行動チャンクの差を記録する。"""

import argparse
from itertools import combinations
import json
from pathlib import Path

import numpy as np

from . import eval_vla

TRAIN_ZONES = {
    'red': ('red', 'blue', 'yellow'),
    'green': ('red', 'green', 'yellow'),
    'blue': ('red', 'green', 'blue'),
    'yellow': ('green', 'blue', 'yellow'),
}
DEFAULT_MODEL = '~/so101_rl_runs/reach_ppo_round3_20261124/best_model.zip'


def make_noise(config, seed, device):
    import torch

    generator = torch.Generator(device=device).manual_seed(seed)
    return torch.randn((1, config.chunk_size, config.max_action_dim),
                       generator=generator, device=device, dtype=torch.float32)


def summarize_differences(chunks):
    """軸は [置き場, 種, チャンク内時刻, 関節]。比較軸を時刻×関節へ縮約する。"""
    summary = {}
    for name, values in (('language', chunks), ('noise', chunks.swapaxes(0, 1))):
        differences = [np.abs(a - b) for a, b in combinations(values, 2)]
        summary[name] = {
            'pair_count': len(differences) * values.shape[1],
            'mean_abs': np.mean(differences, axis=(0, 1)).tolist() if differences else None,
            'max_abs': np.max(differences, axis=(0, 1)).tolist() if differences else None,
        }
    return summary


class _GraspObserved(Exception):
    """先生役の実行を最初の掴み直後で止める。"""


def _noise_seeds(value):
    try:
        seeds = [int(item) for item in value.split(',')]
    except ValueError as exc:
        raise argparse.ArgumentTypeError('種はコンマ区切りの整数です') from exc
    if len(set(seeds)) != len(seeds):
        raise argparse.ArgumentTypeError('種は重複できません')
    return seeds


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument('--checkpoint', required=True)
    parser.add_argument('--tasks', required=True)
    parser.add_argument('--out', required=True)
    eval_vla._add_instruction_options(parser)
    parser.add_argument('--noise-seeds', type=_noise_seeds, default='0,1,2,3,4')
    parser.add_argument('--device', default='cuda')
    parser.add_argument('--model', default=DEFAULT_MODEL)
    parser.add_argument('--max-tasks', type=int)
    args = parser.parse_args(argv)
    output = Path(args.out).expanduser()
    archive = output.with_suffix('.npz')
    if output == archive:
        parser.error('--out は .npz 以外の拡張子にしてください')

    import torch
    from stable_baselines3 import PPO

    from . import render_episode
    from .pickplace import PickPlaceEnv, tasks_from_jsonable
    from .teacher import Teacher

    class GraspObservationEnv(PickPlaceEnv):
        def step(self, action):
            result = super().step(action)
            if self.attached:
                raise _GraspObserved
            return result

    raw = json.loads(Path(args.tasks).expanduser().read_text(encoding='utf-8'))
    tasks = tasks_from_jsonable(raw['tasks'])[:args.max_tasks]
    teacher = Teacher(PPO.load(Path(args.model).expanduser(), device='cpu'))
    env = GraspObservationEnv()
    policy, preprocessor, postprocessor, camera_keys = eval_vla._load_policy(
        args.checkpoint, args.device)
    noises = [make_noise(policy.config, seed, args.device) for seed in args.noise_seeds]
    arrays = {}
    results = []
    with render_episode.EpisodeRenderer(size=256) as renderer, torch.no_grad():
        for index, task in enumerate(tasks):
            color = task['color']
            env.reset(task)
            observations = {'initial': (env.steps, eval_vla._render_observation(renderer, env, color))}
            try:
                teacher.run(env, task)
            except _GraspObserved:
                observations['post_grasp'] = (
                    env.steps, eval_vla._render_observation(renderer, env, color))
            zones = TRAIN_ZONES[color]
            instructions = [
                eval_vla._task_instruction(dict(task, zone_color=zone), args.template, args.language)
                for zone in zones
            ]
            result = {
                'index': index, 'color': color, 'block_pos': task['block_pos'].tolist(),
                'zone_colors': zones, 'instructions': instructions,
                'post_grasp_observed': 'post_grasp' in observations, 'observations': {},
            }
            for timepoint, (step, observation) in observations.items():
                zone_chunks = []
                for instruction in instructions:
                    chunks = []
                    for noise in noises:
                        policy.reset()
                        batch = preprocessor(eval_vla._observation_batch(
                            camera_keys, observation, instruction))
                        actions = policy.predict_action_chunk(batch, noise=noise)
                        chunks.append(postprocessor(actions)[0].float().cpu().numpy())
                    zone_chunks.append(chunks)
                key = f'task_{index}_{timepoint}'
                arrays[key] = np.asarray(zone_chunks)
                if not np.isfinite(arrays[key]).all():
                    raise ValueError(f'{key}: 有限でない行動チャンク')
                result['observations'][timepoint] = {
                    'step': step, 'npz_key': key, **summarize_differences(arrays[key]),
                }
            results.append(result)

    np.savez_compressed(archive, **arrays)
    summary = {
        'checkpoint': args.checkpoint, 'tasks': args.tasks, 'model': args.model,
        'language': args.language, 'template': args.template, 'noise_seeds': args.noise_seeds,
        'archive': archive.name, 'axes': ['zone', 'noise_seed', 'chunk_step', 'joint'],
        'results': results,
    }
    output.write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding='utf-8')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
