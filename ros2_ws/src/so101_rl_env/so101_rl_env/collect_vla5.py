"""配置を層化して VLA-5 用の成功実演を収集する。

組み合わせを固定順に処理し、遠い・中間・近いの順に成功枠を埋める。
後方の不足数が現在の半径区分の残り枠数以上なら、同区分の後方を
優先する。それ以外は同区分の先頭候補を使う。候補は種と生成順に
走査し、後方の候補がなければ同区分の先頭候補を使う。

同区分の候補がなければ次の種を 1 回だけ追加する。それでもなければ、
半径区分の差が最小の候補を使う。同じ差なら後方優先時の後方を先にし、
残る同順位は生成順で決める。採用した位置は試行結果にかかわらず再利用しない。
集計には実際の区分、目標との差、条件を緩和した試行数を記録する。
"""

import argparse
import json
import math
import os

import numpy as np

from .collect_demos import collect
from .collect_vla2 import (COMBINATIONS, DEFAULT_PER_COMBO, LANGUAGE, PLAN_MODE,
                           CandidatePool, add_exclusion_arguments,
                           build_summary, combo_name, episode_record,
                           position_key, resolve_excluded_positions,
                           template_id_for, write_staging)
from .object_definition_client import (load_generation_context,
                                       resolve_generated_tasks)
from .pickplace import generate_tasks, tasks_to_jsonable
from .task_templates import instruction_text

DEFAULT_SEED = 20261216
DEFAULT_MAX_TRIES_PER_COMBO = 400
RADIAL_BANDS = ('far', 'middle', 'near')
DIRECTIONS = ('rear', 'front')


def classify_position(block_pos):
    x, y = block_pos[:2]
    radius = math.hypot(x, y)
    if radius < 0.25:
        band = 'near'
    elif radius < 0.32:
        band = 'middle'
    else:
        band = 'far'
    direction = 'rear' if abs(math.atan2(y, x)) >= math.pi / 2 else 'front'
    return band, direction


def slot_plan(combo_index, per_combo):
    """半数を遠方に割り当て、残りを中間と近方で折半する。

    端数が出る場合は偶数の組み合わせで中間を切り上げる。
    後方は全体の 1/4 を四捨五入し、ちょうど半端なら奇数で切り下げる。
    """
    even = combo_index % 2 == 0
    far = per_combo // 2
    middle = (per_combo - far + even) // 2
    rear = (per_combo + (2 if even else 1)) // 4
    return {'far': far, 'middle': middle, 'near': per_combo - far - middle,
            'rear': rear}


class StratifiedCandidatePool(CandidatePool):
    """基底プールの重複排除と種の進行を使い、未採用候補は保持する。"""

    def next_position(self, band, prefer_rear):
        first, preferred = self._matching_indices(band, prefer_rear)
        if first is None:
            self._refill()
            first, preferred = self._matching_indices(band, prefer_rear)
        if preferred is not None:
            return self._queue.pop(preferred)
        if first is not None:
            return self._queue.pop(first)

        target = RADIAL_BANDS.index(band)

        def rank(index):
            actual_band, direction = classify_position(self._queue[index])
            return (abs(RADIAL_BANDS.index(actual_band) - target),
                    prefer_rear and direction != 'rear')

        return self._queue.pop(min(range(len(self._queue)), key=rank))

    def _matching_indices(self, band, prefer_rear):
        first = None
        for index, position in enumerate(self._queue):
            actual_band, direction = classify_position(position)
            if actual_band != band:
                continue
            if first is None:
                first = index
            if not prefer_rear or direction == 'rear':
                return first, index
        return first, None


def run_collection(attempt, next_position, per_combo, max_tries_per_combo):
    """成功するまで同じ枠を再試行し、実際に試した区分を集計する。"""
    by_combo = {
        combo_name((color, zone)): {
            'color': color, 'zone_color': zone, 'tried': 0,
            'successes': 0, 'failure_breakdown': {},
        }
        for color, zone in COMBINATIONS
    }
    targets = {name: slot_plan(c, per_combo) for c, name in enumerate(by_combo)}
    strata = {name: {'tried': 0, 'successes': 0}
              for name in RADIAL_BANDS + DIRECTIONS}
    successes = {name: dict.fromkeys(RADIAL_BANDS + ('rear',), 0)
                 for name in by_combo}
    fallbacks = {'radius': 0, 'rear': 0}
    episodes = []

    def finish(stopped):
        for entry in strata.values():
            entry['success_rate'] = (entry['successes'] / entry['tried']
                                     if entry['tried'] else None)
        return episodes, by_combo, {
            'by_stratum': strata,
            'successes_by_combo_and_radius': {
                name: {band: actual[band] for band in RADIAL_BANDS}
                for name, actual in successes.items()
            },
            'stratum_targets_by_combo': targets,
            'stratum_target_delta_by_combo': {
                name: {key: actual[key] - targets[name][key] for key in actual}
                for name, actual in successes.items()
            },
            'stratum_fallback_attempts': fallbacks,
        }, stopped

    for c, (name, entry) in enumerate(by_combo.items()):
        plan = targets[name]
        actual = successes[name]
        for band in RADIAL_BANDS:
            for remaining in range(plan[band], 0, -1):
                while entry['tried'] < max_tries_per_combo:
                    prefer_rear = plan['rear'] - actual['rear'] >= remaining
                    position = np.array(next_position(band, prefer_rear),
                                        dtype=float)
                    actual_band, direction = classify_position(position)
                    fallbacks['radius'] += actual_band != band
                    fallbacks['rear'] += prefer_rear and direction != 'rear'
                    task = {'block_pos': position, 'color': entry['color'],
                            'zone_color': entry['zone_color']}
                    episode, result = attempt(task)
                    entry['tried'] += 1
                    for key in (actual_band, direction):
                        strata[key]['tried'] += 1
                    if result['success']:
                        for key in (actual_band, direction):
                            strata[key]['successes'] += 1
                        actual[actual_band] += 1
                        actual['rear'] += direction == 'rear'
                        template_id = template_id_for(c, entry['successes'])
                        entry['successes'] += 1
                        episodes.append(dict(
                            episode, template_id=template_id,
                            task_text=instruction_text(task, template_id, LANGUAGE)))
                        break
                    stage = result['failure_stage']
                    breakdown = entry['failure_breakdown']
                    breakdown[stage] = breakdown.get(stage, 0) + 1
                else:
                    return finish(name)
    return finish(None)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--model', required=True,
                        help='到達区間に使う PPO モデル（.zip）')
    parser.add_argument('--seed', type=int, default=DEFAULT_SEED,
                        help='位置の候補を引く最初の種')
    parser.add_argument('--per-combo', type=int, default=DEFAULT_PER_COMBO)
    parser.add_argument('--max-tries-per-combo', type=int,
                        default=DEFAULT_MAX_TRIES_PER_COMBO)
    add_exclusion_arguments(parser)
    parser.add_argument('--out', required=True,
                        help='ステージング先（既にあればエラー）')
    parser.add_argument('--urdf', default=None)
    args = parser.parse_args(argv)
    if args.per_combo < 1 or args.max_tries_per_combo < 1:
        parser.error('--per-combo and --max-tries-per-combo must be positive')
    if os.path.exists(args.out):
        raise SystemExit(f'保存先が既にあります: {args.out}')
    excluded, exclusion = resolve_excluded_positions(args)
    ctx = load_generation_context()

    from stable_baselines3 import PPO

    from .kinematics import load_chain
    from .urdf import default_urdf_path

    model = PPO.load(args.model)
    chain = load_chain(args.urdf or default_urdf_path())
    # 1 回に引く件数は全体の試行上限（12 通り × 上限）にする。
    pool = StratifiedCandidatePool(
        lambda seed, count: generate_tasks(
            chain, seed=seed, count=count,
            start_rest_z=ctx.start_rest_center_height_m),
        args.seed, len(COMBINATIONS) * args.max_tries_per_combo, excluded)

    tried = 0

    def attempt(task):
        nonlocal tried
        task = resolve_generated_tasks(tasks_to_jsonable([task]), ctx)[0]
        episodes, results = collect([task], model, args.urdf,
                                    plan_mode=PLAN_MODE)
        tried += 1
        if tried % 50 == 0:
            print(f'tried={tried}', flush=True)
        return (episodes[0] if episodes else None), results[0]

    episodes, by_combo, strata, stopped = run_collection(
        attempt, pool.next_position, args.per_combo, args.max_tries_per_combo)
    summary = build_summary(
        by_combo, pool, stopped, per_combo=args.per_combo,
        max_tries_per_combo=args.max_tries_per_combo,
        model_path=args.model, exclude_paths=args.exclude)
    summary.update(strata)
    summary.update(ctx.provenance)
    if exclusion is not None:
        summary['exclusion_manifest'] = exclusion
    print(json.dumps(summary, indent=2, ensure_ascii=False))
    write_staging(args.out, episodes, summary)
    print(f'staged {len(episodes)} episodes to {args.out}')
    if stopped is not None:
        print(f'試行上限に達したため停止しました: {stopped}')
        return 1
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
