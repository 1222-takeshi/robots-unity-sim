"""指定置き場つきタスク（12通り）の実演データを収集する。

使い方（強化学習用の実行環境で実行する）:
  python -m so101_rl_env.collect_vla2 \
      --model ~/so101_rl_runs/reach_ppo_round3_20261124/best_model.zip \
      --exclude ~/so101_il_datasets/eval_tasks_seed20261128.json \
      --exclude ~/so101_il_datasets/dev_tasks_seed20262001.json \
      --exclude ~/so101_il_datasets/teacher_tasks_seed20261205.json \
      --out ~/so101_il_datasets/pick_place_sim_vla2_staging

組み合わせの管理だけを担い、実演の実行と記録は
collect_demos.collect をそのまま使う（接近計画は 'none'）。

- 対象は 16 通りから確保 4 通りを除いた 12 通り。対象色・置き場色の
  順に COLORS の順で列挙した並びが組み合わせ番号 c（0〜11）になる。
- 位置の候補は generate_tasks と同じ手順で引き（引いた色は使わない）、
  1 件ずつ、目標に届いていない組み合わせへ固定順で割り当てる。
  使った位置と除外ファイルの位置（小数 9 桁丸めの完全一致）は
  使わない。候補が尽きたら種を 1 増やして追加で引く。
- 成功だけを残し、組み合わせ c の k 件目（0 始まり）の成功には
  学習テンプレート (k + c) % 4 の日本語の文を割り当てる。
- ある組み合わせが試行上限に達しても目標に届かなければ全体を止め、
  それまでの結果を記録して終了コード 1 を返す。

出力は collect_demos.py と同じ中間形式（episodes.npz の ep{i}_obs・
ep{i}_act と collection_summary.json）で、画像は付けない。
"""

import argparse
import json
import os

import numpy as np

from .collect_demos import collect
from .object_definition_client import (load_generation_context,
                                       resolve_generated_tasks)
from .pickplace import COLORS, generate_tasks, tasks_to_jsonable
from .task_templates import (EVAL_TEMPLATE_IDS, TRAIN_TEMPLATE_IDS,
                             instruction_text)

HELD_OUT_COMBINATIONS = (('red', 'green'), ('green', 'blue'),
                         ('blue', 'yellow'), ('yellow', 'red'))
COMBINATIONS = tuple(
    (color, zone) for color in COLORS for zone in COLORS
    if (color, zone) not in HELD_OUT_COMBINATIONS)

TEMPLATES_VERSION = 'vla2-1'
LANGUAGE = 'ja'
PLAN_MODE = 'none'
DEFAULT_SEED = 20261215
DEFAULT_PER_COMBO = 50
DEFAULT_MAX_TRIES_PER_COMBO = 150


def combo_name(combo):
    return f'{combo[0]}->{combo[1]}'


def template_id_for(combo_index, success_index):
    """組み合わせ c の k 件目（0 始まり）の成功に使うテンプレート。"""
    return TRAIN_TEMPLATE_IDS[
        (success_index + combo_index) % len(TRAIN_TEMPLATE_IDS)]


def language_split():
    return {
        'templates_version': TEMPLATES_VERSION,
        'train_template_ids': list(TRAIN_TEMPLATE_IDS),
        'eval_only_template_ids': list(EVAL_TEMPLATE_IDS),
        'held_out_combinations': [list(c) for c in HELD_OUT_COMBINATIONS],
    }


def position_key(block_pos):
    return tuple(float(v) for v in np.round(block_pos, 9))


class CandidatePool:
    """種を 1 ずつ進めながら、未使用の候補位置を順に渡す。"""

    def __init__(self, generate, seed, batch_size, excluded_positions=()):
        """generate(seed, count) は (タスク列, 候補総数) を返す。"""
        self._generate = generate
        self._next_seed = seed
        self._batch_size = batch_size
        self._used = set(excluded_positions)
        self._queue = []
        self.seeds_used = []
        self.candidates_drawn = 0
        self.pool_tasks = 0
        self.excluded_removed = 0

    def _refill(self):
        seed = self._next_seed
        self._next_seed += 1
        tasks, drawn = self._generate(seed, self._batch_size)
        self.seeds_used.append(seed)
        self.candidates_drawn += drawn
        self.pool_tasks += len(tasks)
        for task in tasks:
            key = position_key(task['block_pos'])
            if key in self._used:
                self.excluded_removed += 1
                continue
            self._used.add(key)
            self._queue.append(task['block_pos'])
        if not self._queue:
            raise RuntimeError(f'種 {seed} の候補がすべて除外されました')

    def next_position(self):
        if not self._queue:
            self._refill()
        return self._queue.pop(0)


def run_collection(attempt, next_position, per_combo, max_tries_per_combo):
    """組み合わせを固定順に回して、成功実演を目標件数まで集める。

    attempt(task) は (成功エピソードまたは None, 結果の辞書) を返す。
    戻り値は (成功エピソード列, 組み合わせごとの集計, 試行上限に
    達した組み合わせ名または None)。
    """
    counts = [{'color': color, 'zone_color': zone, 'tried': 0,
               'successes': 0, 'failure_breakdown': {}}
              for color, zone in COMBINATIONS]
    episodes = []
    while True:
        pending = [c for c in range(len(COMBINATIONS))
                   if counts[c]['successes'] < per_combo]
        if not pending:
            break
        for c in pending:
            color, zone = COMBINATIONS[c]
            task = {'block_pos': np.array(next_position(), dtype=float),
                    'color': color, 'zone_color': zone}
            episode, result = attempt(task)
            entry = counts[c]
            entry['tried'] += 1
            if result['success']:
                template_id = template_id_for(c, entry['successes'])
                entry['successes'] += 1
                episodes.append(dict(
                    episode, template_id=template_id,
                    task_text=instruction_text(task, template_id, LANGUAGE)))
            else:
                stage = result['failure_stage']
                breakdown = entry['failure_breakdown']
                breakdown[stage] = breakdown.get(stage, 0) + 1
            if (entry['successes'] < per_combo
                    and entry['tried'] >= max_tries_per_combo):
                return episodes, _by_combo(counts), combo_name((color, zone))
    return episodes, _by_combo(counts), None


def _by_combo(counts):
    return {combo_name((c['color'], c['zone_color'])): c for c in counts}


def build_summary(by_combo, pool, stopped_combo, *, per_combo,
                  max_tries_per_combo, model_path, exclude_paths):
    breakdown = {}
    for entry in by_combo.values():
        for stage, n in entry['failure_breakdown'].items():
            breakdown[stage] = breakdown.get(stage, 0) + n
    tried = sum(e['tried'] for e in by_combo.values())
    successes = sum(e['successes'] for e in by_combo.values())
    return {
        'tried': tried,
        'successes_recorded': successes,
        'failures': tried - successes,
        'failure_breakdown': breakdown,
        'by_combo': by_combo,
        'completed': stopped_combo is None,
        'stopped_by_try_limit': stopped_combo,
        'per_combo': per_combo,
        'max_tries_per_combo': max_tries_per_combo,
        'candidate_seeds_used': list(pool.seeds_used),
        'candidates_drawn': pool.candidates_drawn,
        'pool_tasks': pool.pool_tasks,
        'excluded_removed': pool.excluded_removed,
        'exclude_files': list(exclude_paths),
        'model': model_path,
        'plan_mode': PLAN_MODE,
    }


def episode_record(episode):
    task = episode['task']
    result = episode['result']
    return {
        'color': task['color'],
        'zone_color': task['zone_color'],
        'block_pos': [float(v) for v in task['block_pos']],
        'steps': result['steps'],
        'object_pos': result['object_pos'],
        'placed_distance_m': result['placed_distance_m'],
        'task': episode['task_text'],
        'template_id': episode['template_id'],
        'language': LANGUAGE,
    }


def write_staging(out, episodes, summary):
    """中間形式で保存する。保存先が既にあればエラーにする。"""
    os.makedirs(out)
    arrays = {}
    for i, ep in enumerate(episodes):
        arrays[f'ep{i}_obs'] = np.stack(
            [o for o, _ in ep['frames']]).astype(np.float32)
        arrays[f'ep{i}_act'] = np.stack(
            [a for _, a in ep['frames']]).astype(np.float32)
    np.savez_compressed(os.path.join(out, 'episodes.npz'), **arrays)
    sidecar = {'summary': summary,
               'language_split': language_split(),
               'episodes': [episode_record(ep) for ep in episodes]}
    with open(os.path.join(out, 'collection_summary.json'), 'w') as f:
        json.dump(sidecar, f, indent=2, ensure_ascii=False)


def load_excluded_positions(paths):
    positions = set()
    for path in paths:
        with open(path) as f:
            positions.update(position_key(t['block_pos'])
                             for t in json.load(f)['tasks'])
    return positions


def add_exclusion_arguments(parser):
    """旧来の除外ファイルと、検証付きマニフェストの引数を足す。

    マニフェスト経路の指紋・出典に既定値は置かない。出典の
    一覧や件数は登録時に固定する事項で、ここでは決めない。
    """
    parser.add_argument('--exclude', action='append', default=[],
                        help='位置を除外するタスク集 JSON（複数指定可）')
    parser.add_argument('--exclusion-manifest',
                        help='検証付き除外マニフェスト JSON')
    parser.add_argument('--exclusion-manifest-sha256',
                        help='マニフェストの期待 SHA-256（全 64 桁）')
    parser.add_argument('--exclusion-source', action='append', default=[],
                        metavar='ID=PATH',
                        help='マニフェストの出典 ID と実ファイル（全出典分）')


def resolve_excluded_positions(args):
    """除外位置と来歴を返す。2 経路の併用・部分指定は拒否する。

    併用を許すと、指紋を照合していない旧来ファイルの位置が
    検証済みマニフェストの来歴に混ざるため、どちらか一方だけに
    する。マニフェスト経路は本体・期待指紋・全出典がそろった
    ときだけ読み、照合は最終位置照合と同じ検証を通す。
    """
    # 空文字の明示指定を未指定と取り違えないよう、指定の有無で見る。
    given = (args.exclusion_manifest is not None,
             args.exclusion_manifest_sha256 is not None,
             bool(args.exclusion_source))
    if not any(given):
        return load_excluded_positions(args.exclude), None
    if args.exclude:
        raise ValueError('--exclude と除外マニフェストは併用できません')
    if not all(given) or not args.exclusion_manifest \
            or not args.exclusion_manifest_sha256:
        raise ValueError('--exclusion-manifest・'
                         '--exclusion-manifest-sha256・'
                         '--exclusion-source はすべて明示が必要です')
    source_paths = {}
    for item in args.exclusion_source:
        source_id, separator, path = item.partition('=')
        if not separator or not source_id or not path:
            raise ValueError(f'--exclusion-source は ID=PATH です: {item!r}')
        if source_id in source_paths:
            raise ValueError(f'出典 {source_id} が重複しています')
        source_paths[source_id] = path
    # 除外マニフェスト側が position_key をここから読むため遅延する。
    from .final_position_check import load_verified_exclusion_manifest

    return load_verified_exclusion_manifest(
        args.exclusion_manifest,
        expected_sha256=args.exclusion_manifest_sha256,
        source_paths=source_paths)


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
    pool = CandidatePool(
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

    episodes, by_combo, stopped = run_collection(
        attempt, pool.next_position, args.per_combo, args.max_tries_per_combo)
    summary = build_summary(
        by_combo, pool, stopped, per_combo=args.per_combo,
        max_tries_per_combo=args.max_tries_per_combo,
        model_path=args.model, exclude_paths=args.exclude)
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
