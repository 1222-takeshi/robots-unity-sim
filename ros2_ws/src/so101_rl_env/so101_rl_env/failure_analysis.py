"""評価ディレクトリのファネルと掴み失敗の集計。"""

import argparse
import hashlib
import json
import math
from collections import Counter
from collections.abc import Iterable, Mapping
from decimal import Decimal, ROUND_HALF_UP
from pathlib import Path
from statistics import mean, median, quantiles

from .task_registry import file_sha256, load_registry


REACH_DISTANCE_M = 0.06
SPHERE_RADIUS_M = 0.03
FORMAL_EVAL_STEP_LIMIT = 30 * 50  # 事前登録の制限時間（秒）× 制御周波数（Hz）
NEAR_RADIUS_LIMIT_M = 0.25
FAR_RADIUS_START_M = 0.32
REAR_AZIMUTH_START_DEG = 90

_FAILURE_BY_MISSED_STAGE = {
    'reach_0.06': 'reach_not_met',
    'enter_0.03': 'sphere_not_entered',
    'close_inside': 'no_close_inside',
}
_CLOSED_WITHOUT_ATTACHMENT = 'closed_without_attachment'


def funnel(episode: dict) -> dict:
    """記録された距離とイベントから、各段の成立を独立に判定する。"""
    min_dist = min(episode['trace']['dist'], default=float('inf'))
    events = episode['grasp_events']
    return {
        'reach_0.06': min_dist <= REACH_DISTANCE_M,
        'enter_0.03': min_dist <= SPHERE_RADIUS_M,
        'close_inside': any(event['dist'] <= SPHERE_RADIUS_M for event in events),
        'grasp_established': any(event['attached_after'] for event in events),
        'success': bool(episode['success']),
    }


def episode_record(episode: dict) -> dict:
    """ファネルと、掴み未成立の場合は最初の未達段に対応する失敗型を返す。"""
    stages = funnel(episode)
    failure = None
    if not stages['grasp_established']:
        failure = next(
            (kind for stage, kind in _FAILURE_BY_MISSED_STAGE.items()
             if not stages[stage]),
            _CLOSED_WITHOUT_ATTACHMENT,
        )
    return {'funnel': stages, 'grasp_failure_type': failure}


def summarize(episodes: Iterable[dict]) -> dict:
    """エピソード列から、ファネル各段と掴み失敗各型の件数を返す。"""
    stages = dict.fromkeys(
        (*_FAILURE_BY_MISSED_STAGE, 'grasp_established', 'success'), 0)
    failures = dict.fromkeys(
        (*_FAILURE_BY_MISSED_STAGE.values(), _CLOSED_WITHOUT_ATTACHMENT), 0)
    for episode in episodes:
        record = episode_record(episode)
        for stage, reached in record['funnel'].items():
            stages[stage] += reached
        failure = record['grasp_failure_type']
        if failure is not None:
            failures[failure] += 1
    return {'funnel': stages, 'grasp_failure_types': failures}


def band_of(pos) -> tuple[str, str]:
    """配置座標の XY 平面上での半径区分と方向を返す。"""
    radius = math.hypot(pos[0], pos[1])
    if radius >= FAR_RADIUS_START_M:
        band = 'far_ge_0.32'
    elif radius >= NEAR_RADIUS_LIMIT_M:
        band = 'mid_0.25_0.32'
    else:
        band = 'near_lt_0.25'
    azimuth = abs(math.degrees(math.atan2(pos[1], pos[0])))
    direction = 'rear_ge_90' if azimuth >= REAR_AZIMUTH_START_DEG else 'front_lt_90'
    return band, direction


def _task_key(task: dict) -> tuple:
    return (
        task['color'], task['zone_color'], task['template_id'],
        tuple(round(value, 9) for value in task['block_pos']),
    )


def load_floor_criteria(path: str | Path) -> dict:
    """表示専用の下限設定を読み込む。公式の合否 (official_outcome) は置き換えない。"""
    criteria = json.loads(Path(path).read_text(encoding='utf-8'))
    if not isinstance(criteria, dict) or 'default_min' not in criteria:
        raise ValueError('floor criteria must include default_min')
    return criteria


def summarize_with_tasks(
    episodes: Iterable[dict],
    tasks: Iterable[dict],
    layer_tasks: Mapping[str, Iterable[dict]] | None = None,
    floor_criteria: dict | None = None,
) -> dict:
    """タスク行の位置とエピソードの index を照合し、配置・組み合わせ・階層別に集計する。

    layer_tasks は階層名からタスク行の列への対応。指定した階層には A1 の
    summarize を適用する。floor_criteria を指定した場合の判定は表示専用で、
    公式の合否 (official_outcome) を置き換えない。
    """
    ordered_episodes = sorted(episodes, key=lambda episode: episode['index'])
    task_rows = list(tasks)
    if len(ordered_episodes) != len(task_rows):
        raise ValueError('episodes and tasks must have the same length')

    layers = {}
    layer_by_task = {}
    if layer_tasks is not None:
        layers = {name: [] for name in layer_tasks}
        for name, rows in layer_tasks.items():
            for task in rows:
                layer_by_task[_task_key(task)] = name

    combos = {}
    bands = {}
    for index, (episode, task) in enumerate(zip(ordered_episodes, task_rows)):
        if episode['index'] != index:
            raise ValueError(f"expected episode index {index}, got {episode['index']}")
        fields = ('color', 'template_id')
        if 'zone_color' in episode:
            fields += ('zone_color',)
        for field in fields:
            if episode[field] != task[field]:
                raise ValueError(
                    f'task index {index}: {field} mismatch '
                    f'({episode[field]!r} != {task[field]!r})'
                )
        if layer_tasks is not None:
            key = _task_key(task)
            if key not in layer_by_task:
                raise ValueError(f'task index {index}: no matching layer for {key!r}')
            layers[layer_by_task[key]].append(episode)

        success = bool(episode['success'])
        combo = f"{task['color']}->{task['zone_color']}"
        counts = combos.setdefault(combo, {'n': 0, 'successes': 0, 'failure_breakdown': {}})
        counts['n'] += 1
        counts['successes'] += success
        if not success:
            failures = counts['failure_breakdown']
            stage = episode['failure_stage']
            failures[stage] = failures.get(stage, 0) + 1
        for band in band_of(task['block_pos']):
            counts = bands.setdefault(band, {'n': 0, 'successes': 0})
            counts['n'] += 1
            counts['successes'] += success

    result = summarize(ordered_episodes)
    result['by_combo'] = dict(sorted(combos.items()))
    result['by_band'] = dict(sorted(bands.items()))
    if layer_tasks is not None:
        result['by_layer'] = {name: summarize(rows) for name, rows in layers.items()}
    if floor_criteria is not None:
        if 'default_min' not in floor_criteria:
            raise ValueError('floor criteria must include default_min')
        default_min = floor_criteria['default_min']
        overrides = floor_criteria.get('overrides', {})
        floors = {}
        for combo, counts in result['by_combo'].items():
            floor = overrides.get(combo, default_min)
            floors[combo] = {
                'n': counts['n'],
                'successes': counts['successes'],
                'floor': floor,
                'met': counts['successes'] >= floor,
            }
        result['combo_floors'] = floors
        result['all_floors_met'] = all(counts['met'] for counts in floors.values())
    return result


def _outcome_groups(episode: dict) -> Iterable[str]:
    if episode['success']:
        yield 'success'
    if not any(event['attached_after'] for event in episode['grasp_events']):
        yield 'grasp_failure'


def closest_distance_stats(episodes: Iterable[dict]) -> dict:
    """各エピソードの最小距離を集計する。空トレースは集計対象外。

    四分位は端点を含む線形補間で求め、1件ならその値を両四分位に使う。
    """
    distances = {'all': [], 'success': [], 'grasp_failure': []}
    for episode in episodes:
        closest = min(episode['trace']['dist'], default=None)
        if closest is not None:
            for group in ('all', *_outcome_groups(episode)):
                distances[group].append(closest)

    result = {}
    for group, values in distances.items():
        if not values:
            result[group] = None
            continue
        if len(values) == 1:
            q1 = q3 = values[0]
        else:
            q1, _, q3 = quantiles(values, method='inclusive')
        result[group] = {'median': median(values), 'q1': q1, 'q3': q3}
    return result


def closest_offset_stats(episodes: Iterable[dict]) -> dict:
    """全体の最接近時の水平・符号付き垂直ずれと、掴み失敗の球侵入未達の内訳を返す。

    同じ最小距離が複数あれば最初のステップを使い、空トレースは除く。
    """
    from so101_rl_env.failure_summary import classify_approach

    horizontal = []
    vertical = []
    breakdown = dict.fromkeys(
        ('reach_shortfall', 'horizontal_block', 'descent_block', 'both_block',
         'marginal_miss'), 0)
    for episode in episodes:
        trace = episode['trace']
        dists = trace['dist']
        if not dists:
            continue
        index = min(range(len(dists)), key=dists.__getitem__)
        dist_xy = trace['dist_xy'][index]
        dz = trace['dz'][index]
        horizontal.append(dist_xy)
        vertical.append(dz)
        if episode_record(episode)['grasp_failure_type'] == 'sphere_not_entered':
            breakdown[classify_approach(dists[index], dist_xy, dz)] += 1
    return {
        'dist_xy_median': median(horizontal) if horizontal else None,
        'dz_median': median(vertical) if vertical else None,
        'approach_breakdown': breakdown,
    }


def distance_over_time_stats(episodes: Iterable[dict]) -> dict:
    """序盤・終盤の平均距離の中央値と、全体の時間切れ件数を返す。

    400ステップ以上では先頭・末尾の各200ステップを使う。2〜399ステップ
    では中央で分割し、奇数なら後半を1ステップ長くする。1ステップなら同じ
    値を両区間に使い、空トレースは距離の集計から除く。
    """
    means = {'success': [], 'grasp_failure': []}
    timeouts = 0
    for episode in episodes:
        timeouts += episode.get('steps', 0) >= FORMAL_EVAL_STEP_LIMIT
        dists = episode['trace']['dist']
        if not dists:
            continue
        if len(dists) >= 400:
            early, late = dists[:200], dists[-200:]
        else:
            midpoint = len(dists) // 2
            early, late = dists[:midpoint] or dists, dists[midpoint:]
        window_means = mean(early), mean(late)
        for group in _outcome_groups(episode):
            means[group].append(window_means)
    result = dict.fromkeys(means)
    for group, values in means.items():
        if values:
            early, late = zip(*values)
            result[group] = {'early_mean_median': median(early), 'late_mean_median': median(late)}
    result['timeouts'] = timeouts
    return result


def close_behavior_stats(episodes: Iterable[dict]) -> dict:
    """閉じ回数の区分別中央値、全体の初回閉じ距離の中央値、抑止ステップ合計を返す。"""
    counts = {'success': [], 'grasp_failure': []}
    first_distances = []
    suppressed = 0
    for episode in episodes:
        events = episode['grasp_events']
        for group in _outcome_groups(episode):
            counts[group].append(len(events))
        if events:
            first_distances.append(events[0]['dist'])
        suppressed += episode.get('gate_suppressed_steps', 0)
    return {
        'close_count_median': {
            group: median(values) if values else None for group, values in counts.items()
        },
        'first_close_dist_median': median(first_distances) if first_distances else None,
        'gate_suppressed_steps': suppressed,
    }


def _read_hashed_json(path: Path) -> tuple[dict, str]:
    raw = path.read_bytes()
    return json.loads(raw), hashlib.sha256(raw).hexdigest()


def _load_task_set(registry_path: Path, entries: dict, set_id: str) -> tuple[list, str]:
    if set_id not in entries:
        raise ValueError(f'{registry_path}: unknown task set {set_id!r}')
    entry = entries[set_id]
    path = registry_path.parent / Path(entry['source_path']).expanduser()
    raw = path.read_bytes()
    digest = hashlib.sha256(raw).hexdigest()
    if digest != entry['sha256']:
        raise ValueError(f'{path}: registry sha256 mismatch for {set_id!r}')
    rows = json.loads(raw)['tasks']
    if not isinstance(rows, list) or len(rows) != entry['count']:
        raise ValueError(f'{path}: registry count mismatch for {set_id!r}')
    return rows, digest


def _load_result(eval_dir: Path, relative_path: str, input_hashes: dict,
                 tasks_sha256: str | None = None) -> tuple[dict, list]:
    path = eval_dir / relative_path
    result, digest = _read_hashed_json(path)
    summary = result['summary']
    if tasks_sha256 is not None:
        observed = summary.get('provenance', {}).get('tasks_sha256')
        if observed != tasks_sha256:
            raise ValueError(
                f'{path}: tasks_sha256 mismatch (expected {tasks_sha256}, got {observed})')
    input_hashes[relative_path] = digest
    return summary, result['results']


def _failure_breakdown(episodes: Iterable[dict]) -> dict:
    return dict(Counter(episode['failure_stage'] for episode in episodes
                        if not episode['success']))


def _counts(aggregate: dict) -> dict:
    """掴み成立と排他的な掴み失敗型から、集計対象の全件数を復元する。"""
    stages = aggregate['funnel']
    return {
        'n': stages['grasp_established'] + sum(aggregate['grasp_failure_types'].values()),
        'successes': stages['success'],
    }


def _checkpoint(summary: dict) -> str | None:
    return summary.get('provenance', {}).get('checkpoint') or summary.get('checkpoint')


def _checkpoint_step(checkpoint: str | None) -> int | None:
    if checkpoint:
        for part in reversed(Path(checkpoint).parts):
            if part.isdecimal():
                return int(part)
    return None


def build_analysis(
    eval_dir: str | Path,
    registry: str | Path,
    main_set: str,
    layer_sets: Mapping[str, str],
    contrast_set: str | None = None,
    floor_criteria: str | Path | None = None,
) -> dict:
    """台帳と評価結果を照合し、評価ディレクトリ全体の集計を返す。

    台帳の相対パスは台帳ファイルの親ディレクトリを基準に解決する。
    """
    if set(layer_sets) != {'L1', 'L2', 'L3'}:
        raise ValueError('layer sets must specify L1, L2 and L3 exactly once')
    eval_dir = Path(eval_dir).expanduser()
    registry_path = Path(registry).expanduser()
    entries = load_registry(registry_path)['task_sets']
    has_contrast = (eval_dir / 'contrast/result.json').is_file()
    if has_contrast and contrast_set is None:
        raise ValueError('contrast/result.json requires --contrast-set')

    set_ids = [main_set, *layer_sets.values()]
    if has_contrast:
        set_ids.append(contrast_set)
    task_sets = {
        set_id: _load_task_set(registry_path, entries, set_id)
        for set_id in dict.fromkeys(set_ids)
    }
    eval_hashes = {}
    input_hashes = {
        'registry': file_sha256(registry_path),
        'task_sets': {set_id: digest for set_id, (_, digest) in task_sets.items()},
        'floor_criteria': None,
        'eval_files': eval_hashes,
    }
    criteria = None
    if floor_criteria is not None:
        criteria_path = Path(floor_criteria).expanduser()
        criteria = load_floor_criteria(criteria_path)
        input_hashes['floor_criteria'] = file_sha256(criteria_path)

    main_tasks, main_digest = task_sets[main_set]
    layer_tasks = {name: task_sets[set_id][0] for name, set_id in layer_sets.items()}
    summary, episodes = _load_result(eval_dir, 'formal/result.json', eval_hashes, main_digest)
    formal = summarize_with_tasks(episodes, main_tasks, layer_tasks, criteria)
    for aggregate in formal['by_layer'].values():
        aggregate.update(_counts(aggregate))
    checkpoint = _checkpoint(summary)
    grasp_count = formal['funnel']['grasp_established']
    formal.update(
        _counts(formal),
        checkpoint=checkpoint,
        official_outcome=summary.get('official_outcome'),
        formal_qualification=summary.get('formal_qualification'),
        failure_breakdown=_failure_breakdown(episodes),
        grasp_to_success_rate=formal['funnel']['success'] / grasp_count if grasp_count else None,
        closest_distance=closest_distance_stats(episodes),
        closest_offset=closest_offset_stats(episodes),
        distance_over_time=distance_over_time_stats(episodes),
        close_behavior=close_behavior_stats(episodes),
    )
    del episodes

    points = []
    l1_tasks, l1_digest = task_sets[layer_sets['L1']]
    for path in eval_dir.glob('intermediate_*/result.json'):
        suffix = path.parent.name.removeprefix('intermediate_')
        if not suffix.isdecimal():
            continue
        source = path.relative_to(eval_dir).as_posix()
        summary, episodes = _load_result(eval_dir, source, eval_hashes, l1_digest)
        aggregate = summarize_with_tasks(episodes, l1_tasks)
        points.append({
            'step': int(suffix), 'checkpoint': _checkpoint(summary),
            'source': source, **_counts(aggregate),
        })
        del episodes
    has_intermediate = bool(points)
    points.append({
        'step': _checkpoint_step(checkpoint), 'checkpoint': checkpoint,
        'source': 'formal/result.json', **_counts(formal['by_layer']['L1']),
    })
    points.sort(key=lambda point: (point['step'] is None, point['step'] or 0, point['source']))

    contrast = None
    if has_contrast:
        tasks, digest = task_sets[contrast_set]
        _, episodes = _load_result(eval_dir, 'contrast/result.json', eval_hashes, digest)
        contrast = summarize_with_tasks(episodes, tasks)
        contrast.update(_counts(contrast), failure_breakdown=_failure_breakdown(episodes))
        del episodes

    english_ref = None
    if (eval_dir / 'english_ref/result.json').is_file():
        _, episodes = _load_result(eval_dir, 'english_ref/result.json', eval_hashes)
        english_ref = {
            'funnel': summarize(episodes)['funnel'],
            'failure_breakdown': _failure_breakdown(episodes),
        }

    safety_record = None
    if (eval_dir / 'safety_record.json').is_file():
        safety_record, eval_hashes['safety_record.json'] = _read_hashed_json(
            eval_dir / 'safety_record.json')

    return {
        'schema_version': 1,
        'thresholds': {
            'reach_distance_m': REACH_DISTANCE_M,
            'sphere_radius_m': SPHERE_RADIUS_M,
            'step_limit': FORMAL_EVAL_STEP_LIMIT,
            'near_radius_limit_m': NEAR_RADIUS_LIMIT_M,
            'far_radius_start_m': FAR_RADIUS_START_M,
            'rear_azimuth_start_deg': REAR_AZIMUTH_START_DEG,
        },
        'input_sha256': input_hashes,
        'formal_task_sets': {'main': main_set, 'by_layer': dict(layer_sets)},
        'formal': formal,
        'learning_curve': {
            'layer': 'L1', 'record_only': True,
            'has_intermediate': has_intermediate, 'points': points,
        },
        'contrast': contrast,
        'english_ref': english_ref,
        'safety_record': safety_record,
    }


def _success_comparison(previous: Mapping, current: Mapping) -> dict:
    def metrics(counts):
        n, successes = counts.get('n', 0), counts.get('successes', 0)
        rate = Decimal(successes) / n if n else None
        return {'n': n, 'successes': successes,
                'success_rate': float(rate) if rate is not None else None}, rate

    before, before_rate = metrics(previous)
    after, after_rate = metrics(current)
    return {
        'previous': before,
        'current': after,
        'delta': {
            'n': after['n'] - before['n'],
            'successes': after['successes'] - before['successes'],
            'success_rate_pp': (float((after_rate - before_rate) * 100)
                                if before_rate is not None and after_rate is not None else None),
        },
    }


def compare_rounds(previous: Mapping, current: Mapping) -> dict:
    """前回と今回の集計差を返す。差は今回 − 前回、成功率差はポイント単位。"""
    before, after = previous['formal'], current['formal']

    def task_hashes(analysis, layer):
        hashes = analysis.get('input_sha256', {}).get('task_sets', {})
        roles = analysis.get('formal_task_sets')
        if roles is None:
            # 旧形式には役割への対応がないため、記録済みの候補すべてを使う。
            return set(hashes.values())
        set_id = roles['main'] if layer is None else roles['by_layer'].get(layer)
        return {hashes[set_id]} if set_id in hashes else set()

    def task_set_changed(layer=None):
        old_hashes, new_hashes = task_hashes(previous, layer), task_hashes(current, layer)
        if not old_hashes or not new_hashes:
            return None
        if old_hashes.isdisjoint(new_hashes):
            return True
        return False if len(old_hashes | new_hashes) == 1 else None

    def compare_group(group, compare):
        old, new = before.get(group, {}), after.get(group, {})
        return {key: compare(old, new, key) for key in sorted(old.keys() | new.keys())}

    def compare_count(old, new, key):
        earlier, later = old.get(key, 0), new.get(key, 0)
        return {'previous': earlier, 'current': later, 'delta': later - earlier}

    def compare_layer(old, new, key):
        return {**_success_comparison(old.get(key, {}), new.get(key, {})),
                'task_set_changed': task_set_changed(key)}

    return {
        'overall': {**_success_comparison(before, after), 'task_set_changed': task_set_changed()},
        'by_layer': compare_group('by_layer', compare_layer),
        'funnel': compare_group('funnel', compare_count),
        'grasp_failure_types': compare_group('grasp_failure_types', compare_count),
        'by_band': compare_group(
            'by_band', lambda old, new, key: _success_comparison(old.get(key, {}), new.get(key, {}))),
    }


_FUNNEL_LABELS = {
    'reach_0.06': '到達（0.06 m以内）',
    'enter_0.03': '球侵入（0.03 m以内）',
    'close_inside': '球内閉',
    'grasp_established': '掴み成立',
    'success': '成功',
}
_GRASP_FAILURE_LABELS = {
    'reach_not_met': '到達未達',
    'sphere_not_entered': '球侵入未達',
    'no_close_inside': '球内閉なし',
    'closed_without_attachment': '閉じたが付着せず',
}


def _markdown_table(headers, rows) -> list[str]:
    def row(cells):
        return '| ' + ' | '.join(str(cell) for cell in cells) + ' |'

    return [row(headers), row(['---'] * len(headers)), *(row(cells) for cells in rows)]


def _markdown_percent(rate: float) -> str:
    percent = (Decimal(str(rate)) * 100).quantize(Decimal('0.1'), rounding=ROUND_HALF_UP)
    return f'{percent}%'


def _markdown_counts(counts: Mapping) -> tuple[str, str]:
    n, successes = counts['n'], counts['successes']
    return f'{successes}/{n}', _markdown_percent(successes / n) if n else '—'


def _markdown_breakdown(counts: Mapping) -> str:
    return '・'.join(f'{name} {count:,}件' for name, count in counts.items()) or '—'


def _markdown_distance(value: float | None) -> str:
    return '—' if value is None else f'{value:.4f}'


def _checkpoint_label(point: Mapping) -> str:
    step = point.get('step')
    label = f'{step:06d}' if step is not None else point.get('checkpoint') or '—'
    return label + '（最終）' if point.get('source') == 'formal/result.json' else label


def _markdown_points(points: float | None) -> str:
    if points is None:
        return '—'
    rounded = Decimal(str(points)).quantize(Decimal('0.1'), rounding=ROUND_HALF_UP)
    return f'{rounded or abs(rounded):+.1f}ポイント'


def _markdown_success_delta(delta: Mapping) -> str:
    return f"{delta['successes']:+d}／{delta['n']:+d}、{_markdown_points(delta['success_rate_pp'])}"


def _round_comparison_tables(diff: Mapping, groups: Iterable[str]) -> list[str]:
    note = '別のタスク集（タスク単位の対応比較は不可）'
    group_labels = {
        'overall': '全体', 'by_layer': '階層別', 'funnel': 'ファネル',
        'grasp_failure_types': 'grasp 失敗の型', 'by_band': '配置区分別',
    }
    lines = []
    for group in groups:
        entries = diff[group] if group != 'overall' else {'全体': diff[group]}
        if not entries:
            continue
        rows = []
        if group in ('funnel', 'grasp_failure_types'):
            labels = _FUNNEL_LABELS if group == 'funnel' else _GRASP_FAILURE_LABELS
            headers = ('項目', '前（件数）', '今（件数）', '差（件数）', '注記')
            for key in dict.fromkeys([*labels, *entries]):
                if key in entries:
                    entry = entries[key]
                    rows.append((labels.get(key, key), entry['previous'], entry['current'],
                                 f"{entry['delta']:+d}",
                                 note if diff['overall']['task_set_changed'] else ''))
        else:
            headers = ('項目', '前（成功数／件数、成功率）', '今（成功数／件数、成功率）',
                       '差（成功数／件数、成功率）', '注記')
            for key, entry in entries.items():
                changed = (entry['task_set_changed'] if group != 'by_band'
                           else diff['overall']['task_set_changed'])
                rows.append((key, '、'.join(_markdown_counts(entry['previous'])),
                             '、'.join(_markdown_counts(entry['current'])),
                             _markdown_success_delta(entry['delta']), note if changed else ''))
        lines.extend([f"### {group_labels[group]}", '', *_markdown_table(headers, rows), ''])
    return lines


def render_next_round_skeleton(analysis: Mapping, registration: Mapping | None = None) -> str:
    """集計と登録済み条件から、次ラウンド案の記入用 Markdown を生成する。"""
    formal = analysis['formal']
    lines = ['# 次ラウンド案の骨子', '', '## 結果の要約', '']
    curve = analysis.get('learning_curve', {})
    points = curve.get('points', [])
    if points:
        lines.extend(['### 学習曲線', '', '記録のみ', '', *_markdown_table(
            ('チェックポイント', f"{curve.get('layer', '')} 成功数／件数".strip(), '成功率'),
            [(_checkpoint_label(point), *_markdown_counts(point)) for point in points],
        ), ''])
    if len(points) > 1:
        lines.extend(['### 学習曲線の区間差', '', *_markdown_table(
            ('区間', '差（成功数／件数、成功率）'),
            [(f'{_checkpoint_label(before)} → {_checkpoint_label(after)}',
              _markdown_success_delta(_success_comparison(before, after)['delta']))
             for before, after in zip(points, points[1:])],
        ), ''])
    if 'previous_round_diff' in analysis:
        lines.extend(_round_comparison_tables(analysis['previous_round_diff'], ('funnel', 'by_band')))

    types = formal.get('grasp_failure_types', {})
    lines.extend(['### grasp 失敗の型（件数順）', '', *_markdown_table(
        ('型', '件数'), [(_GRASP_FAILURE_LABELS.get(key, key), count)
                      for key, count in sorted(types.items(), key=lambda item: (-item[1], item[0]))],
    ), ''])
    if 'combo_floors' in formal:
        lines.extend(['### フロア未達の組み合わせ', ''])
        lines.extend(f"- {combo} {counts['successes']}/{counts['n']}（下限 {counts['floor']}）"
                     for combo, counts in sorted(formal['combo_floors'].items()) if not counts['met'])
        lines.append('')

    lines.extend(['## 切り分け案', '', '## 変更点の候補', '', '## 維持する条件', ''])
    if registration is not None:
        quoted = json.dumps({key: registration[key] for key in ('conditions', 'pass_line')},
                            ensure_ascii=False, indent=2)
        lines.extend(['> ```json', *(f'> {line}' for line in quoted.splitlines()), '> ```', ''])
    lines.extend(['## 事前登録が要る変更', '', '## 実施の分割', ''])
    return '\n'.join(lines) + '\n'


def render_markdown(analysis: Mapping) -> str:
    """analysis.json と同じ構造の集計から、数値と分類の下書きを生成する。"""
    formal = analysis['formal']
    lines = ['# 失敗分析の下書き', '', 'この下書きは数値と分類のみ。解釈は人が記入する']

    def section(title, body):
        lines.extend(['', f'## {title}', '', *body, '', '### 読み取り（人が記入）'])

    counts, rate = _markdown_counts(formal)
    overview = [f'- 全体の成功数／件数 {counts}（{rate}）']
    for name, value in (
        ('official_outcome', formal.get('official_outcome')),
        ('formal_qualification', formal.get('formal_qualification')),
        ('安全確認', analysis.get('safety_record')),
    ):
        if value is not None:
            overview.append(f'- {name} `{json.dumps(value, ensure_ascii=False)}`')
    section('概要', overview)

    stages = formal.get('funnel', {})
    if stages:
        rows = []
        previous = formal['n']
        for key, label in _FUNNEL_LABELS.items():
            if key in stages:
                count = stages[key]
                rows.append((label, f'{count:,}', f'{previous - count:,}'))
                previous = count
        section('ファネル', _markdown_table(('段', '件数', '前段との差（前段 − 当段）'),
                                          [('全体', f"{formal['n']:,}", '—'), *rows]))

    failures = []
    if 'failure_breakdown' in formal:
        failures.append(f"- 失敗段階の内訳 {_markdown_breakdown(formal['failure_breakdown'])}")
    conversion = formal.get('grasp_to_success_rate')
    if conversion is not None:
        fraction = f"（{stages['success']}/{stages['grasp_established']}）" if stages else ''
        failures.append(f'- 掴み成立後の転換率 {_markdown_percent(conversion)}{fraction}')
    if failures:
        section('失敗段階の内訳と掴んだ後の転換率', failures)

    if 'grasp_failure_types' in formal:
        section('grasp 失敗の型', _markdown_table(('型', '件数'), [
            (label, formal['grasp_failure_types'].get(key, 0))
            for key, label in _GRASP_FAILURE_LABELS.items()
        ]))

    closest = []
    distances = formal.get('closest_distance')
    if distances:
        closest.extend(_markdown_table(('区分', '中央値（m）', '第1四分位（m）', '第3四分位（m）'), [
            (group, *(_markdown_distance((stats or {}).get(key)) for key in ('median', 'q1', 'q3')))
            for group, stats in distances.items()
        ]))
    offsets = formal.get('closest_offset')
    if offsets:
        if closest:
            closest.append('')
        for key, label in (('dist_xy_median', '水平'), ('dz_median', '垂直（符号付き）')):
            if key in offsets:
                closest.append(f'- 最接近時の{label}ずれの中央値 {_markdown_distance(offsets[key])} m')
        if 'approach_breakdown' in offsets:
            closest.append(f"- 接近分類の内訳 {_markdown_breakdown(offsets['approach_breakdown'])}")
    if closest:
        section('最接近距離と最接近時のずれ', closest)

    behavior = []
    time = formal.get('distance_over_time')
    if time:
        rows = [
            (group, *(_markdown_distance((stats or {}).get(key))
                      for key in ('early_mean_median', 'late_mean_median')))
            for group, stats in time.items() if group != 'timeouts'
        ]
        if rows:
            behavior.extend(_markdown_table(
                ('区分', '序盤の平均距離の中央値（m）', '終盤の平均距離の中央値（m）'), rows))
            behavior.append('')
        if 'timeouts' in time:
            behavior.append(f"- 時間切れ {time['timeouts']:,}件")
    close = formal.get('close_behavior')
    if close:
        for group, count in close.get('close_count_median', {}).items():
            value = '—' if count is None else f'{count:,g}回'
            behavior.append(f'- 閉じイベント回数の中央値（{group}） {value}')
        if 'first_close_dist_median' in close:
            value = _markdown_distance(close['first_close_dist_median'])
            behavior.append(f'- 最初の閉じ距離の中央値 {value} m')
        if 'gate_suppressed_steps' in close:
            behavior.append(f"- ゲート抑止ステップ数 {close['gate_suppressed_steps']:,}")
    if behavior:
        section('時間変化と閉じの挙動', behavior)

    bands = formal.get('by_band')
    if bands:
        headers = ['区分', '成功数／件数', '成功率']
        has_types = any('grasp_failure_types' in counts for counts in bands.values())
        if has_types:
            headers.append('grasp 失敗の型')
        rows = []
        for band, counts in bands.items():
            row = [band, *_markdown_counts(counts)]
            if has_types:
                row.append(_markdown_breakdown(counts.get('grasp_failure_types', {})))
            rows.append(row)
        section('配置区分別', _markdown_table(headers, rows))

    combos = formal.get('by_combo')
    floors = formal.get('combo_floors')
    if combos or floors:
        headers = ['組み合わせ', '成功数／件数', '成功率']
        if floors:
            headers.extend(['下限', '達否'])
        rows = []
        for combo, counts in (combos or floors).items():
            row = [combo, *_markdown_counts(counts)]
            if floors:
                floor = floors.get(combo)
                row.extend((floor['floor'], '達成' if floor['met'] else '未達') if floor
                           else ('—', '—'))
            rows.append(row)
        section('組み合わせ別とフロア' if floors else '組み合わせ別',
                _markdown_table(headers, rows))

    layers = formal.get('by_layer')
    if layers:
        keys = [key for key in _FUNNEL_LABELS
                if any(key in counts.get('funnel', {}) for counts in layers.values())]
        section('階層別', _markdown_table(
            ('階層', '成功数／件数', '成功率', *(_FUNNEL_LABELS[key] for key in keys)),
            [(layer, *_markdown_counts(counts),
              *(counts.get('funnel', {}).get(key, '—') for key in keys))
             for layer, counts in layers.items()],
        ))

    curve = analysis.get('learning_curve')
    if curve and curve.get('points'):
        rows = [(_checkpoint_label(point), *_markdown_counts(point)) for point in curve['points']]
        layer = curve.get('layer', '')
        section('学習曲線', ['記録のみ', '', *_markdown_table(
            ('チェックポイント', f'{layer} 成功数／件数'.strip(), '成功率'), rows)])

    reference = []
    for key, label in (('contrast', '対照'), ('english_ref', '英語参考')):
        result = analysis.get(key)
        if result:
            if reference:
                reference.append('')
            reference.extend([f'### {label}', ''])
            if 'n' in result and 'successes' in result:
                counts, rate = _markdown_counts(result)
                reference.append(f'- 成功数／件数 {counts}（{rate}）')
            if 'funnel' in result:
                counts = {_FUNNEL_LABELS[stage]: count for stage, count in result['funnel'].items()}
                reference.append(f'- ファネル {_markdown_breakdown(counts)}')
            if 'failure_breakdown' in result:
                reference.append(f"- 失敗段階の内訳 {_markdown_breakdown(result['failure_breakdown'])}")
    if reference:
        section('対照・参考実行', reference)

    if 'previous_round_diff' in analysis:
        diff = analysis['previous_round_diff']
        section('前ラウンド差分', _round_comparison_tables(
            diff, ('overall', 'by_layer', 'funnel', 'grasp_failure_types', 'by_band'))[:-1])

    return '\n'.join(lines) + '\n\n'


def main(argv: list[str] | None = None) -> int:
    """分析を組み立て、指定された JSON や Markdown ファイルに保存する。"""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--eval-dir', required=True)
    parser.add_argument('--registry', required=True)
    parser.add_argument('--main-set', required=True)
    parser.add_argument('--layer', action='append', required=True, metavar='LAYER=SET_ID')
    parser.add_argument('--contrast-set')
    parser.add_argument('--floor-criteria')
    parser.add_argument('--out-json')
    parser.add_argument('--out-md')
    parser.add_argument('--previous')
    parser.add_argument('--skeleton-out')
    parser.add_argument('--registration')
    args = parser.parse_args(argv)
    if args.out_json is None and args.out_md is None and args.skeleton_out is None:
        parser.error('specify --out-json, --out-md or --skeleton-out')

    layer_sets = {}
    for entry in args.layer:
        layer, separator, set_id = entry.partition('=')
        if not separator or not set_id or layer in layer_sets:
            parser.error(f'invalid or duplicate --layer {entry!r}')
        layer_sets[layer] = set_id
    try:
        analysis = build_analysis(
            args.eval_dir, args.registry, args.main_set, layer_sets,
            args.contrast_set, args.floor_criteria,
        )
        if args.previous is not None:
            previous, digest = _read_hashed_json(Path(args.previous).expanduser())
            analysis['previous_round_diff'] = compare_rounds(previous, analysis)
            analysis['input_sha256']['previous_analysis'] = digest
        if args.skeleton_out is not None:
            registration = None
            if args.registration is not None:
                registration, _ = _read_hashed_json(Path(args.registration).expanduser())
            Path(args.skeleton_out).expanduser().write_text(
                render_next_round_skeleton(analysis, registration), encoding='utf-8')
        if args.out_json is not None:
            Path(args.out_json).expanduser().write_text(
                json.dumps(analysis, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
        if args.out_md is not None:
            Path(args.out_md).expanduser().write_text(render_markdown(analysis), encoding='utf-8')
    except (OSError, ValueError, KeyError, TypeError) as exc:
        parser.exit(1, f'{parser.prog}: {exc}\n')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
