"""バッチ評価の集計と、基準バッチとの比較を行う。"""

import argparse
import csv
import json
import os
from collections import Counter, defaultdict
from contextlib import contextmanager
from pathlib import Path
from statistics import mean, stdev
from tempfile import NamedTemporaryFile

from . import failure_summary
from .eval_records import (
    batch_lock,
    normalize_diagnostic_output,
    normalize_formal_output,
    read_json,
)

_ROW_FIELDS = (
    'row_key', 'run_id', 'train_seed', 'step', 'purpose', 'task_set_id',
    'tasks_sha256', 'n_planned',
)
_CONDITIONS = ('entry', 'n_action_steps', 'dataset_root', 'dataset_repo_id', 'checkpoint')
_RESULT_FIELDS = ('successes', 'episodes', 'rate')
_RAW_ERRORS = (OSError, ValueError, KeyError, TypeError, AttributeError)


def load_batch(batch_dir):
    """計画行に評価記録と表示状態を付け、計画順で返す。"""
    batch_dir = Path(batch_dir).expanduser()
    plan = read_json(batch_dir / 'plan.json')
    rows = []
    for row in plan['rows']:
        result_ref = Path('rows') / row['row_key'] / 'eval_record.json'
        try:
            record = read_json(batch_dir / result_ref)
        except FileNotFoundError:
            record = None

        if record is None:
            state = 'not_started'
        elif record['gate_state'] in ('stopped', 'pending'):
            state = 'gate_' + record['gate_state']
        else:
            state = record['execution_state']
        rows.append(dict(row, record=record, display_state=state,
                         result_ref=result_ref.as_posix()))
    return dict(plan, rows=rows)


def _seed_row(row, reference=None):
    record = row['record'] or {}
    n_done = record.get('n_done')
    successes = record.get('successes')
    state = row['display_state']
    rate = successes / n_done if state == 'completed' and n_done else None
    if reference is not None:
        reference = {
            'successes': reference['successes'],
            'episodes': reference['episodes'],
            'diff': (rate - reference['successes'] / reference['episodes']
                     if rate is not None and reference['episodes'] else None),
            'evidence_strength': reference['evidence_strength'],
            'source': reference['source'],
        }
    return {
        **{key: row[key] for key in _ROW_FIELDS},
        'state': state, 'n_done': n_done, 'successes': successes, 'rate': rate,
        'reference': reference, 'result_ref': row['result_ref'],
    }


def _group_rows(rows):
    groups = defaultdict(list)
    for row in rows:
        groups[row['purpose'], row['task_set_id']].append(row)
    return groups


def _aggregate(key, rows):
    completed = [row for row in rows if row['state'] == 'completed']
    by_seed = defaultdict(list)
    for row in completed:
        seed_rates = by_seed[row['train_seed']]
        if row['rate'] is not None:
            seed_rates.append(row['rate'])
    # 同じ種の複数ステップがあっても、種ごとの重みを揃える。
    rates = [mean(values) for values in by_seed.values() if values]
    return {
        'purpose': key[0], 'task_set_id': key[1],
        'n_seeds_completed': len(by_seed),
        'n_seeds_planned': len({row['train_seed'] for row in rows}),
        'seed_rates': [
            {'train_seed': row['train_seed'], 'successes': row['successes'],
             'episodes': row['n_done'], 'rate': row['rate']}
            for row in completed
        ],
        'mean': mean(rates) if rates else None,
        'min': min(rates, default=None),
        'max': max(rates, default=None),
        'sample_sd': stdev(rates) if len(rates) >= 3 else None,
        'guard': 'comparable' if len(by_seed) >= 3 else 'reference_only',
    }


def _raw_path(batch_dir, row):
    # バッチを移動しても、行ディレクトリにある生出力を参照できる。
    return Path(batch_dir).expanduser() / Path(row['result_ref']).with_name('raw.json')


def _funnel(batch_dir, row):
    result = {'row_key': row['row_key'], 'funnel': None}
    try:
        records, _ = failure_summary.load_episode_records(_raw_path(batch_dir, row))
        if not records:
            return dict(result, reason='no_episodes')
        stats = failure_summary.summarize(records)
    except _RAW_ERRORS as exc:
        return dict(result, reason=type(exc).__name__)
    return dict(result, funnel=stats['funnel'], episodes=stats['episodes'],
                mean_steps=stats['mean_steps'])


def _task_list(batch_dir, row):
    normalizer = (normalize_diagnostic_output if row['entry'] == 'diagnostic'
                  else normalize_formal_output)
    return normalizer(read_json(_raw_path(batch_dir, row)))['tasks']


def _combinations(batch_dir, row):
    """対象色 × 指定置き場色の組み合わせごとに成否を集計する。

    zone_color が無いタスクは同色指定（zone_color = color）として扱う。
    """
    result = {'row_key': row['row_key'], 'combinations': None}
    try:
        tasks = _task_list(batch_dir, row)
        if not tasks:
            return dict(result, reason='no_tasks')
        pairs = [(task['color'], task.get('zone_color', task['color']), task)
                 for task in tasks]
    except _RAW_ERRORS as exc:
        return dict(result, reason=type(exc).__name__)
    combos = {}
    for color, zone_color, task in sorted(pairs, key=lambda item: item[:2]):
        combo = combos.setdefault(f'{color}->{zone_color}', {
            'color': color, 'zone_color': zone_color,
            'same_color': color == zone_color,
            'episodes': 0, 'successes': 0, 'success_rate': 0.0,
            'failure_breakdown': {},
        })
        combo['episodes'] += 1
        if task['success']:
            combo['successes'] += 1
        else:
            stage = task['failure_stage']
            combo['failure_breakdown'][stage] = (
                combo['failure_breakdown'].get(stage, 0) + 1)
    for combo in combos.values():
        combo['success_rate'] = combo['successes'] / combo['episodes']
    return dict(result, combinations=combos)


def summarize_batch(batch_dir, reference=None):
    """行別の結果、群別の統計、診断ファネルを集計する。"""
    batch = load_batch(batch_dir)
    references = (reference or {}).get('rows', {})
    seed_rows = [_seed_row(row, references.get(row['row_key']))
                 for row in batch['rows']]
    groups = _group_rows(seed_rows)
    return {
        'batch_id': batch['batch_id'], 'registration_ref': batch['registration_ref'],
        'seed_rows': seed_rows,
        'aggregates': [_aggregate(key, groups[key]) for key in sorted(groups)],
        'funnel': [_funnel(batch_dir, row) for row in batch['rows']
                   if row['entry'] in {'diagnostic', 'image'}
                   and row['display_state'] == 'completed'],
        'combinations': [_combinations(batch_dir, row) for row in batch['rows']
                         if row['display_state'] == 'completed'],
    }


@contextmanager
def _atomic_output(path):
    """同じディレクトリに書き終えてから出力先を置換する。"""
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp_path = None
    try:
        with NamedTemporaryFile(mode='w', encoding='utf-8', newline='',
                                dir=path.parent, delete=False) as output:
            tmp_path = Path(output.name)
            yield output
        os.replace(tmp_path, path)
    finally:
        if tmp_path is not None:
            tmp_path.unlink(missing_ok=True)


def _write_json(path, data):
    # 構築時のキー順を保ち、ファネルも既存の段階順で保存する。
    with _atomic_output(path) as output:
        json.dump(data, output, indent=2, ensure_ascii=False)
        output.write('\n')


def _write_csv(path, fields, rows):
    with _atomic_output(path) as output:
        writer = csv.writer(output, lineterminator='\n')
        writer.writerow(fields)
        writer.writerows(rows)


def _write_markdown(path, sections):
    with _atomic_output(path) as output:
        output.write('\n\n'.join(sections) + '\n')


def _table(headers, rows):
    def line(values):
        cells = (str(value).replace('|', r'\|').replace('\n', '<br>')
                 if value is not None else '' for value in values)
        return '| ' + ' | '.join(cells) + ' |'

    return '\n'.join([line(headers), line(['---'] * len(headers)),
                      *(line(row) for row in rows)])


def _mean_steps(batch_dir, row):
    try:
        raw = read_json(_raw_path(batch_dir, row))
        value = (raw.get('summary') or {}).get('mean_steps')
        if value is not None:
            return value
        steps = [task['steps'] for task in raw['results']]
        return mean(steps) if steps else None
    except _RAW_ERRORS:
        return None


def _result(row):
    return row['successes'], row['n_done'], row['rate']


def _signed(value):
    return f'{value:+.6f}' if value is not None else None


def _development_rows(summary):
    for row in summary['seed_rows']:
        if row['purpose'] == 'development' and row['state'] == 'completed':
            yield ('seed', row['train_seed'], row['run_id'], row['step'], *_result(row))
    for group in summary['aggregates']:
        if group['purpose'] == 'development' and group['n_seeds_completed']:
            for kind in ('mean', 'min', 'max'):
                yield (kind, None, None, None, None, None, group[kind])


def write_summary(batch_dir, summary):
    """集計 JSON、表と図用の CSV、Markdown レポートを書く。"""
    batch_dir = Path(batch_dir).expanduser()
    rows = summary['seed_rows']
    funnels = {item['row_key']: item for item in summary['funnel'] if item['funnel']}
    combinations = [
        (item['row_key'], key, combo)
        for item in summary['combinations'] if item['combinations']
        for key, combo in item['combinations'].items()
    ]
    figures = batch_dir / 'figures'
    _write_json(batch_dir / 'summary.json', summary)

    def csv_rows():
        for row in rows:
            diagnostic = funnels.get(row['row_key'], {})
            stages = diagnostic.get('funnel', {})
            steps = diagnostic.get('mean_steps')
            if steps is None:
                steps = _mean_steps(batch_dir, row)
            yield (
                *(row[key] for key in _ROW_FIELDS[:5]), row['state'], *_result(row),
                stages.get('grasped'), stages.get('task_success'), stages.get('grasped'),
                steps,
            )

    _write_csv(batch_dir / 'summary.csv',
               (*_ROW_FIELDS[:5], 'state', *_RESULT_FIELDS, 'grasped',
                'conversion_num', 'conversion_den', 'mean_steps'), csv_rows())
    _write_csv(figures / 'dev_by_seed.csv',
               ('kind', 'train_seed', 'run_id', 'step', *_RESULT_FIELDS),
               _development_rows(summary))
    fixed = sorted((row for row in rows if row['purpose'] == 'fixed_diagnostic'
                    and row['state'] == 'completed'), key=lambda row: row['step'])
    _write_csv(figures / 'fixed_by_step.csv', ('run_id', 'step', *_RESULT_FIELDS),
               ((row['run_id'], row['step'], *_result(row)) for row in fixed))
    _write_csv(figures / 'funnel.csv', ('row_key', 'stage', 'count', 'episodes'),
               ((item['row_key'], stage, count, item['episodes'])
                for item in funnels.values() for stage, count in item['funnel'].items()))
    _write_csv(figures / 'combinations.csv',
               ('row_key', 'combination', 'color', 'zone_color', 'same_color',
                'episodes', 'successes', 'success_rate', 'failure_breakdown'),
               ((row_key, key, combo['color'], combo['zone_color'], combo['same_color'],
                 combo['episodes'], combo['successes'], combo['success_rate'],
                 json.dumps(combo['failure_breakdown'], sort_keys=True,
                            ensure_ascii=False))
                for row_key, key, combo in combinations))

    batch = load_batch(batch_dir)
    wall_time = sum((row['record'] or {}).get('wall_time_s') or 0
                    for row in batch['rows'])
    artifacts = ('summary.json', 'summary.csv', 'figures/dev_by_seed.csv',
                 'figures/fixed_by_step.csv', 'figures/funnel.csv',
                 'figures/combinations.csv')
    sections = [
        '# バッチ評価の集計',
        _table(('バッチ ID', '登録参照', '合計所要時間（秒）'),
               [(summary['batch_id'], summary['registration_ref'], wall_time)]),
        '## 行別結果',
        _table(('行', '状態', '成功数', '実施数', '成功率', '記録'),
               ((row['row_key'], row['state'], *_result(row),
                 f"[評価記録]({row['result_ref']})" if row['state'] != 'not_started'
                 else None) for row in rows)),
        '## 群別集計',
        _table(('用途', 'タスク集合', '完了種数', '計画種数', '平均', '最小', '最大',
                '標本標準偏差', 'guard'),
               ((group['purpose'], group['task_set_id'], group['n_seeds_completed'],
                 group['n_seeds_planned'], group['mean'], group['min'], group['max'],
                 group['sample_sd'], group['guard']) for group in summary['aggregates'])),
        '## 組み合わせ別集計',
        _table(('行', '組み合わせ', '同色／異色', '件数', '成功数', '成功率'),
               ((row_key, key, '同色' if combo['same_color'] else '異色',
                 combo['episodes'], combo['successes'], combo['success_rate'])
                for row_key, key, combo in combinations)),
    ]
    references = [(row['row_key'], row['reference']) for row in rows if row['reference']]
    if references:
        sections.extend([
            '## 参照との差分',
            _table(('行', '参照成功数', '参照実施数', '成功率の差', '根拠の強さ', '出典'),
                   ((key, ref['successes'], ref['episodes'], _signed(ref['diff']),
                     ref['evidence_strength'], ref['source']) for key, ref in references)),
        ])
    sections.extend(['## 成果物',
                     _table(('ファイル',), [(f'[{path}]({path})',) for path in artifacts])])
    _write_markdown(batch_dir / 'report.md', sections)


def _row_key(row):
    return row['purpose'], row['task_set_id'], row['train_seed'], row['step']


def _index_rows(rows):
    indexed = {}
    for row in rows:
        key = _row_key(row)
        if key in indexed:
            raise ValueError(f'比較用の行キーが重複しています: {key}')
        indexed[key] = row
    return indexed


def _task_index(batch_dir, row):
    return {task['index']: task for task in _task_list(batch_dir, row)}


def _paired_tasks(batch_dir, current, baseline_dir, baseline):
    counts = dict(both_success=0, improved=0, worsened=0, both_fail=0)
    transitions = Counter()
    unpaired = []
    errors = {}
    indexed = {}
    for side, directory, row in (
            ('current', batch_dir, current), ('baseline', baseline_dir, baseline)):
        try:
            indexed[side] = _task_index(directory, row)
        except _RAW_ERRORS as exc:
            indexed[side] = {}
            errors[side] = type(exc).__name__

    before, after = indexed['baseline'], indexed['current']
    categories = {
        (True, True): 'both_success', (False, True): 'improved',
        (True, False): 'worsened', (False, False): 'both_fail',
    }
    for index in sorted(before.keys() | after.keys()):
        if index not in before or index not in after:
            missing = 'baseline' if index not in before else 'current'
            reason = f'{missing}_raw_unavailable' if missing in errors else f'missing_in_{missing}'
            unpaired.append({'index': index, 'reason': reason})
            continue
        old, new = before[index], after[index]
        old_success, new_success = bool(old['success']), bool(new['success'])
        counts[categories[old_success, new_success]] += 1
        if not (old_success and new_success):
            transitions[('success' if old_success else old['failure_stage'],
                         'success' if new_success else new['failure_stage'])] += 1

    result = {
        **counts,
        'transitions': [{'from': old, 'to': new, 'count': count}
                        for (old, new), count in sorted(
                            transitions.items(), key=lambda item: tuple(map(str, item[0])))],
        'unpaired': unpaired,
    }
    if errors:
        result['raw_errors'] = errors
    if current['entry'] == baseline['entry'] == 'diagnostic':
        try:
            current_records, _ = failure_summary.load_episode_records(_raw_path(batch_dir, current))
            baseline_records, _ = failure_summary.load_episode_records(_raw_path(baseline_dir, baseline))
            result['diagnostic'] = failure_summary.paired_summary(
                current_records, baseline_records)
        except _RAW_ERRORS as exc:
            result.update(diagnostic=None, diagnostic_reason=type(exc).__name__)
    return result


def _matching_field(current, baseline, field):
    first = {row[field] for row in current}
    second = {row[field] for row in baseline}
    return len(first) == 1 and None not in first and first == second


def compare_batches(batch_dir, baseline_dir):
    """行とタスクを対応づけ、基準バッチからの差を集計する。"""
    current = load_batch(batch_dir)['rows']
    baseline = load_batch(baseline_dir)['rows']
    current_groups, baseline_groups = _group_rows(current), _group_rows(baseline)
    groups = []
    for key in sorted(current_groups.keys() | baseline_groups.keys()):
        new_rows, old_rows = current_groups.get(key, []), baseline_groups.get(key, [])
        new = _aggregate(key, [_seed_row(row) for row in new_rows])
        old = _aggregate(key, [_seed_row(row) for row in old_rows])
        tasks_match = _matching_field(new_rows, old_rows, 'tasks_sha256')
        entry_match = _matching_field(new_rows, old_rows, 'entry')
        comparable = (tasks_match and entry_match
                      and new['guard'] == old['guard'] == 'comparable'
                      and new['mean'] is not None and old['mean'] is not None)
        groups.append({
            'purpose': key[0], 'task_set_id': key[1],
            'tasks_sha256_match': tasks_match, 'entry_match': entry_match,
            'guard': 'comparable' if comparable else 'reference_only',
            'headline_diff': new['mean'] - old['mean'] if comparable else None,
            'current': new, 'baseline': old,
        })

    current_index, baseline_index = _index_rows(current), _index_rows(baseline)
    pairs = []
    for key in sorted(current_index.keys() & baseline_index.keys()):
        new, old = current_index[key], baseline_index[key]
        differences = {
            field: {'baseline': old[field], 'current': new[field]}
            for field in _CONDITIONS if old[field] != new[field]
        }
        paired = None
        if new['display_state'] == old['display_state'] == 'completed':
            paired = _paired_tasks(batch_dir, new, baseline_dir, old)
        pairs.append({
            'purpose': key[0], 'task_set_id': key[1], 'train_seed': key[2], 'step': key[3],
            'current': _seed_row(new), 'baseline': _seed_row(old),
            'condition_diffs': differences, 'paired': paired,
        })
    return {'groups': groups, 'row_pairs': pairs}


def write_compare(batch_dir, compare):
    """比較結果の JSON と Markdown を書く。"""
    batch_dir = Path(batch_dir).expanduser()
    _write_json(batch_dir / 'compare.json', compare)
    sections = [
        '# バッチ評価の比較',
        _table(('用途', 'タスク集合', 'タスク SHA 一致', '入口一致', '基準完了種数',
                '今回完了種数', 'guard', '平均差（今回 − 基準）'),
               ((group['purpose'], group['task_set_id'], group['tasks_sha256_match'],
                 group['entry_match'], group['baseline']['n_seeds_completed'],
                 group['current']['n_seeds_completed'], group['guard'],
                 _signed(group['headline_diff'])) for group in compare['groups'])),
        '## 種ごとの結果',
        _table(('用途', 'タスク集合', 'バッチ', '種', '成功数', '実施数', '成功率'),
               ((group['purpose'], group['task_set_id'], side, row['train_seed'],
                 row['successes'], row['episodes'], row['rate'])
                for group in compare['groups'] for side in ('baseline', 'current')
                for row in group[side]['seed_rates'])),
        '## 評価条件の差分',
        _table(('今回の行', '基準の行', '項目', '基準', '今回'),
               ((pair['current']['row_key'], pair['baseline']['row_key'], field,
                 values['baseline'], values['current']) for pair in compare['row_pairs']
                for field, values in pair['condition_diffs'].items())),
        '## タスクの対ペア',
        _table(('今回の行', '基準の行', '両方成功', '改善', '悪化', '両方失敗', '片側のみ'),
               ((pair['current']['row_key'], pair['baseline']['row_key'],
                 *(pair['paired'][key] for key in
                   ('both_success', 'improved', 'worsened', 'both_fail')),
                 len(pair['paired']['unpaired'])) for pair in compare['row_pairs']
                if pair['paired'] is not None)),
        '[失敗段階の遷移・対応しなかったタスク・診断の詳細](compare.json)',
    ]
    _write_markdown(batch_dir / 'compare.md', sections)


def main(argv=None):
    """集計と比較のコマンドを実行する。"""
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True)
    summarize = commands.add_parser('summarize')
    compare = commands.add_parser('compare')
    for command in (summarize, compare):
        command.add_argument('--batch-dir', type=Path, required=True)
    summarize.add_argument('--reference', type=Path)
    compare.add_argument('--baseline-dir', type=Path, required=True)
    args = parser.parse_args(argv)
    # ロックは CLI で取得し、集計・比較・書き出し関数の直接呼び出しでは取得しない。
    batch_dir = args.batch_dir.expanduser().resolve()
    if args.command == 'summarize':
        with batch_lock(batch_dir):
            reference = read_json(args.reference) if args.reference else None
            write_summary(batch_dir, summarize_batch(batch_dir, reference))
    else:
        baseline_dir = args.baseline_dir.expanduser().resolve()
        with batch_lock(batch_dir, baseline_dir):
            write_compare(batch_dir, compare_batches(batch_dir, baseline_dir))


if __name__ == '__main__':
    main()
