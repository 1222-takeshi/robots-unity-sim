#!/usr/bin/env python3
"""結果サマリ様式 version 1 の評価エントリーを横断集計する。

様式 §7 の優先順位 (1) で参照するランマニフェストの phase_results は
サマリ JSON に現れないため、正本の決定には固定名・実績名の優先順位を適用する。
replay_compare の compare.json と localization の result.json は基盤側変換器
（make_result_summary.py）が実際に出す出所名であり、様式 §7 (2) の
「その run で固定名として実績のある名前」に準じて第1段に置く。
正本判定は run 単位、集計軸は対象（robot／repo／scenario／kind）単位とする。
出所ファイル名は verdict.source.file を優先し、無い場合にだけ artifacts[0] を使う。
未知の status を持つ正本は集計に数えず、同じグループの他のエントリーも正本にはしない。

本ツールの読み方として、連続合格は pass で加算し、fail でゼロに戻す。
invalid の間は保持し、対象を判定していない error と unjudged でも保持する。
時刻があるエントリーを開始時刻順に並べ、時刻がないものは末尾に入力順で並べる。
同時刻のエントリーも入力順とする。
trials は対象に属する全エントリーを同じ開始時刻順に並べ、正本かどうかを併記する。
集計の数には従来どおり既知の status を持つ正本だけを含める。
"""
import argparse
from collections import defaultdict
from datetime import datetime, timezone
import json
from pathlib import Path
import sys


TOOL_NAME = 'aggregate_result_summaries.py'
TOOL_VERSION = '1'
STATUSES = ('pass', 'fail', 'invalid', 'unjudged', 'error')
SOURCE_NAME_TIERS = {
    'arrival': (('arrival_result.json',),),
    'mapping': (('mapping_result.json',), ('eval_result.json',)),
    'odometry': (('odom_result.json',), ('eval_result.json',)),
    'replay_compare': (('compare.json',),),
    'localization': (('result.json',),),
}


def warn(message):
    print(f'警告: {message}', file=sys.stderr)


def read_inputs(inputs):
    """入力ファイルを順に読み、採用したパス、除外理由、エントリーを返す。"""
    accepted = []
    skipped = []
    entries = []
    for value in inputs:
        path = Path(value)
        files = [path]
        if path.is_dir():
            files = sorted(file for file in path.glob('*.json') if file.is_file())
        for file in files:
            try:
                data = json.loads(file.read_text(encoding='utf-8'))
                if (not isinstance(data, dict) or data.get('format') != 'result-summary'
                        or type(data.get('version')) is not int or data['version'] != 1):
                    raise ValueError('result-summary version 1 が必要です')
                if not isinstance(data.get('entries'), list):
                    raise ValueError('entries は配列である必要があります')
            except (OSError, ValueError) as exc:
                warn(f'{file}: {exc}')
                skipped.append({'path': str(file), 'reason': str(exc)})
                continue
            accepted.append(str(file))
            entries.extend(data['entries'])
    return accepted, skipped, entries


def source_basename(entry):
    """verdict.source.file が無い場合にだけ artifacts[0] を使う。"""
    source = (entry['verdict'].get('source') or {}).get('file')
    if not source:
        artifacts = entry.get('artifacts') or []
        source = artifacts[0] if artifacts else ''
    return Path(source).name


def target_key(entry):
    run = entry['run']
    return (run.get('robot'), run['repo'], (run.get('scenario') or {}).get('name'),
            entry['evaluation']['kind'])


def started_at_key(entry):
    """ISO 8601 の開始時刻を比較し、時刻のないものは末尾に置く。"""
    run = entry['run']
    if 'started_at' not in run:
        return (True, None)
    started_at = run['started_at']
    try:
        if not isinstance(started_at, str):
            raise ValueError('started_at は文字列である必要があります')
        timestamp = datetime.fromisoformat(started_at.replace('Z', '+00:00'))
    except ValueError:
        warn(f"不正な run.started_at {started_at!r}: {run['repo']}/{run['run_id']}")
        return (True, None)
    if timestamp.tzinfo is None:
        timestamp = timestamp.replace(tzinfo=timezone.utc)
    return (False, timestamp)


def consecutive_pass(statuses):
    current = maximum = 0
    for status in statuses:
        if status == 'pass':
            current += 1
            maximum = max(maximum, current)
        elif status == 'fail':
            current = 0
    return {'current': current, 'max': maximum}


def summarize(entries, total):
    counts = dict.fromkeys(STATUSES, 0)
    for entry in entries:
        counts[entry['verdict']['status']] += 1
    judged = counts['pass'] + counts['fail']
    return {
        'counts': counts,
        'pass_rate': counts['pass'] / judged if judged else None,
        'runs_counted': len({(run.get('robot'), run['repo'], run['run_id'])
                             for run in (entry['run'] for entry in entries)}),
        'entries_counted': len(entries),
        'entries_total': total,
        'entries_not_counted': total - len(entries),
    }


def valid_entry(entry):
    if not isinstance(entry, dict):
        return False
    run = entry.get('run')
    evaluation = entry.get('evaluation')
    return (isinstance(run, dict) and 'run_id' in run and 'repo' in run
            and isinstance(evaluation, dict) and 'kind' in evaluation
            and isinstance(entry.get('verdict'), dict))


def build_aggregation(inputs):
    """結果サマリのファイルまたはディレクトリを横断集計する。"""
    accepted, skipped, raw_entries = read_inputs(inputs)
    entries = []
    for index, entry in enumerate(raw_entries, start=1):
        if valid_entry(entry):
            entries.append(entry)
        else:
            warn(f'必須項目または構造が不正なエントリー: 入力内の通し番号 {index}')

    groups = defaultdict(list)
    for index, entry in enumerate(entries):
        run = entry['run']
        kind = entry['evaluation']['kind']
        groups[run['repo'], run['run_id'], kind].append(index)

    canonical = set()
    for (_, _, kind), indices in groups.items():
        if len(indices) == 1:
            canonical.add(indices[0])
            continue
        for names in SOURCE_NAME_TIERS.get(kind, ()):
            matches = [index for index in indices if source_basename(entries[index]) in names]
            if matches:
                if len(matches) == 1:
                    canonical.add(matches[0])
                break

    counted = []
    counted_by_target = defaultdict(list)
    timed_trials_by_target = defaultdict(list)
    for index, entry in enumerate(entries):
        run = entry['run']
        key = target_key(entry)
        time_key = started_at_key(entry)
        status = entry['verdict'].get('status')
        is_canonical = index in canonical
        timed_trials_by_target[key].append((time_key, {
            'run_id': run['run_id'],
            'started_at': run.get('started_at'),
            'status': status,
            'canonical': is_canonical,
        }))
        if status not in STATUSES:
            warn(f"不明な verdict.status {status!r}: {run['run_id']} ({source_basename(entry)})")
        elif is_canonical:
            counted.append(entry)
            counted_by_target[key].append(entry)

    targets = []
    for key in sorted(timed_trials_by_target, key=lambda fields: tuple(
            (value is not None, value) for value in fields)):
        robot, repo, scenario, kind = key
        trials = [trial for _, trial in sorted(timed_trials_by_target[key],
                                                key=lambda item: item[0])]
        targets.append({
            'robot': robot, 'repo': repo, 'scenario': scenario, 'kind': kind,
            **summarize(counted_by_target[key], len(trials)),
            'consecutive_pass': consecutive_pass(
                trial['status'] for trial in trials if trial['canonical']),
            'trials': trials,
        })
    return {
        'format': 'result-summary-aggregation',
        'version': 1,
        'generated_at': datetime.now(timezone.utc).strftime('%Y-%m-%dT%H:%M:%SZ'),
        'generator': {'name': TOOL_NAME, 'version': TOOL_VERSION},
        'inputs': accepted,
        'skipped_inputs': skipped,
        'invalid_entries': len(raw_entries) - len(entries),
        'targets': targets,
        'totals': summarize(counted, len(entries)),
    }


def render_table(rows):
    cells = [[str(value) if value is not None else '-' for value in row] for row in rows]
    widths = [max(map(len, column)) for column in zip(*cells)]
    return '\n'.join('  '.join(cell.ljust(width) for cell, width in zip(row, widths)).rstrip()
                     for row in cells)


def render_text(aggregation):
    """対象別と全体の集計に続けて試行列を表にする。"""
    fields = ('robot', 'repo', 'scenario', 'kind')
    columns = ('runs_counted', 'entries_counted', 'entries_total', 'entries_not_counted')
    rows = [(*fields, *STATUSES, 'pass_rate', *columns, 'current', 'max')]
    for target in [*aggregation['targets'], aggregation['totals']]:
        identity = tuple(target[field] for field in fields) if 'kind' in target else (
            'TOTAL', None, None, None)
        streak = target.get('consecutive_pass', {})
        rate = target['pass_rate']
        rows.append((*identity, *(target['counts'][status] for status in STATUSES),
                     f'{rate:.1%}' if rate is not None else None,
                     *(target[column] for column in columns),
                     streak.get('current'), streak.get('max')))
    trial_fields = ('started_at', 'run_id', 'status')
    trial_rows = [(*fields, *trial_fields, 'canonical')]
    for target in aggregation['targets']:
        identity = tuple(target[field] for field in fields)
        for trial in target.get('trials', []):
            trial_rows.append((*identity, *(trial[field] for field in trial_fields),
                               'yes' if trial['canonical'] else '-'))
    table = render_table(rows)
    if len(trial_rows) > 1:
        table += '\n\n' + render_table(trial_rows)
    return table


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('inputs', nargs='+', metavar='summary.json|dir')
    parser.add_argument('--out', type=Path, help='JSON 出力ファイル')
    parser.add_argument('--text', action='store_true', help='標準出力に表を表示')
    args = parser.parse_args(argv)

    aggregation = build_aggregation(args.inputs)
    if args.out is not None or not args.text:
        output = json.dumps(aggregation, indent=2, ensure_ascii=False) + '\n'
        if args.out is None:
            sys.stdout.write(output)
        else:
            args.out.write_bytes(output.encode('utf-8'))
    if args.text:
        print(render_text(aggregation))
    return 0


if __name__ == '__main__':
    sys.exit(main())
