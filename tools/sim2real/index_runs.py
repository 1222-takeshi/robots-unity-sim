#!/usr/bin/env python3
"""評価 run の記録と比較結果を走査し、JSON の索引を生成する。

使い方:
    index_runs.py <root> [<root> ...] [--out <出力ファイル>]

--out を省略すると標準出力へ書く。記録の合否判定は行わない。
"""
import argparse
from collections import defaultdict
import json
import os
from pathlib import Path
import sys


MISSING_FIELDS = (
    'robot', 'run_id', 'mode', 'started_at', 'git.sha',
    'profile.unit', 'profile.resolved_hash',
)


def read_json(path):
    return json.loads(path.read_text(encoding='utf-8'))


def read_object(path):
    data = read_json(path)
    if not isinstance(data, dict):
        raise ValueError('JSON の最上位はオブジェクトである必要があります')
    return data


def get_field(data, field):
    for key in field.split('.'):
        if not isinstance(data, dict):
            return None
        data = data.get(key)
    return data


def select_fields(data, *fields):
    if not isinstance(data, dict):
        return None
    return {field: data.get(field) for field in fields}


def read_run(directory, path, root, files):
    meta_error = None
    try:
        meta = read_object(directory / 'meta.json')
    except (OSError, ValueError) as exc:
        meta = {}
        meta_error = str(exc)

    run_id = meta.get('run_id')
    if run_id is None:
        run_id = Path(os.path.abspath(directory)).name
    run = {
        'run_id': run_id,
        'robot': meta.get('robot'),
        'mode': meta.get('mode'),
        'started_at': meta.get('started_at'),
        'profile': select_fields(meta.get('profile'), 'unit', 'resolved_hash'),
        'git': select_fields(meta.get('git'), 'sha', 'dirty'),
        'seed': meta.get('seed'),
        'clock_source': meta.get('clock_source'),
        'path': path,
        'root': root,
        'quality': None,
        'comparisons': [],
        'missing': [field for field in MISSING_FIELDS if get_field(meta, field) is None],
    }
    if 'source_run' in meta:
        run['source_run'] = meta['source_run']
    if 'ground_truth' in meta:
        run['ground_truth'] = select_fields(
            meta['ground_truth'], 'method', 'position_error_m', 'yaw_error_deg')
    if 'camera' in meta:
        run['camera'] = select_fields(
            meta['camera'], 'frame_id', 'base_frame', 'image_topic', 'info_topic',
            'bag_path', 'truth_pose_topic', 'unit_profile')
    if meta_error is not None:
        run['meta_error'] = meta_error

    quality_file = next((name for name in files
                         if name.startswith('quality') and name.endswith('.json')), None)
    if quality_file is not None:
        run['quality'] = {'file': quality_file, 'data': None}
        try:
            run['quality']['data'] = read_json(directory / quality_file)
        except (OSError, ValueError) as exc:
            run['quality_error'] = str(exc)
    return run


def read_comparison(directory, path, root):
    try:
        data = read_object(directory / 'compare.json')
    except (OSError, ValueError):
        data = {}

    fallback_a, _, fallback_b = Path(os.path.abspath(directory)).name.partition('__')
    run_a = get_field(data, 'run_a.run_id')
    run_b = get_field(data, 'run_b.run_id')
    return {
        'run_a': run_a if run_a is not None else fallback_a or None,
        'run_b': run_b if run_b is not None else fallback_b or None,
        'path': path,
        'root': root,
        'comparable': get_field(data, 'stamp_axis.comparable'),
        'final_position_deviation_m': get_field(data, 'odom.final_position_deviation_m'),
        'final_yaw_deviation_rad': get_field(data, 'odom.final_yaw_deviation_rad'),
    }


def build_index(roots):
    runs = []
    comparisons = []
    for root in roots:
        base = Path(root)
        if base.is_symlink():
            continue
        pending = [base]
        while pending:
            directory = pending.pop()
            with os.scandir(directory) as entries:
                files = []
                children = []
                for entry in entries:
                    if entry.is_file(follow_symlinks=False):
                        files.append(entry.name)
                    elif entry.is_dir(follow_symlinks=False):
                        children.append(Path(entry.path))
            path = directory.relative_to(base).as_posix()
            if 'meta.json' in files:
                runs.append(read_run(directory, path, root, sorted(files)))
            if 'compare.json' in files:
                comparisons.append(read_comparison(directory, path, root))
            if 'meta.json' in files or 'compare.json' in files:
                continue
            pending.extend(sorted(children, reverse=True))

    runs.sort(key=lambda run: (run['started_at'] is None,
                              run['started_at'] or '', run['run_id']))
    comparisons.sort(key=lambda item: (item['run_a'] or '', item['run_b'] or ''))
    references = defaultdict(list)
    for comparison in comparisons:
        reference = {key: comparison[key] for key in ('run_a', 'run_b', 'path')}
        run_a, run_b = reference['run_a'], reference['run_b']
        if run_a is not None:
            references[run_a].append(reference)
        if run_b is not None and run_b != run_a:
            references[run_b].append(reference)
    for run in runs:
        run['comparisons'] = references.get(run['run_id'], [])
    return {'format': 'run-index', 'version': 1, 'roots': roots,
            'runs': runs, 'comparisons': comparisons}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('roots', nargs='+', metavar='root')
    parser.add_argument('--out', type=Path, help='出力ファイル（省略時は標準出力）')
    args = parser.parse_args(argv)
    for root in args.roots:
        if not Path(root).is_dir():
            parser.error(f'走査するディレクトリがありません: {root}')

    output = json.dumps(build_index(args.roots), indent=2, ensure_ascii=False) + '\n'
    if args.out is None:
        sys.stdout.write(output)
    else:
        args.out.write_bytes(output.encode('utf-8'))
    return 0


if __name__ == '__main__':
    sys.exit(main())
