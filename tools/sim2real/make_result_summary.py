#!/usr/bin/env python3
"""基盤側の評価記録から結果サマリ（様式 version 1）を生成する。

使い方:
    make_result_summary.py <root> [<root> ...] [--out <出力ファイル>]

--out を省略すると標準出力へ書く。対象は結果サマリ様式
（docs/sim2real/result_summary_format.md）のうち基盤側の kind
`replay_compare`（compare_runs の compare.json）と `localization`
（eval_localization の result.json）。判定は行わず、既存の記録の
写しを様式へ対応づけるだけである（様式 §3・§7）。

run の同定は index_runs.py が抽出済みの形を使い、台帳とは run_id で
つながる。localization の結果は、run ディレクトリの中にある場合に
その run と対応づけ、そうでなければ判定単位の名前（unit.label）が
run_id と一致する run に対応づける。対応づけられない結果は警告を
出して対象から外す。
"""
import argparse
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import sys

import yaml

import index_runs


TOOL_NAME = 'make_result_summary.py'
TOOL_VERSION = '1'
REPO = 'robots-unity-sim'


def warn(message):
    print(f'警告: {message}', file=sys.stderr)


def is_localization_result(data):
    """eval_localization の result.json かどうかを署名で判定する。"""
    criterion = data.get('criterion')
    return ('main_pass' in data and isinstance(criterion, dict)
            and 'document' in criterion and isinstance(data.get('unit'), dict))


def scenario_name(directory):
    """run ディレクトリの scenario.yaml からシナリオ名を取る。無ければ None。"""
    path = directory / 'scenario.yaml'
    if not path.is_file():
        return None
    try:
        data = yaml.safe_load(path.read_text(encoding='utf-8'))
    except (OSError, yaml.YAMLError):
        return None
    if isinstance(data, dict) and isinstance(data.get('name'), str):
        return data['name']
    return None


def scan(roots):
    """roots 以下を走査し、(runs, comparisons, localizations) を返す。

    runs は index_runs.read_run の抽出形に '_directory'（Path）を足したもの。
    comparisons は (ディレクトリ, compare.json の dict)、localizations は
    (result.json のパス, dict)。
    """
    runs = []
    comparisons = []
    localizations = []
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
            if 'meta.json' in files:
                path = directory.relative_to(base).as_posix()
                run = index_runs.read_run(directory, path, root, sorted(files))
                run['_directory'] = directory
                runs.append(run)
            if 'compare.json' in files:
                try:
                    data = index_runs.read_object(directory / 'compare.json')
                except (OSError, ValueError) as exc:
                    warn(f'compare.json を読めないため対象から外します: '
                         f'{directory / "compare.json"}: {exc}')
                else:
                    comparisons.append((directory, data))
            if 'result.json' in files:
                try:
                    data = index_runs.read_object(directory / 'result.json')
                except (OSError, ValueError):
                    data = None
                if data is not None and is_localization_result(data):
                    localizations.append((directory / 'result.json', data))
            pending.extend(sorted(children, reverse=True))
    return runs, comparisons, localizations


def run_block(run):
    """index_runs の抽出形から様式の run（対象の同定）を組み立てる。"""
    block = {'run_id': run['run_id'], 'robot': run['robot'], 'repo': REPO}
    if run['mode'] is not None:
        block['mode'] = run['mode']
    if run['started_at'] is not None:
        block['started_at'] = run['started_at']
    name = scenario_name(run['_directory'])
    if name is not None:
        block['scenario'] = {'name': name}
    subject = {}
    git = run['git'] or {}
    if git.get('sha') is not None:
        subject['git_sha'] = git['sha']
    profile = run['profile'] or {}
    if profile.get('unit') is not None:
        subject['profile_unit'] = profile['unit']
    if profile.get('resolved_hash') is not None:
        subject['profile_hash'] = profile['resolved_hash']
    if subject:
        block['subject'] = subject
    block['path'] = str(run['_directory'])
    return block


def fallback_run_block(reference, run_id):
    """台帳に無い run の同定（compare.json 自身が持つ情報だけを使う）。"""
    block = {'run_id': run_id, 'robot': None, 'repo': REPO}
    if isinstance(reference, dict) and reference.get('dir') is not None:
        block['path'] = reference['dir']
    return block


def compare_entry(directory, data, runs_by_id):
    """compare.json から kind replay_compare のエントリーを作る（様式 §3）。"""
    run_a = index_runs.get_field(data, 'run_a.run_id')
    run_b = index_runs.get_field(data, 'run_b.run_id')
    comparable = index_runs.get_field(data, 'stamp_axis.comparable')
    odom = data.get('odom')
    if not isinstance(odom, dict):
        odom = {}
    run = runs_by_id.get(run_b)
    if run is not None:
        block = run_block(run)
    else:
        block = fallback_run_block(data.get('run_b'), run_b)
    if comparable is False:
        status = 'invalid'
        field = 'stamp_axis.comparable'
    else:
        status = 'unjudged'
        field = '(判定なし: 記録値のみ)'
    return {
        'run': block,
        'evaluation': {
            'kind': 'replay_compare',
            'tool': {'name': 'compare_runs.py', 'repo': REPO},
            'pair': {'run_a': run_a, 'run_b': run_b},
        },
        'verdict': {
            'status': status,
            'source': {'file': 'compare.json', 'field': field},
            'criterion_ref': None,
        },
        'metrics': {
            'comparable': comparable,
            'samples_compared': odom.get('samples_compared'),
            'final_position_deviation_m': odom.get('final_position_deviation_m'),
            'final_yaw_deviation_rad': odom.get('final_yaw_deviation_rad'),
        },
        'exit_code': data.get('exit_code'),
        'artifacts': [str(directory / 'compare.json')],
    }


def localization_entry(result_file, data, run):
    """eval_localization の result.json から kind localization のエントリーを作る。

    対応づけは様式 §3：main_pass を status とし、scope に "main" を付け、
    全体が保留であることは元の overall_status の写しを備考として保持する。
    基準への参照は様式 §4 の前例（eval_localization の criterion の形）に揃える。
    """
    main_pass = data.get('main_pass')
    if main_pass is True:
        status = 'pass'
    elif main_pass is False:
        status = 'fail'
    else:
        status = 'unjudged'
    criterion = data.get('criterion') or {}
    verdict = {
        'status': status,
        'scope': 'main',
        'source': {'file': result_file.name, 'field': 'main_pass'},
        'criterion_ref': {
            'document': criterion.get('document'),
            'embedded_values': {
                'main': criterion.get('main'),
                'sub_threshold': criterion.get('sub_threshold'),
            },
        },
    }
    if data.get('overall_status') is not None:
        verdict['reasons'] = [data['overall_status']]
    stops = data.get('stops') or {}
    estimation = stops.get('estimation_error') or {}
    position = estimation.get('position') or {}
    yaw = estimation.get('yaw') or {}
    growth = (data.get('drift') or {}).get('growth_m_per_m') or {}
    return {
        'run': run_block(run),
        'evaluation': {
            'kind': 'localization',
            'tool': {'name': 'eval_localization.py', 'repo': REPO},
        },
        'verdict': verdict,
        'metrics': {
            'stops_count': stops.get('count'),
            'position_error_p95_m': position.get('p95'),
            'position_error_max_m': position.get('max'),
            'yaw_error_p95_deg': yaw.get('p95'),
            'drift_growth_max_m_per_m': growth.get('max'),
        },
        'exit_code': data.get('exit_code'),
        'artifacts': [str(result_file)],
    }


def associate_run(result_file, data, runs, runs_by_id):
    """localization の結果に対応する run を返す。無ければ None。

    run ディレクトリの中にある結果はその run に対応づけ、そうでなければ
    判定単位の名前（unit.label）が run_id と一致する run に対応づける。
    """
    directories = {str(run['_directory']): run for run in runs}
    for parent in result_file.parents:
        run = directories.get(str(parent))
        if run is not None:
            return run
    label = (data.get('unit') or {}).get('label')
    return runs_by_id.get(label)


def build_summary(roots):
    runs, comparisons, localizations = scan(roots)
    runs_by_id = {}
    for run in runs:
        runs_by_id.setdefault(run['run_id'], run)
    entries = []
    for directory, data in comparisons:
        entries.append(compare_entry(directory, data, runs_by_id))
    for result_file, data in localizations:
        run = associate_run(result_file, data, runs, runs_by_id)
        if run is None:
            warn(f'対応づける run がないため対象から外します: {result_file}')
            continue
        entries.append(localization_entry(result_file, data, run))
    entries.sort(key=lambda entry: (entry['run']['run_id'] or '',
                                    entry['evaluation']['kind'],
                                    entry['artifacts'][0]))
    return {
        'format': 'result-summary',
        'version': 1,
        'status': 'confirmed',
        'generated_at': datetime.now(timezone.utc).strftime('%Y-%m-%dT%H:%M:%SZ'),
        'generator': {'name': TOOL_NAME, 'version': TOOL_VERSION},
        'entries': entries,
    }


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('roots', nargs='+', metavar='root')
    parser.add_argument('--out', type=Path, help='出力ファイル（省略時は標準出力）')
    args = parser.parse_args(argv)
    for root in args.roots:
        if not Path(root).is_dir():
            parser.error(f'走査するディレクトリがありません: {root}')

    output = json.dumps(build_summary(args.roots), indent=2, ensure_ascii=False) + '\n'
    if args.out is None:
        sys.stdout.write(output)
    else:
        args.out.write_bytes(output.encode('utf-8'))
    return 0


if __name__ == '__main__':
    sys.exit(main())
