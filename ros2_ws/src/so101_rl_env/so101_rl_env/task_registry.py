"""評価タスク集合の登録と照合を行う。"""

import argparse
from collections import Counter
import hashlib
import json
import math
import os
from pathlib import Path
from tempfile import NamedTemporaryFile


def file_sha256(path):
    """ファイルの生バイト列から SHA-256 を計算する。"""
    return hashlib.sha256(Path(path).expanduser().read_bytes()).hexdigest()


def _parse_task_rows(raw):
    """タスク JSON を読み、行を比較できる形式に正規化する。"""
    data = json.loads(raw)
    if not isinstance(data, dict) or not isinstance(data.get('tasks'), list):
        raise ValueError('tasks は配列で指定してください')

    rows = []
    for index, row in enumerate(data['tasks']):
        if not isinstance(row, dict) or not isinstance(row.get('color'), str):
            raise ValueError(f'tasks[{index}].color は文字列で指定してください')
        position = row.get('block_pos')
        if not isinstance(position, list) or len(position) != 3:
            raise ValueError(f'tasks[{index}].block_pos は3要素の配列で指定してください')
        try:
            position = [float(coordinate) for coordinate in position]
        except (TypeError, ValueError, OverflowError) as exc:
            raise ValueError(f'tasks[{index}].block_pos を数値に変換できません') from exc
        if not all(math.isfinite(coordinate) for coordinate in position):
            raise ValueError(f'tasks[{index}].block_pos は有限の値で指定してください')
        parsed = {'color': row['color'], 'block_pos': position}
        if 'zone_color' in row:
            if not isinstance(row['zone_color'], str):
                raise ValueError(
                    f'tasks[{index}].zone_color は文字列で指定してください')
            parsed['zone_color'] = row['zone_color']
        if 'template_id' in row:
            if not isinstance(row['template_id'], str):
                raise ValueError(
                    f'tasks[{index}].template_id は文字列で指定してください')
            parsed['template_id'] = row['template_id']
        rows.append(parsed)
    return rows


def load_task_rows(path):
    """タスク JSON から正規化した行の一覧を読み込む。"""
    return _parse_task_rows(Path(path).expanduser().read_bytes())


def task_id(set_sha256, index):
    """集合の SHA-256 と元の行番号からタスク ID を返す。"""
    return f'{set_sha256}:{index}'


def load_registry(path):
    """台帳を読み込み、ファイルがなければ空の台帳を返す。"""
    try:
        with Path(path).expanduser().open(encoding='utf-8') as source:
            registry = json.load(source)
    except FileNotFoundError:
        return {'schema_version': 1, 'task_sets': {}}
    if (not isinstance(registry, dict) or registry.get('schema_version') != 1
            or not isinstance(registry.get('task_sets'), dict)):
        raise ValueError('タスク台帳の形式が不正です')
    return registry


def save_registry(path, registry):
    """同じディレクトリの一時ファイルを経由して台帳を原子的に保存する。"""
    path = Path(path).expanduser()
    temporary_path = None
    try:
        with NamedTemporaryFile(mode='w', encoding='utf-8', dir=path.parent,
                                delete=False) as temporary:
            temporary_path = Path(temporary.name)
            json.dump(registry, temporary, ensure_ascii=False, indent=2)
            temporary.write('\n')
        os.replace(temporary_path, path)
    finally:
        if temporary_path is not None:
            temporary_path.unlink(missing_ok=True)


def register_task_set(registry, set_id, tasks_path, seed, purposes, registration_ref):
    """タスク集合を登録し、同一内容の再登録では既存の登録を返す。"""
    tasks_path = Path(tasks_path).expanduser()
    raw = tasks_path.read_bytes()
    rows = _parse_task_rows(raw)
    entry = {
        'seed': seed,
        'count': len(rows),
        'sha256': hashlib.sha256(raw).hexdigest(),
        'source_path': str(tasks_path),
        'purposes': list(purposes),
        'registration_ref': registration_ref,
        'rows': rows,
    }
    task_sets = registry['task_sets']
    if set_id in task_sets:
        existing = task_sets[set_id]
        if dict(existing, source_path=entry['source_path']) != entry:
            raise ValueError(f'タスク集合 {set_id!r} は別の内容で登録済みです')
        return existing
    task_sets[set_id] = entry
    return entry


def _row_counts(rows):
    """正規化した行の多重集合を数える。"""
    return Counter((row['color'], row.get('zone_color'),
                    row.get('template_id'), tuple(row['block_pos']))
                   for row in rows)


def verify_task_file(tasks_path, entry):
    """候補ファイルを照合し、SHA-256 が異なる場合は相違を分類する。"""
    raw = Path(tasks_path).expanduser().read_bytes()
    return _verify_task_bytes(raw, entry)


def _verify_task_bytes(raw, entry):
    """読み取り済みの生バイト列を台帳と照合する。"""
    observed_sha256 = hashlib.sha256(raw).hexdigest()
    observed_count = entry['count']
    reasons = []
    if observed_sha256 != entry['sha256']:
        rows = _parse_task_rows(raw)
        observed_count = len(rows)
        if observed_count != entry['count']:
            reasons.append('count_mismatch')

        counts = _row_counts(rows)
        if len(counts) != observed_count:
            reasons.append('duplicate_rows')
        if (observed_count == entry['count'] and rows != entry['rows']
                and counts == _row_counts(entry['rows'])):
            reasons.append('order_mismatch')
        if not reasons:
            reasons.append('set_mismatch')

    return {
        'ok': not reasons,
        'reasons': reasons,
        'observed_sha256': observed_sha256,
        'observed_count': observed_count,
    }


def main(argv=None):
    """タスク集合の登録・照合コマンドを実行する。"""
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True)
    register = commands.add_parser('register')
    verify = commands.add_parser('verify')
    for command in (register, verify):
        command.add_argument('--registry', required=True)
        command.add_argument('--set-id', required=True)
        command.add_argument('--tasks', required=True)
    register.add_argument('--seed', type=int, required=True)
    register.add_argument('--purpose', action='append', required=True)
    register.add_argument('--registration-ref', required=True)
    args = parser.parse_args(argv)

    try:
        registry = load_registry(args.registry)
        if args.command == 'register':
            result = register_task_set(
                registry, args.set_id, args.tasks, args.seed, args.purpose,
                args.registration_ref)
            save_registry(args.registry, registry)
        else:
            if args.set_id not in registry['task_sets']:
                raise ValueError(f'タスク集合 {args.set_id!r} は未登録です')
            result = verify_task_file(args.tasks, registry['task_sets'][args.set_id])
    except (OSError, ValueError) as exc:
        parser.exit(1, f'{exc}\n')

    print(json.dumps(result, ensure_ascii=False))
    return int(args.command == 'verify' and not result['ok'])


if __name__ == '__main__':
    raise SystemExit(main())
