"""登録済みの評価タスクからバッチを計画し、行ごとの実行記録を残す。"""

import argparse
from copy import deepcopy
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import subprocess
import time

from .eval_provenance import code_fingerprints
from .eval_records import (
    batch_lock,
    build_eval_record,
    normalize_diagnostic_output,
    normalize_formal_output,
    read_json,
    verify_row_output,
)
from .object_definition_client import (
    ObjectDefinitionError,
    load_generation_context,
    load_resolved_tasks,
)
from .run_manifest import (
    dataset_content_sha256,
    load_dataset_ledger,
    verify_readiness,
    write_manifest,
)
from .task_registry import file_sha256, load_registry, task_id, verify_task_file


_ENTRY_MODULES = {'formal': 'eval_act', 'diagnostic': 'diag_act', 'image': 'eval_vla'}
_GATE_EXECUTION_STATES = {'stopped': 'excluded', 'pending': 'not_started'}


def _utc_now():
    return datetime.now(timezone.utc).isoformat()


def _exact_equal(actual, expected):
    if type(actual) is not type(expected):
        return False
    if isinstance(expected, dict):
        if actual.keys() != expected.keys():
            return False
        return all(_exact_equal(actual[key], expected[key]) for key in expected)
    if isinstance(expected, list):
        if len(actual) != len(expected):
            return False
        return all(_exact_equal(left, right) for left, right in zip(actual, expected))
    return actual == expected


def _extract_object_provenance(provenance, label='provenance'):
    if not isinstance(provenance, dict):
        raise ValueError(f'{label} は辞書で指定してください')
    obj_def = provenance.get('object_definition')
    if not isinstance(obj_def, dict) or not obj_def:
        raise ValueError(f'{label}.object_definition が欠落または不正です')
    commit = provenance.get('object_definition_repo_commit')
    if not isinstance(commit, str) or not commit.strip():
        raise ValueError(f'{label}.object_definition_repo_commit が欠落または不正です')
    return {
        'object_definition': deepcopy(obj_def),
        'object_definition_repo_commit': commit,
    }


def _object_provenance_anomalies(provenance, expected):
    if not isinstance(provenance, dict):
        return ['object_definition_missing', 'object_definition_repo_commit_missing']
    reasons = []
    for key in ('object_definition', 'object_definition_repo_commit'):
        value = provenance.get(key)
        if value is None or (isinstance(value, str) and not value.strip()) or (
                isinstance(value, dict) and not value):
            reasons.append(f'{key}_missing')
        elif not _exact_equal(value, expected[key]):
            reasons.append(f'{key}_mismatch')
    return reasons


def _plan_row(row, task_sets, dataset_hashes, entry_hashes, resolved_task_sets):
    task_set_id = row['task_set_id']
    entry = task_sets.get(task_set_id)
    if entry is None:
        raise ValueError(f'未登録のタスク集合 {task_set_id!r}')
    tasks_path = entry['source_path']
    verification = verify_task_file(tasks_path, entry)
    if not verification['ok']:
        raise ValueError('タスクファイル照合: ' + ', '.join(verification['reasons']))

    if task_set_id not in resolved_task_sets:
        try:
            resolved_tasks, provenance = load_resolved_tasks(
                task_path=tasks_path, registry_entry=entry)
            if len(resolved_tasks) != entry['count']:
                raise ValueError(
                    '対象定義の解決済み件数が台帳と一致しません '
                    f"(expected={entry['count']}, got={len(resolved_tasks)})")
            resolved_task_sets[task_set_id] = (
                _extract_object_provenance(provenance), None)
        except (ObjectDefinitionError, OSError, ValueError, KeyError, TypeError) as exc:
            resolved_task_sets[task_set_id] = (None, exc)
    object_provenance, resolve_error = resolved_task_sets[task_set_id]
    if resolve_error is not None:
        raise resolve_error

    checkpoint_hash = None
    if row['gate']['state'] not in _GATE_EXECUTION_STATES:
        checkpoint = Path(row['checkpoint']).expanduser()
        if not checkpoint.is_dir():
            raise ValueError(f'チェックポイントのディレクトリがありません: {checkpoint}')
        if row['original_checkpoint'] is not None:
            original = Path(row['original_checkpoint']).expanduser()
            verification = verify_readiness(original, checkpoint)
            if not verification['ok']:
                raise ValueError('readiness 照合: ' + ', '.join(verification['reasons']))
        checkpoint_hash = dataset_content_sha256(checkpoint)

    dataset_root = Path(row['dataset_root']).expanduser().resolve()
    if dataset_root not in dataset_hashes:
        dataset_hashes[dataset_root] = dataset_content_sha256(dataset_root)

    sha = entry['sha256']
    return dict(
        row, gate=dict(row['gate']), tasks_path=tasks_path, tasks_sha256=sha, n_planned=entry['count'],
        planned_task_ids=[task_id(sha, i) for i in range(entry['count'])],
        input_sha256={
            'tasks': sha,
            'checkpoint': checkpoint_hash,
            'dataset': dataset_hashes[dataset_root],
            'entry_code': entry_hashes[row['entry']],
        },
        object_definition=deepcopy(object_provenance['object_definition']),
        object_definition_repo_commit=object_provenance['object_definition_repo_commit'],
    )


def build_plan(spec, registry, dataset_ledger):
    """入力を検証して計画を組み立てる。計画ファイルへの書き込みは行わない。"""
    package_dir = Path(__file__).resolve().parent
    entry_paths = {
        entry: package_dir / f'{module}.py' for entry, module in _ENTRY_MODULES.items()
    }
    fingerprints = code_fingerprints(entry_paths.values())
    entry_hashes = {entry: fingerprints[str(path)] for entry, path in entry_paths.items()}
    dataset_hashes = {
        Path(record['root']).expanduser().resolve(): record['content_sha256']
        for record in dataset_ledger.get('datasets', {}).values()
    }
    resolved_task_sets = {}
    rows = []
    errors = []
    seen = set()
    for row in spec['rows']:
        key = row['row_key']
        try:
            if key in {'', '.', '..'} or Path(key).name != key:
                raise ValueError('行キーには単一のディレクトリ名を指定してください')
            if key in seen:
                raise ValueError('行キーが重複しています')
            seen.add(key)
            rows.append(_plan_row(
                row, registry['task_sets'], dataset_hashes, entry_hashes, resolved_task_sets))
        except (ObjectDefinitionError, OSError, ValueError, KeyError, TypeError) as exc:
            errors.append(f'{key}: {exc}')
    if errors:
        raise ValueError('\n'.join(errors))
    return {
        'batch_id': spec['batch_id'],
        'registration_ref': spec['registration_ref'],
        'created_utc': _utc_now(),
        'registry': {'task_sets_path': None},
        'rows': rows,
    }


def write_plan(batch_dir, plan):
    """計画を原子的に保存し、既存の計画と照合する。"""
    batch_dir = Path(batch_dir).expanduser()
    batch_dir.mkdir(parents=True, exist_ok=True)
    with batch_lock(batch_dir):
        path = batch_dir / 'plan.json'
        if path.exists():
            if read_json(path) != plan:
                raise ValueError(f'既存の計画と内容が異なります: {path}')
        else:
            write_manifest(path, plan)


def _command(row, python, registry_path, tmp_out):
    command = [
        str(python), '-m', f"so101_rl_env.{_ENTRY_MODULES[row['entry']]}",
        '--checkpoint', str(Path(row['checkpoint']).expanduser()),
        '--tasks', str(Path(row['tasks_path']).expanduser()),
        '--dataset-root', str(Path(row['dataset_root']).expanduser()),
        '--dataset-repo-id', row['dataset_repo_id'],
        '--purpose', row['purpose'],
        '--registry', str(registry_path),
        '--registry-set', row['task_set_id'],
        '--out', str(tmp_out),
    ]
    if row['entry'] == 'diagnostic' and row['n_action_steps'] is not None:
        command.extend(['--n-action-steps', str(row['n_action_steps'])])
    return command


def _read_output(record, row, raw_path, task_sets):
    """生出力を記録し、計画と台帳に照らして正規化した結果を検証する。"""
    record['raw_output_path'] = str(raw_path)
    record['raw_output_sha256'] = file_sha256(raw_path)
    data = read_json(raw_path)
    if row['entry'] in {'formal', 'image'}:
        output = normalize_formal_output(data)
        provenance = output['provenance']
        record['official_outcome'] = output['official_outcome']
    else:
        output = normalize_diagnostic_output(data)
        provenance = data.get('provenance')

    if isinstance(provenance, dict) and {'dataset_root', 'dataset_repo_id'} <= provenance.keys():
        record['eval_stats_source'] = {
            key: provenance[key] for key in ('dataset_root', 'dataset_repo_id')
        }

    tasks = output['tasks']
    verification = verify_row_output(
        tasks, expected_count=row['n_planned'],
        registered_rows=task_sets[row['task_set_id']]['rows'],
        set_sha256=row['tasks_sha256'],
    )
    record.update(
        n_done=len(tasks), successes=verification['successes'],
        observed_task_ids=verification['observed_task_ids'],
    )
    record['anomalies'].extend(verification['reasons'])
    record['anomalies'].extend(_object_provenance_anomalies(provenance, row))


def _execute_row(record, row, row_dir, python, registry_path, env, runner, task_sets):
    log_path = row_dir / 'run.log'
    tmp_out = row_dir / '.raw.json.tmp'
    raw_path = row_dir / 'raw.json'
    tmp_out.unlink(missing_ok=True)
    record['log_path'] = str(log_path)
    record['started_utc'] = _utc_now()
    started = time.monotonic()
    try:
        with log_path.open('a', encoding='utf-8') as log:
            print(f"started_utc={record['started_utc']}", file=log, flush=True)
            try:
                result = runner(
                    _command(row, python, registry_path, tmp_out),
                    env=env, stdout=log, stderr=subprocess.STDOUT,
                )
                record['exit_code'] = result.returncode
            except (OSError, ValueError, subprocess.SubprocessError) as exc:
                record['anomalies'].append(f'子プロセスの起動・実行に失敗: {exc}')
            finally:
                record['ended_utc'] = _utc_now()
                record['wall_time_s'] = time.monotonic() - started
                print(
                    f"\nended_utc={record['ended_utc']} exit_code={record['exit_code']}",
                    file=log,
                )

        if record['exit_code'] is None:
            return
        if record['exit_code'] != 0:
            record['anomalies'].append(f"子プロセスの終了コード: {record['exit_code']}")
        elif not tmp_out.is_file():
            record['anomalies'].append('子プロセスの出力ファイルがありません')
        else:
            os.replace(tmp_out, raw_path)
            try:
                _read_output(record, row, raw_path, task_sets)
            except (OSError, ValueError, KeyError, TypeError, AttributeError) as exc:
                record['anomalies'].append(f'出力の読み込み・検証に失敗: {exc}')
    finally:
        tmp_out.unlink(missing_ok=True)


def _record_anomalies(record_path, plan, row):
    """保存済みの評価記録と生出力を計画に照らして検証する。"""
    try:
        if not record_path.is_file():
            return ['eval_record.json が通常のファイルではありません']
        record = read_json(record_path)
    except (OSError, ValueError, RecursionError) as exc:
        return [f'eval_record.json の読み込みに失敗: {exc}']
    if not isinstance(record, dict):
        return ['eval_record.json が JSON オブジェクトではありません']

    gate_state = row['gate']['state']
    expected = {key: row[key] for key in (
        'row_key', 'run_id', 'step', 'purpose', 'task_set_id', 'input_sha256',
        'planned_task_ids',
    )}
    expected.update(batch_id=plan['batch_id'], registration_ref=plan['registration_ref'],
                    gate_state=gate_state)
    reasons = [
        f'{key} が計画と一致しません' for key, value in expected.items()
        if key not in record or not _exact_equal(record[key], value)
    ]

    state = record.get('execution_state')
    gate_execution_state = _GATE_EXECUTION_STATES.get(gate_state)
    anomalies = record.get('anomalies')
    raw_sha = record.get('raw_output_sha256')
    if gate_execution_state is not None:
        if state != gate_execution_state:
            reasons.append('execution_state がゲートの状態と一致しません')
    elif state == 'completed':
        if anomalies != []:
            reasons.append('完了行の anomalies が空のリストではありません')
        if not _exact_equal(record.get('exit_code'), 0):
            reasons.append('完了行の exit_code が整数の 0 ではありません')
        if not _exact_equal(record.get('n_done'), row['n_planned']):
            reasons.append('n_done が計画と一致しません')
        if not _exact_equal(record.get('observed_task_ids'), row['planned_task_ids']):
            reasons.append('observed_task_ids が計画と一致しません')
        successes = record.get('successes')
        if type(successes) is not int or not 0 <= successes <= row['n_planned']:
            reasons.append('完了行の successes が範囲内の整数ではありません')
        if raw_sha is None:
            reasons.append('完了行の raw_output_sha256 がありません')
    elif state == 'failed':
        if not isinstance(anomalies, list) or not anomalies:
            reasons.append('失敗行の anomalies が空でないリストではありません')
    else:
        reasons.append('execution_state が不正です')

    if raw_sha is not None:
        raw_path = record_path.with_name('raw.json')
        if not isinstance(raw_sha, str):
            reasons.append('raw_output_sha256 が文字列ではありません')
        else:
            try:
                if not raw_path.is_file():
                    reasons.append('raw.json が通常のファイルではありません')
                elif file_sha256(raw_path) != raw_sha:
                    reasons.append('raw.json が raw_output_sha256 と一致しません')
            except OSError as exc:
                reasons.append(f'raw.json の読み込みに失敗: {exc}')
    return reasons


def run_evaluation(batch_dir, *, python, src_dir, registry_path, runner=subprocess.run):
    """未記録の行を順番に処理し、確定した評価記録を集計する。"""
    batch_dir = Path(batch_dir).expanduser()
    registry_path = Path(registry_path).expanduser()
    env = os.environ.copy()
    pythonpath = [str(Path(src_dir).expanduser())]
    if env.get('PYTHONPATH'):
        pythonpath.append(env['PYTHONPATH'])
    env['PYTHONPATH'] = os.pathsep.join(pythonpath)
    counts = dict(completed=0, failed=0, already_recorded=0, skipped_gate=0)

    with batch_lock(batch_dir):
        plan = read_json(batch_dir / 'plan.json')
        unrecorded_rows = []
        errors = []
        for row in plan['rows']:
            record_path = batch_dir / 'rows' / row['row_key'] / 'eval_record.json'
            try:
                record_path.lstat()
            except FileNotFoundError:
                unrecorded_rows.append(row)
                continue
            except OSError as exc:
                reasons = [f'eval_record.json の確認に失敗: {exc}']
            else:
                try:
                    reasons = _record_anomalies(record_path, plan, row)
                except RecursionError:
                    reasons = ['eval_record.json の値の入れ子が深すぎます']
            if reasons:
                errors.append(f"{row['row_key']}: {', '.join(reasons)}")
        if errors:
            raise ValueError('\n'.join(errors))
        counts['already_recorded'] = len(plan['rows']) - len(unrecorded_rows)

        task_sets = load_registry(registry_path)['task_sets']
        runnable_rows = [
            row for row in unrecorded_rows
            if row['gate']['state'] not in _GATE_EXECUTION_STATES
        ]
        if runnable_rows:
            context = load_generation_context()
            current_provenance = _extract_object_provenance(
                context.provenance, 'generation_context.provenance')
            errors = []
            for row in runnable_rows:
                reasons = _object_provenance_anomalies(row, current_provenance)
                if reasons:
                    errors.append(f"{row['row_key']}: {', '.join(reasons)}")
            if errors:
                raise ValueError('\n'.join(errors))
        for row in unrecorded_rows:
            row_dir = batch_dir / 'rows' / row['row_key']
            record_path = row_dir / 'eval_record.json'
            row_dir.mkdir(parents=True, exist_ok=True)
            gate_state = row['gate']['state']
            gate_execution_state = _GATE_EXECUTION_STATES.get(gate_state)
            record = build_eval_record(
                batch_id=plan['batch_id'], row_key=row['row_key'], run_id=row['run_id'],
                step=row['step'], purpose=row['purpose'],
                registration_ref=plan['registration_ref'], task_set_id=row['task_set_id'],
                input_sha256=row['input_sha256'], planned_task_ids=row['planned_task_ids'],
                observed_task_ids=[], eval_stats_source=None, gate_state=gate_state,
                execution_state=gate_execution_state, exit_code=None, started_utc=None,
                ended_utc=None, wall_time_s=None, raw_output_path=None, raw_output_sha256=None,
                log_path=None, n_done=0, successes=0, official_outcome=None,
                missing=[], anomalies=[],
            )
            if gate_execution_state is None:
                _execute_row(record, row, row_dir, python, registry_path, env, runner, task_sets)
                state = 'failed' if record['anomalies'] else 'completed'
                record['execution_state'] = state
                counts[state] += 1
            else:
                counts['skipped_gate'] += 1
            if record['eval_stats_source'] is None:
                record['missing'].append('eval_stats_source: provenance not recorded')
            write_manifest(record_path, record)
    return counts


def main(argv=None):
    """計画作成とバッチ実行のコマンドを提供する。"""
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True)
    plan_parser = commands.add_parser('plan')
    evaluate_parser = commands.add_parser('evaluate')
    for command in (plan_parser, evaluate_parser):
        command.add_argument('--registry-dir', type=Path, required=True)
        command.add_argument('--batch-dir', type=Path, required=True)
    plan_parser.add_argument('--spec', type=Path, required=True)
    evaluate_parser.add_argument('--python', required=True)
    evaluate_parser.add_argument('--src-dir', required=True)
    args = parser.parse_args(argv)

    registry_dir = args.registry_dir.expanduser()
    registry_path = registry_dir / 'task_sets.json'
    try:
        if args.command == 'plan':
            plan = build_plan(
                read_json(args.spec), load_registry(registry_path),
                load_dataset_ledger(registry_dir / 'datasets.json'),
            )
            plan['registry']['task_sets_path'] = str(registry_path)
            write_plan(args.batch_dir, plan)
        else:
            counts = run_evaluation(
                args.batch_dir, python=args.python, src_dir=args.src_dir,
                registry_path=registry_path,
            )
            print(json.dumps(counts, ensure_ascii=False))
    except (OSError, ValueError, ObjectDefinitionError) as exc:
        parser.exit(1, f'{exc}\n')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
