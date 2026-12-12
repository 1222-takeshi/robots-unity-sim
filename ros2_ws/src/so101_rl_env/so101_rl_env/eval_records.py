"""評価出力を正規化し、評価行を検証して実行記録を組み立てる。"""

from contextlib import ExitStack, contextmanager
import fcntl
import json
import os
from pathlib import Path

from .task_registry import task_id


@contextmanager
def batch_lock(batch_dir, *other_batch_dirs):
    """同じバッチへの計画書き込み、評価実行、集計の公開を直列化する。"""
    with ExitStack() as stack:
        locks = {}
        for directory in (batch_dir, *other_batch_dirs):
            path = directory / '.lock'
            try:
                lock = path.open('r')
            except (FileNotFoundError, PermissionError):
                lock = path.open('a')
            stack.enter_context(lock)
            stat = os.fstat(lock.fileno())
            locks.setdefault((stat.st_dev, stat.st_ino), lock)
        # 同じ実体は一度だけ、複数なら指定順にかかわらず同じ順序で取得する。
        for identity in sorted(locks):
            fcntl.flock(locks[identity], fcntl.LOCK_EX)
        yield


def read_json(path):
    """JSON ファイルを読み込む。"""
    with Path(path).expanduser().open(encoding='utf-8') as source:
        return json.load(source)


def _normalize_tasks(results, position_key):
    tasks = []
    for result in results:
        task = {
            'index': result['index'],
            'color': result['color'],
            'block_pos': result[position_key],
            'success': result['success'],
            'failure_stage': result['failure_stage'],
            'steps': result['steps'],
        }
        if 'zone_color' in result:
            task['zone_color'] = result['zone_color']
        tasks.append(task)
    return tasks


def _zone_matches(task, row):
    """指定置き場が一致するかを返す。

    登録行に zone_color があれば、評価行にも同じ値の記録を求める。
    登録行にない場合は同色指定なので、評価行は未記録か color と同じ値。
    """
    if 'zone_color' in row:
        return task.get('zone_color') == row['zone_color']
    return task.get('zone_color', row['color']) == row['color']


def normalize_formal_output(data):
    """eval_act の出力から評価行とサマリーを取り出す。"""
    summary = data['summary']
    return {
        'kind': 'formal',
        'summary': summary,
        'tasks': _normalize_tasks(data['results'], 'block_pos'),
        'provenance': summary.get('provenance'),
        'official_outcome': summary.get('official_outcome'),
    }


def normalize_diagnostic_output(data, funnel=None):
    """診断トレースを評価行と同じ形に揃える。"""
    output = {
        'kind': 'diagnostic',
        'tasks': _normalize_tasks(data['results'], 'object_pos'),
    }
    if funnel is not None:
        output['funnel'] = funnel
    return output


def verify_row_output(tasks, *, expected_count, registered_rows=None,
                      set_sha256=None):
    """件数、行番号の順序と重複、登録行との一致を検証する。"""
    reasons = []
    indices = [task['index'] for task in tasks]
    if len(tasks) != expected_count:
        reasons.append('count_mismatch')
    if (any(type(index) is not int for index in indices)
            or indices != list(range(len(tasks)))):
        reasons.append('index_disorder')
    if len(set(indices)) != len(indices):
        reasons.append('duplicate_index')

    if registered_rows is not None:
        for task in tasks:
            index = task['index']
            if type(index) is int and 0 <= index < len(registered_rows):
                row = registered_rows[index]
                if (task['color'] == row['color']
                        and task['block_pos'] == row['block_pos']
                        and _zone_matches(task, row)):
                    continue
            reasons.append(f'task_mismatch:{index}')

    return {
        'ok': not reasons,
        'reasons': reasons,
        'observed_task_ids': (
            [task_id(set_sha256, index) for index in indices]
            if set_sha256 is not None else []
        ),
        'successes': sum(bool(task['success']) for task in tasks),
    }


def build_eval_record(
        *, batch_id, row_key, run_id, step, purpose, registration_ref,
        task_set_id, input_sha256, planned_task_ids, observed_task_ids,
        eval_stats_source, gate_state, execution_state, exit_code, started_utc,
        ended_utc, wall_time_s, raw_output_path, raw_output_sha256, log_path,
        n_done, successes, official_outcome, missing, anomalies):
    """評価記録の各欄に渡された値をそのまま格納する。"""
    return locals()
