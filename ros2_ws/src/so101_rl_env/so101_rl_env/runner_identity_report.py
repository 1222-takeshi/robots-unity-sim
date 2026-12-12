"""2 経路の全状態ロールアウト記録を、合否を付けずに比較する。

回復実演用経路と評価経路のどちらも ``rollout_record`` 形式で渡す。
記録の組み立て・検証と注入実行の配線は既存の ``rollout_record`` /
``rollout_wiring`` が担い、ここでは再実装しない。既存の評価 trace は
丸めた距離・適用後行動などだけを持ち、初期状態・ゲート適用前行動・
タスク指紋を持たないため、この層では受理せず、評価経路を全状態記録へ
つなぐ実アダプタの残件とする。

比較する試料（期待タスク ID の順序）と、来歴の中で同条件として比べる
キーは、既定値なしに呼び出し側が明示する。実行一致の比較値・許容値・
試料数・合否閾値・ゲート正式値はここに置かず、全ステップの生の差分、
欠落、件数だけを返す。数値差分は常に回復実演用経路から評価経路を引いた
値で、長さの違う記録は共通ステップだけを比べ、残りを欠落ステップとして
明示する。構造不正（記録自体の不正、タスク ID や宣言の重複など）だけを
ValueError とし、差分や欠落そのものは例外にしない。
"""

import math

from .recovery_snapshot import _require
from .rollout_record import validate_record
from .run_manifest import canonical_json_bytes

SCHEMA_VERSION = 1
_CONDITION_FIELDS = ('task_fingerprint', 'object_provenance',
                     'gate_profile', 'initial_state')


def _sequence(value, name):
    _require(isinstance(value, (list, tuple)), f'{name} には列が必要です')
    return list(value)


def _names(value, name):
    names = _sequence(value, name)
    _require(all(isinstance(item, str) and item.strip() for item in names),
             f'{name} は非空文字列の列が必要です')
    _require(len(set(names)) == len(names), f'{name} に重複があります')
    return names


def _records(value, name):
    records = {}
    for record in _sequence(value, name):
        record = validate_record(record)
        _require(record['task_id'] not in records,
                 f"{name} の task_id に重複があります: {record['task_id']}")
        records[record['task_id']] = record
    return records


def _same(left, right):
    # 1 と 1.0、真偽値と整数を取り違えないよう、型を含む JSON で比べる。
    return canonical_json_bytes(left) == canonical_json_bytes(right)


def _difference(left, right):
    value = left - right
    if type(value) is int or math.isfinite(value):
        return value
    # 有限な入力同士でも浮動小数点の範囲を超え得る。報告全体を
    # 失わず、該当成分に両値と表現できない旨を残す。
    return {'unrepresentable_difference': True,
            'recovery': left, 'evaluation': right}


def _counts(recovery, evaluation):
    return {'recovery': recovery, 'evaluation': evaluation,
            'difference': recovery - evaluation}


def _path_summary(records, expected):
    present = [records[task_id] for task_id in expected if task_id in records]
    # validate_record を通った記録は終端フラグを必ず1つ持つ。途中で
    # 切れた記録は構造不正として拒否済みで、欠落は不在の ID だけを指す。
    return {
        'record_count': len(records),
        'expected_present_count': len(present),
        'terminal_record_count': len(present),
        'terminated_count': sum(r['steps'][-1]['terminated'] for r in present),
        'truncated_count': sum(r['steps'][-1]['truncated'] for r in present),
        'missing_task_ids': [t for t in expected if t not in records],
        'unexpected_task_ids': [t for t in records if t not in set(expected)],
    }


def _terminal(record):
    last = record['steps'][-1]
    return {**{key: record['terminal'][key]
               for key in ('success', 'failure_stage', 'steps')},
            'terminated': last['terminated'], 'truncated': last['truncated']}


def _task_report(recovery, evaluation, condition_keys):
    rows, other = recovery['steps'], evaluation['steps']
    compared = min(len(rows), len(other))
    steps = []
    for left, right in zip(rows, other):
        steps.append({
            'step': left['step'],
            'action_before_gate_difference': [
                _difference(a, b) for a, b in
                zip(left['action_before_gate'], right['action_before_gate'])],
            'applied_action_difference': [
                _difference(a, b) for a, b in
                zip(left['applied_action'], right['applied_action'])],
            'distance_before_difference_m': _difference(
                left['distance_before_m'], right['distance_before_m']),
            'distance_after_difference_m': _difference(
                left['distance_after_m'], right['distance_after_m']),
            'gate_suppressed': {
                'recovery': left['gate_suppressed'],
                'evaluation': right['gate_suppressed'],
                'mismatch': left['gate_suppressed'] != right['gate_suppressed']},
            'discarded_chunk_actions_difference':
                left['discarded_chunk_actions'] - right['discarded_chunk_actions'],
        })
    missing_keys = {
        name: [key for key in condition_keys if key not in record['provenance']]
        for name, record in (('recovery', recovery), ('evaluation', evaluation))}
    terminals = {'recovery': _terminal(recovery), 'evaluation': _terminal(evaluation)}
    return {
        'task_id': recovery['task_id'],
        'condition_mismatches': [field for field in _CONDITION_FIELDS
                                 if not _same(recovery[field], evaluation[field])],
        'provenance_condition_mismatches': [
            key for key in condition_keys
            if key in recovery['provenance'] and key in evaluation['provenance']
            and not _same(recovery['provenance'][key],
                          evaluation['provenance'][key])],
        'missing_provenance_condition_keys': missing_keys,
        'step_counts': {**_counts(len(rows), len(other)), 'compared': compared},
        'missing_steps': {
            'recovery': list(range(compared, len(other))),
            'evaluation': list(range(compared, len(rows)))},
        'gate_suppressed_counts': _counts(
            sum(row['gate_suppressed'] for row in rows),
            sum(row['gate_suppressed'] for row in other)),
        'discarded_chunk_action_counts': _counts(
            sum(row['discarded_chunk_actions'] for row in rows),
            sum(row['discarded_chunk_actions'] for row in other)),
        'terminal': {**terminals,
                     'success_mismatch':
                         terminals['recovery']['success']
                         != terminals['evaluation']['success'],
                     'failure_stage_mismatch':
                         terminals['recovery']['failure_stage']
                         != terminals['evaluation']['failure_stage']},
        'steps': steps,
    }


def runner_identity_report(recovery_records, evaluation_records, *,
                           expected_task_ids, provenance_condition_keys):
    """宣言された試料について、2 経路の差分と欠落の観測を返す。

    ``expected_task_ids`` の順序で、両経路に在るタスクだけを比べる。
    期待外の記録は比較に入れず ID を残す。来歴は経路固有の欄を含み得る
    ため全体は比べず、``provenance_condition_keys`` に明示されたキーだけを
    比べ、欠けたキーは欠落として返す（空の宣言も明示できる）。タスク指紋・
    対象物来歴・ゲートプロファイル・初期状態の不一致も、差分を隠さず
    併記する。記録の真正性、同条件で実際に実行されたこと、画像や状態の
    一致は検証しない。
    """
    expected = _names(expected_task_ids, 'expected_task_ids')
    condition_keys = _names(provenance_condition_keys, 'provenance_condition_keys')
    paths = {'recovery': _records(recovery_records, 'recovery_records'),
             'evaluation': _records(evaluation_records, 'evaluation_records')}
    tasks = [_task_report(paths['recovery'][task_id], paths['evaluation'][task_id],
                          condition_keys)
             for task_id in expected
             if task_id in paths['recovery'] and task_id in paths['evaluation']]
    return {
        'schema_version': SCHEMA_VERSION,
        'difference_direction': 'recovery_minus_evaluation',
        'expected_task_ids': expected,
        'provenance_condition_keys': condition_keys,
        'expected_task_count': len(expected),
        'compared_task_count': len(tasks),
        'success_mismatch_count':
            sum(task['terminal']['success_mismatch'] for task in tasks),
        'failure_stage_mismatch_count':
            sum(task['terminal']['failure_stage_mismatch'] for task in tasks),
        'paths': {name: _path_summary(records, expected)
                  for name, records in paths.items()},
        'tasks': tasks,
    }
