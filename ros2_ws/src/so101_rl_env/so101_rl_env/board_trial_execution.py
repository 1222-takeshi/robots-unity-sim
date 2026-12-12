"""注入された教師実行関数で盤面試行を実行し、監査記録を保存する。

試行準備（層枠・指示・位置予約・繰り上げ順序）は
``board_trial_preparation``、記録の検証と保存は ``board_audit`` と
``board_audit_storage`` を必ず通す。教師の実体は持たず、呼び出し側が
注入した関数だけを呼ぶ。
"""

from collections.abc import Set
from copy import deepcopy
from pathlib import Path

from .board_adoption import _require_text
from .board_audit import validate_board_audit
from .board_audit_storage import save_board_audit
from .board_instruction_texts import generate_board_instruction_texts
from .board_instructions import _sequence
from .board_trial_preparation import (prepare_pending_board_trials,
                                      prepare_primary_board_trials)
from .exclusion_manifest import _require
from .position_reservations import check_reservations
from .reserve_promotion import promote_reserves
from .stratum_candidates import validate_stratum_candidates

_RESULT_KEYS = {'success', 'terminal_state', 'released', 'verified',
                'episode_id'}
# 採用条件（全指示が開始・成功・解放・検証済みでエピソードIDあり）
# を満たさない理由の機械的な分類。理由コードへの対応付けと、複数
# 該当した場合の優先順は呼び出し側の必須設定で、ここでは決めない。
CAUSES = ('not_attempted', 'unsuccessful', 'not_released',
          'not_verified', 'missing_episode_id')


def _execution_config(*, audit, rejection_reason_by_cause,
                      rejection_cause_priority, stop_on_first_incomplete,
                      not_attempted_reason_code, retry_number):
    _require(isinstance(rejection_reason_by_cause, dict)
             and rejection_reason_by_cause.keys() == set(CAUSES),
             '棄却理由の対応付けが全原因と過不足なく一致しません')
    for code in rejection_reason_by_cause.values():
        _require(type(code) is str
                 and code in audit['rejection_reason_codes'],
                 '棄却理由コードが許可集合にありません')
    priority = _sequence(rejection_cause_priority,
                         'rejection_cause_priority')
    _require(len(priority) == len(CAUSES)
             and all(type(item) is str for item in priority)
             and set(priority) == set(CAUSES),
             '棄却原因の優先順が全原因の並べ替えではありません')
    _require(type(stop_on_first_incomplete) is bool,
             'stop_on_first_incompleteは真偽値が必要です')
    _require(type(not_attempted_reason_code) is str
             and not_attempted_reason_code
             in audit['not_attempted_reason_codes'],
             '未実施理由コードが許可集合にありません')
    _require(type(retry_number) is int and retry_number >= 0,
             'retry_numberには0以上の整数が必要です')
    return priority


def _causes(children):
    found = set()
    for row in children:
        if not row['started']:
            found.add('not_attempted')
            continue
        if not row['success']:
            found.add('unsuccessful')
        if not row['released']:
            found.add('not_released')
        if not row['verified']:
            found.add('not_verified')
        if row['episode_id'] is None:
            found.add('missing_episode_id')
    return found


def _run_plan(plan, teacher, *, audit, reasons, priority, stop,
              not_attempted_code, retry_number):
    children, stopped = [], False
    for instruction in plan['instructions']:
        child = {'instruction_id': instruction['instruction_id'],
                 'template_id': instruction['template_id']}
        if stopped:
            child.update(started=False, success=None, terminal_state=None,
                         released=None, verified=None, episode_id=None,
                         not_attempted_reason_code=not_attempted_code)
            children.append(child)
            continue
        # 教師が計画を書き換えても記録と後続試行へ影響させない。
        result = teacher(deepcopy(plan['candidate']),
                         deepcopy(instruction))
        _require(isinstance(result, dict)
                 and result.keys() == _RESULT_KEYS,
                 '教師結果のキーが一致しません')
        for key in ('success', 'released', 'verified'):
            _require(type(result[key]) is bool,
                     f'教師結果の{key}は真偽値が必要です')
        _require(type(result['terminal_state']) is str
                 and result['terminal_state'] in audit['terminal_states'],
                 '教師結果の終端状態が許可集合にありません')
        if result['episode_id'] is not None:
            _require_text(result['episode_id'], 'episode_id')
        child.update(result, started=True, not_attempted_reason_code=None)
        children.append(child)
        stopped = stop and bool(_causes([child]))
    causes = _causes(children)
    return {
        'candidate_id': plan['candidate']['candidate_id'],
        'group_id': plan['candidate']['group_id'],
        'retry_number': retry_number,
        'allowed_instruction_ids': [
            row['instruction_id'] for row in plan['instructions']],
        'instructions': children,
        'outcome': 'rejected' if causes else 'adopted',
        'rejection_reason_code': next(
            (reasons[cause] for cause in priority if cause in causes),
            None),
        'episode_ids': [row['episode_id'] for row in children
                        if row['episode_id'] is not None]}


def execute_board_trials(
        frames, candidates, *, teacher, trial_inputs, ledger_path,
        audit_path, excluded_keys, expected_count, allowed_combinations,
        forbidden_combinations, allowed_template_ids,
        forbidden_template_ids, language, terminal_states,
        rejection_reason_codes, not_attempted_reason_codes,
        rejection_reason_by_cause, rejection_cause_priority,
        stop_on_first_incomplete, not_attempted_reason_code,
        retry_number):
    """通常候補と繰り上げ待ち予備を順に試行し、監査記録を保存する。

    ``teacher(candidate, instruction)`` は注入された実行関数で、
    ``success``・``terminal_state``・``released``・``verified``・
    ``episode_id`` だけの辞書を返す。試行できる候補の決定、指示の
    検証、位置予約は試行準備の2入口を必ず通し、通常候補の採否が
    揃ってから繰り上げ待ち予備だけを、待ちがなくなるまで繰り返す。
    枠が埋まった後の予備や他層の予備は試行せず、不足は返り値の
    層別状態に残す。``trial_inputs`` は未使用になり得る予備も含め
    全候補と過不足なく一致する明示入力で、全盤面の指示を設定の
    検証とともに予約・教師実行の前に確かめる。全候補の位置予約も
    同じ時点で ``check_reservations`` により書き込みなしで検査する
    ため、結果的に使われない予備でも、除外位置や台帳との衝突で
    予約できなければ開始前に拒否する。この検査は予約を確保せず、
    開始後の台帳への並行書き込みとの競合は防げない（その場合は
    繰り上げ時の予約が失敗し、監査記録は保存されない）。

    採用は監査記録の条件（全指示が開始・成功・解放・検証済みで
    エピソードIDあり）のみで部分採用はしない。満たさない原因は
    ``CAUSES`` へ機械的に分け、理由コードへの対応付け
    ``rejection_reason_by_cause`` と複数該当時の
    ``rejection_cause_priority``、最初の未完了で残りを未実施にするか
    ``stop_on_first_incomplete``、その未実施理由、再試行番号は
    すべて既定なしの必須設定とし、未対応・余分・許可集合外は
    予約前に明示拒否する。件数・組み合わせ・テンプレート・言語・
    理由コード等の集合も既定なし必須で、層・枠数・予備上限・種・
    候補上限・再試行上限・具体的な盤面数や指示数は固定しない。
    再試行そのものは行わず、各候補は高々1回だけ試行する。

    監査記録は全試行後に検証して ``audit_path`` へ新規保存し、
    既存ファイルがあれば予約・教師実行の前に拒否する。教師の例外や
    不正な結果、エピソードIDの重複では記録を保存せず停止するが、
    済んだ位置予約と教師側の副作用は戻さない。保証するのは順序・
    予約・記録の整合性だけで、教師結果の真正性、抽選や設定の
    正しさ、距離条件、不足への対処は範囲外である。
    """
    _require(callable(teacher), 'teacherには実行関数が必要です')
    _require(not Path(audit_path).exists(),
             '監査記録の保存先が既にあります')
    ledger = Path(ledger_path).expanduser().resolve()
    _require(Path(audit_path).expanduser().resolve()
             not in (ledger, Path(f'{ledger}.lock')),
             '監査記録と位置予約台帳の保存先が同じです')
    _require(isinstance(excluded_keys, Set),
             'excluded_keysは集合が必要です')
    # 教師実行中の呼び出し側の書き換えや単回走査の入力に左右されない
    # よう、繰り返し使う値はすべて先に確定して控える。
    excluded_keys = set(excluded_keys)
    rejection_reason_by_cause = (dict(rejection_reason_by_cause)
                                 if isinstance(rejection_reason_by_cause,
                                               dict)
                                 else rejection_reason_by_cause)
    frames = deepcopy(_sequence(frames, 'frames'))
    candidates = deepcopy(_sequence(candidates, 'candidates'))
    common = {
        'expected_count': expected_count, 'language': language,
        **{key: deepcopy(_sequence(value, key)) for key, value in {
            'allowed_combinations': allowed_combinations,
            'forbidden_combinations': forbidden_combinations,
            'allowed_template_ids': allowed_template_ids,
            'forbidden_template_ids': forbidden_template_ids}.items()}}
    audit = {key: deepcopy(_sequence(value, key)) for key, value in {
        'terminal_states': terminal_states,
        'rejection_reason_codes': rejection_reason_codes,
        'not_attempted_reason_codes': not_attempted_reason_codes}.items()}
    # 集合自体の検証（未知・重複・空文字）も予約前に済ませる。
    validate_board_audit(
        [], allowed_template_ids=common['allowed_template_ids'], **audit)
    priority = _execution_config(
        audit=audit, rejection_reason_by_cause=rejection_reason_by_cause,
        rejection_cause_priority=rejection_cause_priority,
        stop_on_first_incomplete=stop_on_first_incomplete,
        not_attempted_reason_code=not_attempted_reason_code,
        retry_number=retry_number)

    strata = validate_stratum_candidates(frames, candidates)
    rows = [row for stratum in strata
            for row in stratum['primary'] + stratum['reserve']]
    inputs, reservations = {}, set()
    for row in _sequence(trial_inputs, 'trial_inputs'):
        _require(isinstance(row, dict) and row.keys() == {
            'candidate_id', 'reservation_id', 'assignments'},
            '試行入力のキーが一致しません')
        for key in ('candidate_id', 'reservation_id'):
            _require_text(row[key], key)
        _require(row['candidate_id'] not in inputs,
                 '試行入力の候補IDに重複があります')
        _require(row['reservation_id'] not in reservations,
                 '試行入力の予約IDに重複があります')
        reservations.add(row['reservation_id'])
        inputs[row['candidate_id']] = dict(row, assignments=deepcopy(
            _sequence(row['assignments'], 'assignments')))
    _require(inputs.keys() == {row['candidate_id'] for row in rows},
             '試行入力が全候補と過不足なく一致しません')
    for row in rows:
        generate_board_instruction_texts(
            {key: row[key] for key in ('group_id', 'color', 'block_pos')},
            assignments=inputs[row['candidate_id']]['assignments'],
            **common)
    # 繰り上げ時に予約できないと実行済みの記録を失うため、先に調べる。
    if rows:
        check_reservations(ledger_path, [
            {'reservation_id': inputs[row['candidate_id']]['reservation_id'],
             **{key: row[key]
                for key in ('purpose', 'group_id', 'block_pos')}}
            for row in rows], excluded_keys)

    records = []

    def run(plans):
        for plan in plans:
            records.append(_run_plan(
                plan, teacher, audit=audit,
                reasons=rejection_reason_by_cause, priority=priority,
                stop=stop_on_first_incomplete,
                not_attempted_code=not_attempted_reason_code,
                retry_number=retry_number))
            # エピソードIDの重複等は次の盤面を実行する前に止める。
            validate_board_audit(
                records,
                allowed_template_ids=common['allowed_template_ids'],
                **audit)

    run(prepare_primary_board_trials(
        frames, candidates, ledger_path=ledger_path,
        excluded_keys=excluded_keys,
        trial_inputs=[inputs[row['candidate_id']] for stratum in strata
                      for row in stratum['primary']],
        **common))
    while True:
        strata = promote_reserves(
            frames, candidates, records,
            allowed_template_ids=common['allowed_template_ids'], **audit)
        pending = [row for stratum in strata
                   for row in stratum['pending_reserves']]
        if not pending:
            break
        run(prepare_pending_board_trials(
            frames, candidates, records, ledger_path=ledger_path,
            excluded_keys=excluded_keys,
            trial_inputs=[inputs[row['candidate_id']] for row in pending],
            **common, **audit))
    save_board_audit(
        audit_path, records,
        allowed_template_ids=common['allowed_template_ids'], **audit)
    return {'records': records, 'strata': strata}
