"""検証済み盤面候補を位置予約済みの試行計画へ配線する。

教師実行そのものは含まない。返る計画はすべて位置予約台帳への
記録が済んだ盤面だけであり、予約なしで計画を得る入口はない。
"""

from pathlib import Path

from .board_audit import validate_board_audit
from .board_adoption import _require_text
from .board_instruction_texts import generate_board_instruction_texts
from .board_instructions import _sequence
from .exclusion_manifest import _coordinate_key, _require
from .position_reservations import _parse, reserve
from .reserve_promotion import promote_reserves
from .stratum_candidates import validate_stratum_candidates

_INPUT_KEYS = {'candidate_id', 'reservation_id', 'assignments'}
_LIST_SETTINGS = (
    'allowed_combinations', 'forbidden_combinations',
    'allowed_template_ids', 'forbidden_template_ids')


def _prepare(eligible, *, ledger_path, excluded_keys, trial_inputs,
             expected_count, language, **settings):
    # 反復可能オブジェクトの設定を盤面ごとに使い直せるよう先に確定する。
    settings = {key: _sequence(settings[key], key)
                for key in _LIST_SETTINGS}
    _require(type(expected_count) is int and expected_count >= 1,
             'expected_countには1以上の整数が必要です')
    inputs, reservations = {}, set()
    for row in _sequence(trial_inputs, 'trial_inputs'):
        _require(isinstance(row, dict) and row.keys() == _INPUT_KEYS,
                 '試行入力のキーが一致しません')
        for key in ('candidate_id', 'reservation_id'):
            _require_text(row[key], key)
        _require(row['candidate_id'] not in inputs,
                 '試行入力の候補IDに重複があります')
        _require(row['reservation_id'] not in reservations,
                 '試行入力の予約IDに重複があります')
        inputs[row['candidate_id']] = row
        reservations.add(row['reservation_id'])
    _require(inputs.keys() == {row['candidate_id'] for row in eligible},
             '試行入力が試行できる候補と過不足なく一致しません')
    if not eligible:
        return []

    # 恒久的な予約の前に全盤面の指示を検証し、不正な設定で位置を
    # 消費しない。計画自体は一括予約が成功した場合にだけ返す。
    plans, rows = [], []
    for candidate in eligible:
        trial = inputs[candidate['candidate_id']]
        instructions = generate_board_instruction_texts(
            {key: candidate[key]
             for key in ('group_id', 'color', 'block_pos')},
            expected_count=expected_count,
            assignments=trial['assignments'], language=language,
            **settings)
        row = {'reservation_id': trial['reservation_id'],
               'purpose': candidate['purpose'],
               'group_id': candidate['group_id'],
               'block_pos': list(candidate['block_pos'])}
        rows.append(row)
        plans.append({
            'candidate': dict(candidate,
                              block_pos=list(candidate['block_pos'])),
            'instructions': instructions})
    stored = reserve(ledger_path, rows, excluded_keys)
    _require(stored == rows, '位置予約の記録が試行計画と一致しません')
    for plan, row in zip(plans, stored):
        plan['reservation'] = row
    return plans


def _require_settled_reservations(ledger_path, settled):
    if not settled:
        return
    try:
        content = Path(ledger_path).expanduser().resolve().read_bytes()
    except FileNotFoundError as error:
        raise ValueError(
            '採否確定済み盤面の位置予約台帳がありません') from error
    rows = _parse(content)[0].values()
    owners = {(row['purpose'], row['group_id'],
               _coordinate_key(row['block_pos'], 'block_pos'))
              for row in rows}
    # 予約は恒久なので、ここで確認した記録が予約時に消えることはない。
    _require(all((row['purpose'], row['group_id'],
                  _coordinate_key(row['block_pos'], 'block_pos')) in owners
                 for row in settled),
             '採否確定済み盤面に位置予約のないものがあります')


def prepare_primary_board_trials(
        frames, candidates, *, ledger_path, excluded_keys, trial_inputs,
        expected_count, allowed_combinations, forbidden_combinations,
        allowed_template_ids, forbidden_template_ids, language):
    """通常候補の全件を固定順に、位置予約済み試行計画として返す。

    層枠・候補は ``validate_stratum_candidates``、指示は
    ``generate_board_instruction_texts``、予約は位置予約台帳を必ず
    通す。``trial_inputs`` は候補ごとの予約IDと指示割当で、登録
    された通常候補と過不足なく一致しなければならないため、通常
    候補の飛ばしや予備の先行試行はできない。入力順によらず層枠表
    の順・層内の抽選順昇順で返す。全盤面の指示を検証してから
    一括予約するので、不正な指示・除外位置・位置衝突では台帳を
    変えず計画も返さない。通常候補がなければ台帳に触れず空を返す。

    層の定義・枠数・端数・予備上限・種は枠表と候補、件数・許可／
    禁止の組み合わせとテンプレート・言語・除外キーは既定なしの
    必須設定、テンプレート割当と予約IDは候補ごとの明示入力とし、
    未確定値は固定しない。保証するのは入力の整合性、順序、予約
    済みであることだけで、抽選や設定の真正性、距離条件、教師実行
    とその結果、採否記録の作成・保存は範囲外である。採否記録を
    受け取らないため、同じ通常候補を再び準備すべきかも決めない。
    """
    strata = validate_stratum_candidates(frames, candidates)
    return _prepare(
        [row for stratum in strata for row in stratum['primary']],
        ledger_path=ledger_path, excluded_keys=excluded_keys,
        trial_inputs=trial_inputs, expected_count=expected_count,
        allowed_combinations=allowed_combinations,
        forbidden_combinations=forbidden_combinations,
        allowed_template_ids=allowed_template_ids,
        forbidden_template_ids=forbidden_template_ids,
        language=language)


def prepare_pending_board_trials(
        frames, candidates, audit_records, *, ledger_path, excluded_keys,
        trial_inputs, expected_count, allowed_combinations,
        forbidden_combinations, allowed_template_ids,
        forbidden_template_ids, language, terminal_states,
        rejection_reason_codes, not_attempted_reason_codes):
    """繰り上げ待ち予備の全件だけを位置予約済み試行計画として返す。

    採否記録は ``validate_board_audit``、繰り上げ範囲は
    ``promote_reserves`` を必ず通すため、通常候補が未確定、部分
    成功を採用とした記録、固定順を飛ばした予備の記録は拒否される。
    記録済み盤面の指示件数も明示された ``expected_count`` と一致
    しなければならず、採否確定済みの全盤面には同じ用途・盤面・
    位置キーの予約が台帳になければならない（予約なし試行の記録で
    順序を進めない）。``trial_inputs`` は待ち予備と過不足なく
    一致する必要があり、待ちの飛ばし、未使用予備・通常候補・採否
    確定済み候補の試行はできない。指示検証、一括予約、順序、
    未確定値を固定しない点は通常候補側と同じで、理由コード等の
    集合も既定なし必須設定として受ける。待ちがなければ台帳を
    変えず空を返す。採否が確定したら記録を足して再び呼ぶ。

    保証するのは入力の整合性、繰り上げ順序、予約済みであること
    だけで、抽選・教師結果・設定の真正性、距離条件、教師実行、
    採否記録の作成・保存は範囲外である。記録済み盤面の割当自体は
    受け取らないため、その指示ID・置き場との照合もしない。
    """
    settings = {
        'allowed_combinations': allowed_combinations,
        'forbidden_combinations': forbidden_combinations,
        'allowed_template_ids': _sequence(
            allowed_template_ids, 'allowed_template_ids'),
        'forbidden_template_ids': forbidden_template_ids}
    audit_settings = {
        key: _sequence(value, key) for key, value in {
            'terminal_states': terminal_states,
            'rejection_reason_codes': rejection_reason_codes,
            'not_attempted_reason_codes':
                not_attempted_reason_codes}.items()}
    records = validate_board_audit(
        _sequence(audit_records, 'audit_records'),
        allowed_template_ids=settings['allowed_template_ids'],
        **audit_settings)
    _require(type(expected_count) is int and expected_count >= 1,
             'expected_countには1以上の整数が必要です')
    _require(all(len(record['instructions']) == expected_count
                 for record in records),
             '採否記録の指示件数が一致しません')
    strata = promote_reserves(
        frames, candidates, records,
        allowed_template_ids=settings['allowed_template_ids'],
        **audit_settings)
    _require_settled_reservations(ledger_path, [
        row for stratum in strata
        for row in stratum['adopted'] + stratum['rejected']])
    return _prepare(
        [row for stratum in strata
         for row in stratum['pending_reserves']],
        ledger_path=ledger_path, excluded_keys=excluded_keys,
        trial_inputs=trial_inputs, expected_count=expected_count,
        language=language, **settings)
