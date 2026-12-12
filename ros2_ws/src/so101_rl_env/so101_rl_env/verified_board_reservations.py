"""保存済みの盤面監査記録を位置予約台帳の行に照合する。"""

from copy import deepcopy
from pathlib import Path

from .board_adoption import _require_text
from .board_instructions import _sequence
from .exclusion_manifest import _coordinate_key, _require
from .position_reservations import _parse
from .stratum_candidates import validate_stratum_candidates
from .verified_board_audit import load_verified_board_audit


def load_verified_board_reservations(
        frames, candidates, *, audit_path, ledger_path, recorded_trials,
        expected_count, allowed_combinations, forbidden_combinations,
        allowed_template_ids, forbidden_template_ids, terminal_states,
        rejection_reason_codes, not_attempted_reason_codes):
    """保存監査の順に記録と明示予約IDに対応する台帳行のコピーを返す。

    recorded_trials は記録候補と過不足なく一致する明示入力とする。
    台帳は一度だけ読み、用途・盤面ID・既存の丸め位置キーを照合する。
    照合に無関係な台帳行は許容する。
    有効な空の監査記録では、台帳に触れず空のリストを返す。

    割当・予約ID対応・設定・教師結果の真正性、除外マニフェストとの
    衝突、距離条件、指示文生成は検証しない。台帳行には run ID・候補ID
    がないため、どの run・候補のための予約かも検証しない。未記録候補
    の予約有無と、同じ用途・盤面の追加行の是非も対象外である。
    """
    frames = deepcopy(_sequence(frames, 'frames'))
    candidates = deepcopy(_sequence(candidates, 'candidates'))
    assignments, reservation_ids, seen = [], {}, set()
    for trial in _sequence(recorded_trials, 'recorded_trials'):
        _require(isinstance(trial, dict) and trial.keys() == {
            'candidate_id', 'reservation_id', 'assignments'},
            '記録済み試行入力のキーが一致しません')
        candidate_id, reservation_id = (trial['candidate_id'],
                                        trial['reservation_id'])
        for field, value in (('candidate_id', candidate_id),
                             ('reservation_id', reservation_id)):
            _require(type(value) is str, f'{field}には文字列が必要です')
            _require_text(value, field)
        _require(candidate_id not in reservation_ids, '候補IDに重複があります')
        _require(reservation_id not in seen, '予約IDに重複があります')
        reservation_ids[candidate_id] = reservation_id
        seen.add(reservation_id)
        assignments.append({'candidate_id': candidate_id, 'assignments':
                            _sequence(trial['assignments'], 'assignments')})

    records = load_verified_board_audit(
        frames, candidates, audit_path=audit_path,
        candidate_assignments=assignments, expected_count=expected_count,
        allowed_combinations=allowed_combinations,
        forbidden_combinations=forbidden_combinations,
        allowed_template_ids=allowed_template_ids,
        forbidden_template_ids=forbidden_template_ids,
        terminal_states=terminal_states,
        rejection_reason_codes=rejection_reason_codes,
        not_attempted_reason_codes=not_attempted_reason_codes)
    if not records:
        return []

    strata = validate_stratum_candidates(frames, candidates)
    known = {row['candidate_id']: row for stratum in strata
             for role in ('primary', 'reserve') for row in stratum[role]}
    try:
        content = Path(ledger_path).expanduser().read_bytes()
    except FileNotFoundError as error:
        raise ValueError('位置予約台帳がありません') from error
    except (TypeError, OSError, RuntimeError, ValueError) as error:
        raise ValueError(f'位置予約台帳を読めません: {error}') from error
    rows, _ = _parse(content)

    result = []
    for record in records:
        candidate_id = record['candidate_id']
        candidate = known[candidate_id]
        rid = reservation_ids[candidate_id]
        row = rows.get(rid)
        _require(row is not None, f'台帳に予約ID {rid} がありません')
        for key in ('purpose', 'group_id'):
            _require(row[key] == candidate[key],
                     f'予約ID {rid} の {key} が候補と一致しません')
        _require(_coordinate_key(row['block_pos'], '予約位置') ==
                 _coordinate_key(candidate['block_pos'], '候補位置'),
                 f'予約ID {rid} の位置が候補と一致しません')
        result.append({'record': record, 'reservation': deepcopy(row)})
    return result
