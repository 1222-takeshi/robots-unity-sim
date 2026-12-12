"""採否確定済みの候補から同層予備の繰り上げだけを検証・決定する。"""

from .board_audit import validate_board_audit
from .exclusion_manifest import _require
from .stratum_candidates import validate_stratum_candidates


def promote_reserves(frames, candidates, audit_records, *,
                     allowed_template_ids, terminal_states,
                     rejection_reason_codes, not_attempted_reason_codes):
    """層ごとに採用・棄却・繰り上げ待ち予備・残不足を返す。

    層枠表と候補は ``validate_stratum_candidates``、採否記録は
    ``validate_board_audit`` を必ず通す。使う値はすべて呼び出し側
    が明示し、暗黙の既定値は持たない。層の定義集合・端数配分を
    反映した層ごとの枠数・予備上限は層枠表、種は各候補、理由
    コード等の具体集合は必須設定として受ける。全体件数や再試行
    上限はこの層では受け取らず、値も固定しない。検証済みでない
    候補や採否を受け付ける入口も持たない。

    通常候補は登録された全件に採否確定済みの記録が要る（記録の
    欠落は未確定採否として拒否し、採用・棄却以外は監査検証が
    拒否する）。記録の候補 ID が候補列にない場合と、盤面 ID が
    候補と食い違う場合も拒否する。候補 ID の重複は候補・記録の
    両検証が拒否するため、同じ候補の二重計上・二重繰り上げは
    起きない。

    予備は同層の抽選順昇順でのみ消費し、他層へ振り替えない。
    固定順で数えた予備が繰り上げできるのは、その位置が「通常
    候補の採否後の空き＋それより前の予備の棄却数」の範囲内の
    場合のみとする。したがって順序を飛ばした予備や、枠が埋まっ
    た後の予備の採否記録は棄却記録でも拒否し、採用は枠数を
    超えない。一方、空きの数まで同時に繰り上げた予備の採否が
    固定順と違う順で確定することは許す。範囲内で記録のない予備
    を ``pending_reserves`` として繰り上げるが、これは採用では
    なく、採否が確定したら記録を足して再び呼ぶ。
    ``remaining_slots`` は採用後の空き、``shortage_after_pending``
    は繰り上げ待ちがすべて採用されても残る不足で、不足を他層や
    上限外の予備で埋めたことにしない。

    保証するのは入力した枠表・候補・採否記録の整合性と上記の
    順序のみで、実際の抽選、種・抽選順・教師結果の真正性、
    座標からの再分類、除外・位置予約、予約／教師配線、保存は
    検証しない。通常候補の採否が揃う前の先行繰り上げも対象外で
    ある。
    """
    strata = validate_stratum_candidates(frames, candidates)
    records = validate_board_audit(
        audit_records, allowed_template_ids=allowed_template_ids,
        terminal_states=terminal_states,
        rejection_reason_codes=rejection_reason_codes,
        not_attempted_reason_codes=not_attempted_reason_codes)
    known = {row['candidate_id']: row for stratum in strata
             for role in ('primary', 'reserve') for row in stratum[role]}
    outcomes = {}
    for record in records:
        row = known.get(record['candidate_id'])
        _require(row is not None, '候補列にない候補の採否記録があります')
        _require(record['group_id'] == row['group_id'],
                 '採否記録の盤面IDが候補と一致しません')
        outcomes[record['candidate_id']] = record['outcome']

    result = []
    for stratum in strata:
        adopted, rejected = [], []
        for row in stratum['primary']:
            outcome = outcomes.get(row['candidate_id'])
            _require(outcome is not None,
                     '通常候補に採否未確定のものがあります')
            (adopted if outcome == 'adopted' else rejected).append(row)
        # 位置 < 当初の空き + それより前の予備棄却数、が繰り上げ
        # できる範囲。同時に繰り上げた予備の完了順は問わない。
        vacancies = stratum['slots'] - len(adopted)
        pending, unused, reserve_rejections = [], [], 0
        for index, candidate in enumerate(stratum['reserve']):
            eligible = index < vacancies + reserve_rejections
            outcome = outcomes.get(candidate['candidate_id'])
            if outcome is None:
                (pending if eligible else unused).append(candidate)
                continue
            _require(eligible, '固定順と枠の空きでは繰り上げできない'
                               '予備の採否記録があります')
            if outcome == 'adopted':
                adopted.append(candidate)
            else:
                rejected.append(candidate)
                reserve_rejections += 1
        remaining = stratum['slots'] - len(adopted)
        row = {key: stratum[key] for key in (
            'color', 'radius', 'direction', 'slots', 'reserve_limit')}
        row.update({
            'adopted': adopted,
            'rejected': rejected,
            'pending_reserves': pending,
            'unused_reserves': unused,
            'remaining_slots': remaining,
            'shortage_after_pending': remaining - len(pending),
        })
        result.append(row)
    return result
