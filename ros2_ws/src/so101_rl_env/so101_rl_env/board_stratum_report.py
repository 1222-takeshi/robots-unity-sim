"""層枠・候補・採否記録から候補順と層別棄却内訳を再構築する。"""

from .board_instructions import _sequence
from .reserve_promotion import promote_reserves

_CONFIG_KEYS = ('allowed_template_ids', 'terminal_states',
                'rejection_reason_codes', 'not_attempted_reason_codes')
_STATUS_KEYS = (('adopted', 'adopted'), ('rejected', 'rejected'),
                ('pending_reserves', 'pending'),
                ('unused_reserves', 'unused'))


def reconstruct_board_strata(frames, candidates, audit_records, *,
                             allowed_template_ids, terminal_states,
                             rejection_reason_codes,
                             not_attempted_reason_codes):
    """検証済み入力だけから、層ごとの候補順・件数・棄却内訳を返す。

    層枠表・候補・採否記録の整合性、通常候補の採否確定、同層予備の
    固定順繰り上げは ``promote_reserves`` を必ず通す。したがって部分
    採用の盤面、許可外テンプレートや理由コード、候補列にない記録、
    順序を飛ばした予備の記録は、件数に混ぜず明示拒否する。層の定義
    集合・端数反映後の枠数・予備上限は層枠表、種と抽選順は各候補、
    理由コード等の具体集合は既定なし必須設定として受け、全体件数・
    指示数・層別試料数・棄却許容・合否は固定も判定もしない。

    候補順は役割ごとに抽選順昇順で返す（既存検証が層・役割内の
    抽選順重複を拒否するため同値は無い）。層間・役割間の採番方法は
    未確定のため、通常と予備を抽選順で混ぜた一つの順序は作らない。
    棄却内訳は設定順に、出現しない理由コードも0件で含める。
    ``shortage_after_pending`` は繰り上げ待ちがすべて採用されても残る
    不足で、不足を他層で埋めたことにしない。あわせて通常候補の
    登録不足と、予備上限に対する登録余地を観測量として返す。登録
    余地は追加の適格候補を確保できることを示さない。

    保証するのは入力記録からの決定的な再構築のみで、実際の抽選、
    種・抽選順・教師結果の真正性、座標からの再分類、予約済み位置・
    確保組み合わせ・距離条件の照合、不足への対処は範囲外である。
    """
    config = {key: _sequence(value, key) for key, value in zip(
        _CONFIG_KEYS, (allowed_template_ids, terminal_states,
                       rejection_reason_codes,
                       not_attempted_reason_codes))}
    records = _sequence(audit_records, 'audit_records')
    strata = promote_reserves(frames, candidates, records, **config)
    # 検証を通過した記録だけを引くため、候補IDは一意で理由も設定内。
    reasons = {row['candidate_id']: row['rejection_reason_code']
               for row in records}

    result = []
    for stratum in strata:
        order = {'primary': [], 'reserve': []}
        counts = {status: 0 for _, status in _STATUS_KEYS}
        rejection = {code: 0 for code in config['rejection_reason_codes']}
        for key, status in _STATUS_KEYS:
            for row in stratum[key]:
                reason = (reasons[row['candidate_id']]
                          if status == 'rejected' else None)
                if reason is not None:
                    rejection[reason] += 1
                counts[status] += 1
                order[row['role']].append({
                    'candidate_id': row['candidate_id'],
                    'group_id': row['group_id'],
                    'draw_order': row['draw_order'],
                    'seed': row['seed'],
                    'status': status,
                    'rejection_reason_code': reason,
                })
        for rows in order.values():
            rows.sort(key=lambda row: row['draw_order'])
        report = {key: stratum[key] for key in (
            'color', 'radius', 'direction', 'slots', 'reserve_limit')}
        report.update({
            'primary_registered': len(order['primary']),
            'reserve_registered': len(order['reserve']),
            'counts': counts,
            'rejection_reason_counts': rejection,
            'remaining_slots': stratum['remaining_slots'],
            'shortage_after_pending': stratum['shortage_after_pending'],
            'primary_registration_shortage':
                stratum['slots'] - len(order['primary']),
            'reserve_registration_headroom':
                stratum['reserve_limit'] - len(order['reserve']),
            'candidate_order': order,
        })
        result.append(report)
    return result
