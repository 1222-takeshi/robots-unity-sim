"""保存済みの盤面監査記録を候補と指示割当に照合する。"""

from copy import deepcopy

from .board_adoption import _require_text
from .board_audit_storage import load_board_audit
from .board_instructions import (
    _combinations, _sequence, _templates, expand_board_instructions,
)
from .exclusion_manifest import _require
from .reserve_promotion import promote_reserves
from .stratum_candidates import validate_stratum_candidates


def load_verified_board_audit(
        frames, candidates, *, audit_path, candidate_assignments,
        expected_count, allowed_combinations, forbidden_combinations,
        allowed_template_ids, forbidden_template_ids, terminal_states,
        rejection_reason_codes, not_attempted_reason_codes):
    """通常候補の採否が確定した保存済み監査記録を順に返す。

    execute_board_trials が保存するような記録が対象で、繰り上げ
    待ちや未使用の予備は残っていてよい。割当は記録のある候補に
    限り、各候補に1件ずつ必要。候補から展開した指示の順序と各
    テンプレートを照合し、構造や整合性の違反は ValueError とする。

    記録に置き場色がないため、置き場との対応は割当の展開を通じて
    のみ確かめる。割当・設定・教師結果の真正性、予約、除外、
    距離条件、指示文の生成は検証しない。
    """
    frames = deepcopy(_sequence(frames, 'frames'))
    candidates = deepcopy(_sequence(candidates, 'candidates'))
    audit = {key: deepcopy(_sequence(value, key)) for key, value in {
        'allowed_template_ids': allowed_template_ids,
        'terminal_states': terminal_states,
        'rejection_reason_codes': rejection_reason_codes,
        'not_attempted_reason_codes': not_attempted_reason_codes}.items()}
    expansion = {key: deepcopy(_sequence(value, key)) for key, value in {
        'allowed_combinations': allowed_combinations,
        'forbidden_combinations': forbidden_combinations,
        'forbidden_template_ids': forbidden_template_ids}.items()}

    strata = validate_stratum_candidates(frames, candidates)
    records = load_board_audit(audit_path, **audit)
    promote_reserves(frames, candidates, records, **audit)
    known = {row['candidate_id']: row for stratum in strata
             for role in ('primary', 'reserve') for row in stratum[role]}

    assignments = {}
    for row in _sequence(candidate_assignments, 'candidate_assignments'):
        _require(isinstance(row, dict) and row.keys() == {
            'candidate_id', 'assignments'}, '候補別割当のキーが一致しません')
        candidate_id = row['candidate_id']
        _require(type(candidate_id) is str, 'candidate_idには文字列が必要です')
        _require_text(candidate_id, 'candidate_id')
        _require(candidate_id not in assignments, '候補別割当の候補IDに重複があります')
        assignments[candidate_id] = deepcopy(
            _sequence(row['assignments'], 'assignments'))
    _require(assignments.keys() == {row['candidate_id'] for row in records},
             '候補別割当が監査記録の候補と過不足なく一致しません')

    if not records:
        # 展開する盤面がない場合も設定を検証する。
        _require(type(expected_count) is int and expected_count >= 1,
                 'expected_countには1以上の整数が必要です')
        allowed = _combinations(
            expansion['allowed_combinations'], 'allowed_combinations')
        forbidden = _combinations(
            expansion['forbidden_combinations'], 'forbidden_combinations')
        _require(not allowed & forbidden,
                 '許可と禁止の組み合わせが重なっています')
        templates = _templates(
            audit['allowed_template_ids'], 'allowed_template_ids')
        banned = _templates(
            expansion['forbidden_template_ids'], 'forbidden_template_ids')
        _require(not templates & banned,
                 '許可と禁止のテンプレートが重なっています')
        _require(bool(templates), 'allowed_template_idsには1件以上が必要です')

    for record in records:
        candidate_id = record['candidate_id']
        candidate = known[candidate_id]
        board = {key: candidate[key] for key in ('group_id', 'color',
                                                 'block_pos')}
        expanded = expand_board_instructions(
            board,
            assignments=assignments[candidate_id],
            expected_count=expected_count,
            allowed_template_ids=audit['allowed_template_ids'], **expansion)
        ids = [row['instruction_id'] for row in expanded]
        children = record['instructions']
        _require(record['allowed_instruction_ids'] == ids,
                 '許可指示IDの順序が割当と一致しません')
        _require([row['instruction_id'] for row in children] == ids,
                 '指示別記録の順序が割当と一致しません')
        _require([row['template_id'] for row in children] ==
                 [row['template_id'] for row in expanded],
                 '指示別記録のテンプレートが割当と一致しません')
    return records
