"""保存監査と位置予約を照合した盤面の距離を観測する。"""

from collections.abc import Iterator
from copy import deepcopy

from .board_adoption import _require_text
from .board_instructions import _sequence
from .board_set_distance_report import report_board_set_distances
from .exclusion_manifest import _require
from .nearest_position_distances import _axes
from .stratum_candidates import validate_stratum_candidates
from .verified_board_reservations import load_verified_board_reservations


def report_verified_board_distances(
        frames, candidates, *, audit_path, ledger_path, recorded_trials,
        candidate_zone_centers, expected_count, allowed_combinations,
        forbidden_combinations, allowed_template_ids, forbidden_template_ids,
        terminal_states, rejection_reason_codes, not_attempted_reason_codes,
        axes, metric):
    """保存監査順の予約照合結果と距離の生観測を返す。

    verified と distances は、採否を問わず全監査記録を含む。
    監査記録が空なら台帳に触れず、軸と計量を検証して distances を
    None とする。置き場中心の申告は記録候補と過不足なく一致させる。
    割当と置き場中心は照合前にコピーし、コピー後の呼び出し側の変更は
    反映しない。置き場中心の反復子を読み切るまでの中心の変更は防がない。

    割当・予約ID対応・設定・教師結果・置き場中心の真正性、中心と
    実環境や解決済み定義との一致、除外マニフェストとの衝突、指示文
    生成、未記録候補の予約と距離、台帳行の run・候補への帰属、
    同時書き込み時の一貫性は検証しない。台帳全体の衝突確認は
    final_position_check の担当とする。距離による判定は行わない。
    """
    frames = deepcopy(_sequence(frames, 'frames'))
    candidates = deepcopy(_sequence(candidates, 'candidates'))
    trials = []
    for trial in _sequence(recorded_trials, 'recorded_trials'):
        if isinstance(trial, dict) and 'assignments' in trial:
            trial = dict(trial, assignments=_sequence(
                trial['assignments'], 'assignments'))
        trials.append(deepcopy(trial))
    settings = {
        name: deepcopy(_sequence(value, name))
        for name, value in (
            ('allowed_combinations', allowed_combinations),
            ('forbidden_combinations', forbidden_combinations),
            ('allowed_template_ids', allowed_template_ids),
            ('forbidden_template_ids', forbidden_template_ids),
        )
    }
    centers = {}
    for row in _sequence(candidate_zone_centers, 'candidate_zone_centers'):
        _require(isinstance(row, dict) and row.keys() == {
            'candidate_id', 'zone_centers'}, '置き場中心の申告キーが一致しません')
        candidate_id = row['candidate_id']
        _require(type(candidate_id) is str, 'candidate_idには文字列が必要です')
        _require_text(candidate_id, 'candidate_id')
        _require(candidate_id not in centers, '置き場中心の候補IDに重複があります')
        centers[candidate_id] = deepcopy(row['zone_centers'])
    axes = _axes(list(axes) if isinstance(axes, Iterator) else axes)
    _require(isinstance(metric, str) and metric == 'euclidean',
             'metric は euclidean のみ対応します')

    verified = load_verified_board_reservations(
        frames, candidates, audit_path=audit_path, ledger_path=ledger_path,
        recorded_trials=trials, expected_count=expected_count,
        terminal_states=terminal_states,
        rejection_reason_codes=rejection_reason_codes,
        not_attempted_reason_codes=not_attempted_reason_codes, **settings)
    recorded_ids = [item['record']['candidate_id'] for item in verified]
    _require(centers.keys() == set(recorded_ids),
             '置き場中心の候補IDが監査記録と過不足なく一致しません')

    distances = None
    if verified:
        strata = validate_stratum_candidates(frames, candidates)
        boards = {
            row['candidate_id']: {key: row[key] for key in
                                  ('group_id', 'color', 'block_pos')}
            for stratum in strata for role in ('primary', 'reserve')
            for row in stratum[role]
        }
        assignments = {trial['candidate_id']: trial['assignments']
                       for trial in trials}
        board_inputs = [
            dict(board=boards[cid], assignments=assignments[cid],
                 zone_centers=centers[cid])
            for cid in recorded_ids
        ]
        group_ids = [boards[cid]['group_id'] for cid in recorded_ids]
        distances = report_board_set_distances(
            board_inputs, expected_group_ids=group_ids,
            expected_count=expected_count, axes=axes, metric=metric,
            **settings)
    return {'schema_version': 1, 'verified': verified, 'distances': distances}
