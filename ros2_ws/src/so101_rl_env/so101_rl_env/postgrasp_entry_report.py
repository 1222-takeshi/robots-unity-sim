"""掴みずれ入口の観測を、渡された記録から合否なしで集計する。

VLA-6 TA8 の道具。教師入口の検証・実行、完全状態の汎用的な復元差分、
教師完遂率は既存モジュールが担い、本モジュールは再実装しない。
採取時点・入口・再開直後の幾何量、イベント件数、終端の内訳だけを
生観測として返す。判定定義が未確定のため、不整合の分類、許容差、
閾値、合否は置かず、未付着や幾何のずれ自体は例外にしない。
"""

import math
from collections import Counter
from collections.abc import Mapping


_FLAGS = ("attached", "released", "lift_achieved")
_VECTORS = ("tcp_m", "object_pos_m", "grasp_offset_m")
_STATE_INTS = ("lift_streak", "env_step")
_OUTCOME_INTS = ("steps", "grasp_events", "release_events")
_SAMPLE_KEYS = ("sample_id", "captured", "entry", "first_step", "outcome")
_GEOMETRY = (
    "entry_object_warp_m", "entry_tcp_warp_m", "entry_relative_delta_m",
    "entry_grasp_offset_delta_m", "entry_offset_residual_m",
    "first_step_object_jump_m",
)


def _records(value, name):
    if not isinstance(value, (list, tuple)):
        raise ValueError(f"{name} には列が必要です")
    return tuple(value)


def _unique_strings(value, name, *, nonempty_strings):
    values = _records(value, name)
    if (not values
            or any(not isinstance(v, str) or (nonempty_strings and not v.strip())
                   for v in values)
            or len(set(values)) != len(values)):
        raise ValueError(name)
    return values


def _keys(record, keys, name):
    if not isinstance(record, Mapping) or record.keys() != set(keys):
        raise ValueError(name)


def _integer(value, name, minimum=0):
    if isinstance(value, bool) or not isinstance(value, int) or value < minimum:
        raise ValueError(name)
    return value


def _finite(value, name):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(name)
    try:
        result = float(value)
    except OverflowError as exc:
        raise ValueError(name) from exc
    if not math.isfinite(result):
        raise ValueError(name)
    return result


def _flags(record):
    flags = {key: record[key] for key in _FLAGS}
    if any(type(value) is not bool for value in flags.values()):
        raise ValueError("state_flags")
    return flags


def _state(record, name):
    _keys(record, _VECTORS + _FLAGS + _STATE_INTS, name)
    flags = _flags(record)
    flags.update({key: _integer(record[key], key) for key in _STATE_INTS})
    vectors = []
    for key in _VECTORS:
        vector = record[key]
        if not isinstance(vector, (list, tuple)) or len(vector) != 3:
            raise ValueError(key)
        vectors.append([_finite(value, key) for value in vector])
    tcp, obj, offset = vectors
    relative = _subtract(obj, tcp)
    residual = _distance(obj, [a + b for a, b in zip(tcp, offset)])
    return tcp, obj, offset, relative, residual, flags


def _subtract(left, right):
    return [a - b for a, b in zip(left, right)]


def _distance(left, right):
    return _finite(math.hypot(*_subtract(left, right)), "geometry")


def _outcome(record, reasons):
    _keys(record, _OUTCOME_INTS + _FLAGS + ("placed_distance_m", "end_reason"),
          "outcome")
    outcome = {key: _integer(record[key], key) for key in _OUTCOME_INTS}
    outcome.update(_flags(record))
    distance = record["placed_distance_m"]
    if distance is not None:
        distance = _finite(distance, "placed_distance_m")
        if distance < 0:
            raise ValueError("placed_distance_m")
    reason = record["end_reason"]
    if not isinstance(reason, str) or reason not in reasons:
        raise ValueError("end_reason")
    return dict(outcome, placed_distance_m=distance, end_reason=reason)


def _sample(record, expected_id, reasons, step_limit):
    _keys(record, _SAMPLE_KEYS, "sample")
    sample_id = record["sample_id"]
    if not isinstance(sample_id, str) or sample_id != expected_id:
        raise ValueError("sample_id")
    outcome = _outcome(record["outcome"], reasons)
    first = record["first_step"]
    if (first is None) != (outcome["steps"] == 0):
        raise ValueError("first_step / steps")
    c_tcp, c_obj, c_offset, c_rel, c_res, c_flags = _state(
        record["captured"], "captured")
    e_tcp, e_obj, e_offset, e_rel, e_res, e_flags = _state(
        record["entry"], "entry")
    jump = f_res = f_flags = None
    if first is not None:
        f_tcp, f_obj, _, f_rel, f_res, f_flags = _state(first, "first_step")
        jump = {
            "object": _distance(f_obj, e_obj),
            "tcp": _distance(f_tcp, e_tcp),
            "relative": _distance(f_rel, e_rel),
        }
    return {
        "sample_id": sample_id,
        "entry_object_warp_m": _distance(e_obj, c_obj),
        "entry_tcp_warp_m": _distance(e_tcp, c_tcp),
        "captured_relative_m": c_rel,
        "entry_relative_m": e_rel,
        "entry_relative_delta_m": _distance(e_rel, c_rel),
        "entry_grasp_offset_delta_m": _distance(e_offset, c_offset),
        "offset_residual_m": dict(captured=c_res, entry=e_res, first_step=f_res),
        "first_step_jump_m": jump,
        "state_flags": dict(captured=c_flags, entry=e_flags,
                            first_step=f_flags, outcome=_flags(outcome)),
        "outcome": outcome,
        "exceeds_step_limit": outcome["steps"] > step_limit,
    }


def report_postgrasp_entries(samples, *, expected_sample_ids, end_reasons,
                             step_limit):
    """受領記録のみを集計し、真正性・実行の有無・TCP の計算は検証しない。

    first_step は呼び出し側が最初の行動後と申告した状態。
    非ゼロは浮動小数点での厳密な観測であり、許容差による判定ではない。
    TA8 の受け入れ可否は決めない。
    """
    ids = _unique_strings(expected_sample_ids, "expected_sample_ids",
                          nonempty_strings=True)
    reasons = _unique_strings(end_reasons, "end_reasons",
                              nonempty_strings=True)
    _integer(step_limit, "step_limit", minimum=1)
    records = _records(samples, "samples")
    if len(records) != len(ids):
        raise ValueError("samples / expected_sample_ids")
    rows = [_sample(record, sample_id, reasons, step_limit)
            for record, sample_id in zip(records, ids)]
    outcomes = [row["outcome"] for row in rows]
    jumps = [row["first_step_jump_m"] for row in rows
             if row["first_step_jump_m"] is not None]
    geometry = {key: [row[key] for row in rows] for key in _GEOMETRY[:4]}
    geometry.update(
        entry_offset_residual_m=[r["offset_residual_m"]["entry"] for r in rows],
        first_step_object_jump_m=[jump["object"] for jump in jumps],
    )
    placed = [o["placed_distance_m"] for o in outcomes
              if o["placed_distance_m"] is not None]
    combinations = Counter(tuple(o[key] for key in _FLAGS) for o in outcomes)
    reason_counts = Counter(o["end_reason"] for o in outcomes)
    return {
        "schema_version": 1,
        "sample_count": len(rows),
        "step_limit": step_limit,
        "samples": rows,
        "maxima": dict(
            {key: max(values, default=None) for key, values in geometry.items()},
            steps=max(o["steps"] for o in outcomes),
            placed_distance_m=max(placed, default=None),
        ),
        "nonzero_counts": {key: sum(v > 0 for v in values)
                           for key, values in geometry.items()},
        "first_step_count": len(jumps),
        "exceeds_step_limit_ids": [r["sample_id"] for r in rows
                                   if r["exceeds_step_limit"]],
        "grasp_events_total": sum(o["grasp_events"] for o in outcomes),
        "samples_with_grasp_events": sum(o["grasp_events"] > 0 for o in outcomes),
        "release_events_total": sum(o["release_events"] for o in outcomes),
        "samples_with_release_events": sum(
            o["release_events"] > 0 for o in outcomes),
        "end_reason_counts": {reason: reason_counts[reason] for reason in reasons},
        "entry_flag_counts": {key: sum(r["state_flags"]["entry"][key]
                                       for r in rows) for key in _FLAGS},
        "outcome_flag_combinations": [
            dict(zip(_FLAGS, combo), count=count)
            for combo, count in sorted(combinations.items())
        ],
        "placed_distance_missing_count": len(rows) - len(placed),
    }
