"""合成記録から区間出現率・必要候補・フレーム長・ステップ数を算術する。"""

import math
from fractions import Fraction

from .board_adoption import _require_text
from .board_instructions import _sequence
from .exclusion_manifest import _require


def occurrence_frame_step_report(
    candidate_records, episode_frame_records, *, expected_candidate_ids,
    segment_settings, candidate_limit, additional_frame_components,
    epochs, batch_size, step_rounding_unit, step_limit,
):
    """渡された記録の生観測と算術差分だけを辞書で返す純粋関数。

    segment_settings は {segment, target_count, estimated_episode_count}
    の列で、出力はこの順に並ぶ。target_count は必要候補を推定する目標、
    estimated_episode_count はフレーム長平均を掛ける件数であり、教師脱落
    などで両者は同一とは限らないため、別々に明示する。
    candidate_records は {candidate_id, segment} の列で、ID は
    expected_candidate_ids と過不足なく一致させる。segment は設定内の
    区間か None とし、出現率の分母は None を含む全候補数である。
    episode_frame_records は {episode_id, segment, frame_count} の列で、
    候補記録との対応は仮定も検証もしない。
    additional_frame_components は {component_id, frame_count} の列で、
    既存分や他系統の推定分を呼び出し側が明示する。内訳は推測しない。

    必要候補は出現率の点推定による ceil(target_count * 分母 / 出現数) で、
    保証値でも正式値でもなく、予備も含まない。同時充足や予備の扱いが
    未確定のため、区間横断の最大や合計は返さない。分母や出現数が 0 なら
    目標が 0 でも算出不能とする。フレーム長の観測がない区間は、件数が
    0 でも推定フレームを算出不能とし、総フレームとステップ数も算出不能に
    なる。ステップ数は
    ceil(epochs * 総フレーム / batch_size / step_rounding_unit)
    * step_rounding_unit で、float の epochs は 10 進表記どおりに扱う。
    上限との関係は差 (値 - 上限) のみを返し、判定はしない。

    点推定のみを扱う。入力の真正性、生成条件との近さ、分類の正しさ、
    候補とエピソードの対応、教師脱落、代表性、信頼区間、予備、
    枠不足時の手順は検証せず、範囲外とする。
    入力が契約に反する場合や、float で表せない値が出る場合は
    ValueError を送出する。
    """
    settings = _records(
        segment_settings, 'segment_settings', ('segment',),
        target_count=0, estimated_episode_count=0)
    _require(bool(settings), 'segment_settings は 1 件以上必要です')
    counts = {item['segment']: 0 for item in settings}
    lengths = {name: [] for name in counts}

    expected = _sequence(expected_candidate_ids, 'expected_candidate_ids')
    _unique(expected, 'expected_candidate_ids')
    candidates = _records(
        candidate_records, 'candidate_records', ('candidate_id', 'segment'))
    _require(
        {item['candidate_id'] for item in candidates} == set(expected),
        'candidate_id が expected_candidate_ids と一致しません',
    )
    denominator = len(expected)
    without_segment = 0
    for item in candidates:
        if item['segment'] is None:
            without_segment += 1
        else:
            _known(item['segment'], counts)
            counts[item['segment']] += 1

    for item in _records(
        episode_frame_records, 'episode_frame_records',
        ('episode_id', 'segment'), frame_count=1,
    ):
        _known(item['segment'], lengths)
        lengths[item['segment']].append(item['frame_count'])
    components = _records(
        additional_frame_components, 'additional_frame_components',
        ('component_id',), frame_count=0)

    limits = {
        'candidate_limit': candidate_limit, 'batch_size': batch_size,
        'step_rounding_unit': step_rounding_unit, 'step_limit': step_limit,
    }
    for label, value in limits.items():
        _integer(value, 1, label)
    _require(
        (type(epochs) is int
         or type(epochs) is float and math.isfinite(epochs))
        and epochs > 0,
        'epochs は正の int か有限の float である必要があります',
    )

    segments, unavailable = [], []
    additional = sum(item['frame_count'] for item in components)
    total = Fraction(additional)
    for setting in settings:
        name = setting['segment']
        count = counts[name]
        required = reason = estimated = frame_reason = None
        if denominator == 0:
            reason = 'zero_denominator'
        elif count == 0:
            reason = 'zero_occurrence'
        else:
            required = -(-setting['target_count'] * denominator // count)
        values = sorted(lengths[name])
        if values:
            mean = Fraction(sum(values), len(values))
            estimated = mean * setting['estimated_episode_count']
            total += estimated
        else:
            frame_reason = 'no_frame_length_observations'
            unavailable.append(name)
        segments.append({
            'segment': name, 'occurrence_count': count,
            'candidate_denominator': denominator,
            'occurrence_rate': count / denominator if denominator else None,
            'target_count': setting['target_count'],
            'required_candidates': required,
            'required_candidates_unavailable_reason': reason,
            'candidate_limit': candidate_limit,
            'required_candidates_minus_candidate_limit': (
                None if required is None else required - candidate_limit),
            'frame_lengths': _distribution(values),
            'estimated_episode_count': setting['estimated_episode_count'],
            'estimated_frames': _float(estimated),
            'estimated_frames_unavailable_reason': frame_reason,
        })

    if unavailable:
        total = steps = None
    else:
        ratio = Fraction(str(epochs)) if type(epochs) is float else epochs
        units = math.ceil(ratio * total / batch_size / step_rounding_unit)
        steps = units * step_rounding_unit
    return {
        'candidate_denominator': denominator,
        'without_segment_count': without_segment, 'segments': segments,
        'additional_frame_components': components,
        'additional_frames': additional,
        'estimated_total_frames': _float(total),
        'estimated_total_frames_unavailable_segments': unavailable,
        'epochs': epochs, 'batch_size': batch_size,
        'step_rounding_unit': step_rounding_unit,
        'estimated_steps': steps, 'step_limit': step_limit,
        'estimated_steps_minus_step_limit': (
            None if steps is None else steps - step_limit),
    }


def _records(value, label, keys, **minimums):
    """dict の列を検証して複製する。

    各要素のキーは keys と minimums の名前に正確に一致させる。keys の
    先頭は一意な ID、minimums の値は対応する int の下限である。
    """
    items = _sequence(value, label)
    fields = {*keys, *minimums}
    for item in items:
        _require(
            type(item) is dict
            and all(type(key) is str for key in item)
            and set(item) == fields,
            f'{label} の各要素はキー {sorted(fields)} を持つ dict である必要があります',
        )
        for field, minimum in minimums.items():
            _integer(item[field], minimum, field)
    _unique([item[keys[0]] for item in items], keys[0])
    return [dict(item) for item in items]


def _unique(values, label):
    """型が正確に str で空白だけではない値が重複なく並ぶことを要求する。"""
    for value in values:
        _require(type(value) is str, f'{label} は str である必要があります')
        _require_text(value, label)
    _require(len(set(values)) == len(values), f'{label} が重複しています')


def _integer(value, minimum, label):
    """型が正確に int で下限以上の値を要求する。"""
    _require(
        type(value) is int and value >= minimum,
        f'{label} は {minimum} 以上の int である必要があります',
    )


def _known(segment, names):
    """区間が設定内の str であることを要求する。"""
    _require(type(segment) is str and segment in names, '未知の区間があります')


def _float(value):
    """None はそのまま、数値は float にする。"""
    if value is None:
        return None
    try:
        return float(value)
    except OverflowError as error:
        raise ValueError('値が float の範囲を超えています') from error


def _distribution(values):
    """昇順のフレーム長から分布の要約を作る。"""
    count, total = len(values), sum(values)
    mean = median = minimum = maximum = None
    if count:
        mean = _float(Fraction(total, count))
        middle = values[(count - 1) // 2] + values[count // 2]
        median = _float(Fraction(middle, 2))
        minimum, maximum = values[0], values[-1]
    return {
        'episode_count': count, 'values': values, 'total': total,
        'mean': mean, 'minimum': minimum,
        'median': median, 'maximum': maximum,
    }
