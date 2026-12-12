"""SO-101 VLA-6 TA4 の「採取分布」を合成観測する純粋関数。

区分ごとの template 件数、全組合せセル、採取距離・最接近距離・採取
step・最接近 step の生分布、fallback の件数と率、task ごとの生
metadata を集計する。分類・採用・除外の件数や不足数、teacher の完走
集計は扱わない。

配分・件数・閾値・許容偏り・異常除外規則・合否は一切持たず、判定も
しない。closest_step が 0 や final_step と一致する記録も除外せず、
metadata としてそのまま残す。

検証しないもの: 記録の真正性、分類や trigger の正しさ、teacher の
結果、state / 画像の実体、expected_task_ids との一致を超えて記録が
本当にすべて採取済みであること。
"""

import math
from collections import Counter
from itertools import product

from .board_adoption import _require_text
from .board_instructions import _sequence
from .exclusion_manifest import _require

_STEP_KEYS = ("harvest_step", "closest_step", "final_step")
_DISTANCE_KEYS = ("harvest_distance", "closest_distance")
_DISTRIBUTION_KEYS = (
    "harvest_distance", "closest_distance",
    "harvest_step", "closest_step",
)
_AXIS_KEYS = (
    "task_id", "segment", "subtype", "placement",
    "target_color", "zone_color", "template_id", "trigger_kind",
)
_RECORD_KEYS = (
    "task_id", "segment", "subtype", "placement",
    "target_color", "zone_color", "template_id", "trigger_kind",
    "harvest_step", "harvest_distance", "closest_distance",
    "closest_step", "final_step",
)


def _exact_text(value, label):
    _require(type(value) is str, f"{label} は str である必要があります")
    _require_text(value, label)
    return value


def _unique_texts(value, label, *, allow_empty=False):
    items = _sequence(value, label)
    _require(allow_empty or items, f"{label} が空です")
    for item in items:
        _exact_text(item, f"{label} の要素")
    _require(len(set(items)) == len(items), f"{label} が重複しています")
    return items


def _exact_dict(value, keys, label):
    _require(isinstance(value, dict), f"{label} は dict である必要があります")
    copied = dict(value)
    _require(set(copied) == set(keys), f"{label} のキーが不正です")
    # str のサブクラスのキーを残さないよう、指定キーで組み直す
    return {key: copied[key] for key in keys}


def _segment_settings(value):
    settings = {}
    for item in _sequence(value, "segment_subtypes"):
        item = _exact_dict(
            item, ("segment", "subtypes"), "segment_subtypes の要素")
        segment = _exact_text(item["segment"], "segment")
        _require(segment not in settings, f"segment が重複しています: {segment}")
        settings[segment] = _unique_texts(item["subtypes"], "subtypes")
    _require(settings, "segment_subtypes が空です")
    return settings


def _color_settings(value):
    keys = ("target_color", "zone_color")
    pairs = []
    for item in _sequence(value, "color_pairs"):
        item = _exact_dict(item, keys, "color_pairs の要素")
        pair = tuple(_exact_text(item[key], key) for key in keys)
        _require(pair not in pairs, f"color_pairs が重複しています: {pair}")
        pairs.append(pair)
    _require(pairs, "color_pairs が空です")
    return pairs


def _check_record(value, segments, placements, pairs, templates, triggers):
    record = _exact_dict(value, _RECORD_KEYS, "record")
    for key in _AXIS_KEYS:
        _exact_text(record[key], key)
    for key in _STEP_KEYS:
        _require(
            type(record[key]) is int and record[key] >= 0,
            f"{key} は 0 以上の int である必要があります")
    for key in _DISTANCE_KEYS:
        number = record[key]
        _require(
            (type(number) is int
             or type(number) is float and math.isfinite(number))
            and number >= 0,
            f"{key} は 0 以上の有限な数値である必要があります")
    # trigger の定義が未確定のため、距離の大小や step の前後関係は課さない
    for key in ("harvest_step", "closest_step"):
        _require(
            record[key] <= record["final_step"],
            f"{key} が final_step を超えています")
    segment = record["segment"]
    _require(segment in segments, f"未知の segment です: {segment}")
    _require(
        record["subtype"] in segments[segment],
        f"segment {segment} に属さない subtype です: {record['subtype']}")
    _require(record["placement"] in placements, "未知の placement です")
    _require(
        (record["target_color"], record["zone_color"]) in pairs,
        "未知の color pair です")
    _require(record["template_id"] in templates, "未知の template_id です")
    _require(record["trigger_kind"] in triggers, "未知の trigger_kind です")
    return record


def _fallback_counts(records, fallback_kinds):
    harvested = len(records)
    fallback = sum(r["trigger_kind"] in fallback_kinds for r in records)
    return {
        "harvested": harvested,
        "fallback": fallback,
        "fallback_rate": fallback / harvested if harvested else None,
    }


def _distribution(records, key):
    values = sorted(r[key] for r in records)
    return {
        "count": len(values),
        "values": values,
        "min": values[0] if values else None,
        "max": values[-1] if values else None,
    }


def harvest_distribution_report(
        records, *, expected_task_ids, segment_subtypes, placements,
        color_pairs, template_ids, trigger_kinds, fallback_trigger_kinds):
    """採取済み記録の分布を集計して返す。

    records には採取済みの記録だけを渡す (絞り込みは呼び出し側の責任)。
    task_id は expected_task_ids と過不足・重複なく一致する必要がある。
    設定はすべて明示指定で、既定値はない。segments と cells は設定順に
    並び、0 件も含む。分母が 0 の率は None。observations は記録の
    コピーを expected_task_ids の順に並べる。

    cells の数は区分ごとに subtype × placement × color pair × template
    の積になるため、指定した軸の大きさに応じて増える。

    trigger の定義が未確定のため、closest_distance <= harvest_distance
    や harvest_step と closest_step の前後関係は要求しない。記録の
    真正性や分類・trigger の正しさは検証せず、合否も判定しない。

    構造不正・非有限値・重複は ValueError。
    """
    segments = _segment_settings(segment_subtypes)
    placements = _unique_texts(placements, "placements")
    pairs = _color_settings(color_pairs)
    templates = _unique_texts(template_ids, "template_ids")
    triggers = _unique_texts(trigger_kinds, "trigger_kinds")
    fallbacks = _unique_texts(
        fallback_trigger_kinds, "fallback_trigger_kinds", allow_empty=True)
    _require(
        set(fallbacks) <= set(triggers),
        "fallback_trigger_kinds は trigger_kinds の部分集合にしてください")
    expected = _unique_texts(
        expected_task_ids, "expected_task_ids", allow_empty=True)

    by_task = {}
    for value in _sequence(records, "records"):
        record = _check_record(
            value, segments, placements, pairs, templates, triggers)
        task_id = record["task_id"]
        _require(task_id not in by_task, f"task_id が重複しています: {task_id}")
        by_task[task_id] = record
    missing = [t for t in expected if t not in by_task]
    extra = sorted(set(by_task) - set(expected))
    _require(
        not missing and not extra,
        f"task_id が一致しません: 不足={missing} 余分={extra}")
    observations = [by_task[t] for t in expected]

    reports = []
    for segment, subtypes in segments.items():
        members = [r for r in observations if r["segment"] == segment]
        grouped = {}
        for r in members:
            key = (r["subtype"], r["placement"],
                   (r["target_color"], r["zone_color"]), r["template_id"])
            grouped.setdefault(key, []).append(r)
        cells = []
        for key in product(subtypes, placements, pairs, templates):
            subtype, placement, (target, zone), template = key
            cells.append({
                "subtype": subtype,
                "placement": placement,
                "target_color": target,
                "zone_color": zone,
                "template_id": template,
                **_fallback_counts(grouped.get(key, []), fallbacks),
            })
        template_counts = Counter(r["template_id"] for r in members)
        trigger_counts = Counter(r["trigger_kind"] for r in members)
        reports.append({
            "segment": segment,
            **_fallback_counts(members, fallbacks),
            "by_template": {t: template_counts[t] for t in templates},
            "by_trigger_kind": {k: trigger_counts[k] for k in triggers},
            "distributions": {
                key: _distribution(members, key)
                for key in _DISTRIBUTION_KEYS
            },
            "cells": cells,
        })
    return {
        "schema_version": 1,
        "total": _fallback_counts(observations, fallbacks),
        "segments": reports,
        "observations": [dict(r) for r in observations],
    }
