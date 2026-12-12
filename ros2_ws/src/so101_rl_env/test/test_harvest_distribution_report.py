"""採取分布レポートの合成テスト (名称と数値はすべて架空)。"""

import inspect

import pytest

from so101_rl_env.harvest_distribution_report import (
    harvest_distribution_report,
)


def _settings(**changes):
    settings = {
        "expected_task_ids": ["t1", "t2", "t3"],
        "segment_subtypes": [
            {"segment": "s1", "subtypes": ["near", "far"]},
            {"segment": "s2", "subtypes": ["near", "other"]},
        ],
        "placements": ["p1", "p2"],
        "color_pairs": [{"target_color": "c1", "zone_color": "c2"}],
        "template_ids": ["m1", "m2"],
        "trigger_kinds": ["main", "backup"],
        "fallback_trigger_kinds": ["backup"],
    }
    settings.update(changes)
    return settings


def _record(task_id="t1", **changes):
    record = {
        "task_id": task_id, "segment": "s1", "subtype": "near",
        "placement": "p1", "target_color": "c1", "zone_color": "c2",
        "template_id": "m1", "trigger_kind": "main",
        "harvest_step": 5, "harvest_distance": 0.5,
        "closest_distance": 0.25, "closest_step": 3, "final_step": 9,
    }
    record.update(changes)
    return record


def _records():
    return [
        _record("t3", trigger_kind="backup", harvest_distance=2,
                closest_distance=3.0, closest_step=9),
        _record("t1", closest_step=0),
        _record("t2", harvest_step=1, harvest_distance=1.5),
    ]


def test_counts_rates_and_cells():
    report = harvest_distribution_report(_records(), **_settings())
    assert report["schema_version"] == 1
    assert report["total"] == {
        "harvested": 3, "fallback": 1, "fallback_rate": 1 / 3}
    first, second = report["segments"]
    assert (first["segment"], second["segment"]) == ("s1", "s2")
    assert first["fallback_rate"] == 1 / 3
    assert first["by_template"] == {"m1": 3, "m2": 0}
    assert first["by_trigger_kind"] == {"main": 2, "backup": 1}
    assert second["by_template"] == {"m1": 0, "m2": 0}
    assert second["fallback_rate"] is None
    assert [
        (c["subtype"], c["placement"], c["template_id"])
        for c in first["cells"]
    ] == [
        (s, p, m) for s in ("near", "far")
        for p in ("p1", "p2") for m in ("m1", "m2")
    ]
    assert first["cells"][0] == {
        "subtype": "near", "placement": "p1", "target_color": "c1",
        "zone_color": "c2", "template_id": "m1", "harvested": 3,
        "fallback": 1, "fallback_rate": 1 / 3,
    }
    for cell in first["cells"][1:] + second["cells"]:
        assert (cell["harvested"], cell["fallback_rate"]) == (0, None)


def test_rates_and_order_across_segments_cells_and_color_pairs():
    pair2 = {"target_color": "c3", "zone_color": "c4"}
    records = [
        _record("t1"),
        _record("t2", trigger_kind="backup"),
        _record("t3", subtype="far", placement="p2", template_id="m2",
                **pair2),
        _record("t4", segment="s2", subtype="other", trigger_kind="backup",
                **pair2),
    ]
    settings = _settings(
        expected_task_ids=["t1", "t2", "t3", "t4"],
        color_pairs=[_PAIR, pair2], template_ids=["m2", "m1"])
    report = harvest_distribution_report(records, **settings)
    assert report["total"]["fallback_rate"] == 2 / 4
    first, second = report["segments"]
    assert [first["fallback_rate"], second["fallback_rate"]] == [1 / 3, 1.0]
    assert list(first["by_template"].items()) == [("m2", 1), ("m1", 2)]
    assert list(second["by_template"].items()) == [("m2", 0), ("m1", 1)]
    assert list(first["by_trigger_kind"].items()) == [
        ("main", 2), ("backup", 1)]
    assert list(second["by_trigger_kind"].items()) == [
        ("main", 0), ("backup", 1)]
    keys = ("subtype", "placement", "target_color", "zone_color",
            "template_id")
    for segment, subtypes in ((first, ("near", "far")),
                              (second, ("near", "other"))):
        assert [tuple(c[k] for k in keys) for c in segment["cells"]] == [
            (s, p, *colors, m)
            for s in subtypes for p in ("p1", "p2")
            for colors in (("c1", "c2"), ("c3", "c4"))
            for m in ("m2", "m1")
        ]
    occupied = [
        (*(c[k] for k in keys), c["harvested"], c["fallback_rate"])
        for segment in report["segments"] for c in segment["cells"]
        if c["harvested"]
    ]
    assert occupied == [
        ("near", "p1", "c1", "c2", "m1", 2, 0.5),
        ("far", "p2", "c3", "c4", "m2", 1, 0.0),
        ("other", "p1", "c3", "c4", "m1", 1, 1.0),
    ]


def test_observation_keys_are_plain_str():
    class Key(str):
        pass

    record = {Key(k): v for k, v in _record().items()}
    report = harvest_distribution_report(
        [record], **_settings(expected_task_ids=["t1"]))
    assert all(type(k) is str for k in report["observations"][0])


def test_zero_fallback_rate_differs_from_none():
    report = harvest_distribution_report(
        _records(), **_settings(fallback_trigger_kinds=[]))
    assert report["total"]["fallback_rate"] == 0.0
    assert report["segments"][1]["fallback_rate"] is None


def test_distributions_are_sorted_raw_values():
    report = harvest_distribution_report(_records(), **_settings())
    distributions = report["segments"][0]["distributions"]
    expected = {
        "harvest_distance": [0.5, 1.5, 2],
        "closest_distance": [0.25, 0.25, 3.0],
        "harvest_step": [1, 5, 5],
        "closest_step": [0, 3, 9],
    }
    assert distributions == {
        key: {"count": 3, "values": v, "min": v[0], "max": v[-1]}
        for key, v in expected.items()
    }


def test_observations_follow_expected_order_and_keep_anomalies():
    records = _records()
    report = harvest_distribution_report(records, **_settings())
    observations = report["observations"]
    assert observations == [records[1], records[2], records[0]]
    assert observations[0]["closest_step"] == 0
    assert observations[2]["closest_step"] == observations[2]["final_step"]


def test_empty_input():
    report = harvest_distribution_report(
        [], **_settings(expected_task_ids=[]))
    assert report["total"] == {
        "harvested": 0, "fallback": 0, "fallback_rate": None}
    assert report["observations"] == []
    for segment in report["segments"]:
        assert segment["fallback_rate"] is None
        assert len(segment["cells"]) == 8
        for distribution in segment["distributions"].values():
            assert distribution == {
                "count": 0, "values": [], "min": None, "max": None}


def test_result_is_isolated_from_input_mutation():
    records, settings = _records(), _settings()
    report = harvest_distribution_report(records, **settings)
    before = harvest_distribution_report(_records(), **_settings())
    records[0]["harvest_distance"] = 100
    records.clear()
    settings["template_ids"].append("m3")
    settings["segment_subtypes"][0]["subtypes"].append("new")
    settings["color_pairs"][0]["target_color"] = "changed"
    assert report == before


def test_all_arguments_are_required():
    parameters = inspect.signature(harvest_distribution_report).parameters
    assert all(p.default is p.empty for p in parameters.values())
    assert [
        name for name, p in parameters.items() if p.kind is p.KEYWORD_ONLY
    ] == list(_settings())


@pytest.mark.parametrize("changes", [
    {"segment": "unknown"},
    {"subtype": "other"},
    {"placement": "unknown"},
    {"target_color": "c2", "zone_color": "c1"},
    {"template_id": "unknown"},
    {"trigger_kind": "unknown"},
    {"extra": 1},
    {"harvest_distance": float("nan")},
    {"closest_distance": float("inf")},
    {"harvest_distance": -0.1},
    {"closest_distance": True},
    {"harvest_distance": "1"},
    {"harvest_step": True},
    {"closest_step": -1},
    {"final_step": 9.0},
    {"harvest_step": 10},
    {"closest_step": 10},
    {"task_id": 1},
    {"task_id": " "},
    {"segment": ["s1"]},
])
def test_rejects_invalid_record(changes):
    with pytest.raises(ValueError):
        harvest_distribution_report(
            [_record(**changes)], **_settings(expected_task_ids=["t1"]))


@pytest.mark.parametrize("records", [
    [_record("t1"), _record("t1")],
    [],
    [_record("t1"), _record("t2")],
    [_record("t9")],
    [{k: v for k, v in _record().items() if k != "final_step"}],
    [None],
    {"t1"},
    None,
])
def test_rejects_invalid_records(records):
    with pytest.raises(ValueError):
        harvest_distribution_report(
            records, **_settings(expected_task_ids=["t1"]))


_PAIR = {"target_color": "c1", "zone_color": "c2"}
_SEGMENT = {"segment": "s1", "subtypes": ["near"]}


@pytest.mark.parametrize("name, value", [
    ("expected_task_ids", ["t1", "t1"]),
    ("expected_task_ids", {"t1"}),
    ("segment_subtypes", []),
    ("segment_subtypes", [_SEGMENT, _SEGMENT]),
    ("segment_subtypes", [{"segment": "s1", "subtypes": []}]),
    ("segment_subtypes", [{"segment": "s1", "subtypes": ["a", "a"]}]),
    ("segment_subtypes", [{**_SEGMENT, "extra": 1}]),
    ("placements", []),
    ("placements", ["p1", "p1"]),
    ("placements", {"p1"}),
    ("color_pairs", []),
    ("color_pairs", [_PAIR, _PAIR]),
    ("color_pairs", [{"target_color": "c1"}]),
    ("color_pairs", [{**_PAIR, "zone_color": ""}]),
    ("template_ids", []),
    ("template_ids", ["m1", "m1"]),
    ("trigger_kinds", []),
    ("trigger_kinds", ["main", "main"]),
    ("fallback_trigger_kinds", ["unknown"]),
    ("fallback_trigger_kinds", ["backup", "backup"]),
])
def test_rejects_invalid_settings(name, value):
    with pytest.raises(ValueError):
        harvest_distribution_report(_records(), **_settings(**{name: value}))
