"""TA8 の受領記録と集計結果を確認する。"""

from copy import deepcopy

import pytest

from so101_rl_env.postgrasp_entry_report import report_postgrasp_entries


def _state(tcp=(0, 0, 0), obj=(3, 4, 0), offset=(3, 4, 0)):
    return dict(tcp_m=tcp, object_pos_m=obj, grasp_offset_m=offset,
                attached=True, released=False, lift_achieved=False,
                lift_streak=0, env_step=0)


def _record(sample_id="a", steps=0):
    return dict(
        sample_id=sample_id, captured=_state(), entry=_state(),
        first_step=_state() if steps else None,
        outcome=dict(steps=steps, grasp_events=0, release_events=0,
                     attached=False, released=True, lift_achieved=False,
                     placed_distance_m=None, end_reason="recorded"),
    )


def _report(*records, **settings):
    config = dict(expected_sample_ids=[r["sample_id"] for r in records],
                  end_reasons=["unused", "recorded"], step_limit=1)
    config.update(settings)
    return report_postgrasp_entries(records, **config)


def test_geometry():
    record = _record(steps=1)
    record["entry"] = _state((3, 4, 0), (6, 8, 0), (0, 0, 0))
    record["first_step"] = _state((3, 4, 0), (9, 12, 0), (6, 8, 0))
    result = _report(record)
    row, = result["samples"]
    assert row["entry_object_warp_m"] == row["entry_tcp_warp_m"] == 5
    assert row["captured_relative_m"] == row["entry_relative_m"] == [3., 4., 0.]
    assert all(type(x) is float for x in row["entry_relative_m"])
    assert row["entry_relative_delta_m"] == 0
    assert row["entry_grasp_offset_delta_m"] == 5
    assert row["offset_residual_m"] == dict(captured=0, entry=5, first_step=0)
    assert row["first_step_jump_m"] == dict(object=5, tcp=0, relative=5)
    assert result["maxima"] == dict(
        entry_object_warp_m=5, entry_tcp_warp_m=5, entry_relative_delta_m=0,
        entry_grasp_offset_delta_m=5, entry_offset_residual_m=5,
        first_step_object_jump_m=5, steps=1, placed_distance_m=None,
    )
    assert result["nonzero_counts"] == {
        key: int(value > 0) for key, value in result["maxima"].items()
        if key not in ("steps", "placed_distance_m")
    }
    assert not row["exceeds_step_limit"]


def test_aggregation_and_independence():
    a, b, c = _record("a", 2), _record("b"), _record("c", 3)
    a["outcome"].update(grasp_events=3, release_events=1, attached=True,
                        placed_distance_m=2)
    c["outcome"].update(release_events=2)
    b["entry"].update(attached=False, released=True, lift_achieved=True,
                      lift_streak=3, env_step=4)
    records = (a, b, c)
    before = deepcopy(records)
    result = _report(*records)
    assert result["schema_version"] == 1
    assert result["sample_count"] == 3
    assert result["step_limit"] == 1
    assert result["first_step_count"] == 2
    assert result["exceeds_step_limit_ids"] == ["a", "c"]
    assert result["samples"][0]["exceeds_step_limit"] is True
    assert result["grasp_events_total"] == 3
    assert result["samples_with_grasp_events"] == 1
    assert result["release_events_total"] == 3
    assert result["samples_with_release_events"] == 2
    assert list(result["end_reason_counts"].items()) == [
        ("unused", 0), ("recorded", 3),
    ]
    assert result["entry_flag_counts"] == dict(
        attached=2, released=1, lift_achieved=1)
    assert result["outcome_flag_combinations"] == [
        dict(attached=False, released=True, lift_achieved=False, count=2),
        dict(attached=True, released=True, lift_achieved=False, count=1),
    ]
    assert result["placed_distance_missing_count"] == 2
    assert result["maxima"]["placed_distance_m"] == 2
    row = result["samples"][1]
    assert row["state_flags"] == dict(
        captured=dict(attached=True, released=False, lift_achieved=False,
                      lift_streak=0, env_step=0),
        entry=dict(attached=False, released=True, lift_achieved=True,
                   lift_streak=3, env_step=4),
        first_step=None,
        outcome=dict(attached=False, released=True, lift_achieved=False),
    )
    assert type(result["samples"][0]["outcome"]["placed_distance_m"]) is float
    row["outcome"]["steps"] = 10
    row["entry_relative_m"][0] = 10
    assert records == before


def test_no_first_steps():
    result = _report(_record(), end_reasons=["unused", "recorded"])
    row, = result["samples"]
    assert row["first_step_jump_m"] is None
    assert row["offset_residual_m"]["first_step"] is None
    assert result["first_step_count"] == 0
    assert result["maxima"]["first_step_object_jump_m"] is None
    assert result["nonzero_counts"]["first_step_object_jump_m"] == 0


@pytest.mark.parametrize(("section", "key", "value"), [
    ("entry", "tcp_m", [True, 0, 0]),
    ("entry", "tcp_m", [float("nan"), 0, 0]),
    ("entry", "tcp_m", [10**400, 0, 0]),
    ("entry", "tcp_m", [0, 0]),
    ("entry", "object_pos_m", [1.7e308, 1.7e308, 0]),
    ("entry", "extra", 0),
    ("entry", "attached", 1),
    ("entry", "env_step", True),
    ("outcome", "end_reason", "other"),
    ("outcome", "steps", 1),
    ("outcome", "placed_distance_m", -1),
    (None, "first_step", _state()),
])
def test_invalid_record(section, key, value):
    record = _record()
    target = record if section is None else record[section]
    target[key] = value
    with pytest.raises(ValueError):
        _report(record)


@pytest.mark.parametrize("settings", [
    dict(expected_sample_ids=["b", "a"]),
    dict(expected_sample_ids=["a", "a"]),
    dict(end_reasons=["recorded", "recorded"]),
    dict(step_limit=True),
    dict(step_limit=0),
])
def test_invalid_settings(settings):
    with pytest.raises(ValueError):
        _report(_record("a"), _record("b"), **settings)


@pytest.mark.parametrize("missing", [
    "expected_sample_ids", "end_reasons", "step_limit",
])
def test_required_keyword(missing):
    config = dict(expected_sample_ids=["a"], end_reasons=["recorded"],
                  step_limit=1)
    del config[missing]
    with pytest.raises(TypeError):
        report_postgrasp_entries([_record()], **config)
