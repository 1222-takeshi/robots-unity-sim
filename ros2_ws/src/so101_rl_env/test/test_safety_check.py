import pytest

from so101_rl_env.safety_check import check_results


@pytest.fixture
def evaluation():
    results = [{
        "index": 7,
        "steps": 2,
        "trace": {"action": [[0.1, 0.2], [-0.3, 0.0]], "q": [[0.0, 0.0]] * 2},
    }]
    return results, {"formal_qualification": {"qualified": True}}


def test_valid_evaluation(evaluation):
    record, problems = check_results(*evaluation, 1, [-1.0, -1.0], [1.0, 1.0])

    assert problems == []
    assert record == {
        "n_results": 1,
        "nonfinite_action_steps": 0,
        "max_abs_action": 0.3,
        "q_out_of_urdf_range_steps": 0,
        "note": "env は q を可動範囲へ clip する。行動は clip 前の値",
    }


@pytest.mark.parametrize("value", [float("nan"), float("inf"), float("-inf")])
def test_nonfinite_action(evaluation, value):
    results, _ = evaluation
    results[0]["trace"]["action"][0] = [value, value, 10.0]

    record, problems = check_results(*evaluation, 1, [-1.0, -1.0], [1.0, 1.0])

    assert record["nonfinite_action_steps"] == 1
    assert record["max_abs_action"] == 0.3
    assert len(problems) == 1
    assert problems[0].startswith("非有限の行動 1 ステップ。先頭: [(7, 0,")


def test_action_trace_length_mismatch(evaluation):
    results, _ = evaluation
    results[0]["steps"] = 3

    _, problems = check_results(*evaluation, 1, [-1.0, -1.0], [1.0, 1.0])

    assert problems == ["index=7 行動トレース長 2 != steps 3"]


def test_result_count_below_expected(evaluation):
    record, problems = check_results(*evaluation, 2, [-1.0, -1.0], [1.0, 1.0])

    assert record["n_results"] == 1
    assert problems == ["正式評価の資格なし: n=1 {'qualified': True}"]


def test_unqualified_evaluation(evaluation):
    _, summary = evaluation
    summary["formal_qualification"]["qualified"] = False

    _, problems = check_results(*evaluation, 1, [-1.0, -1.0], [1.0, 1.0])

    assert problems == ["正式評価の資格なし: n=1 {'qualified': False}"]


@pytest.mark.parametrize(
    ("q", "out_of_range"),
    [
        ([-1.0, 1.0], 0),
        ([-1.00005, 1.00005], 0),
        ([-1.0001, 1.0001], 0),
        ([-1.00011, 1.0], 1),
        ([-1.0, 1.00011], 1),
        ([-1.00011, 1.00011], 1),
    ],
)
def test_joint_range_is_recorded_per_step(evaluation, q, out_of_range):
    results, _ = evaluation
    results[0]["trace"]["q"][0] = q

    record, problems = check_results(*evaluation, 1, [-1.0, -1.0], [1.0, 1.0])

    assert record["q_out_of_urdf_range_steps"] == out_of_range
    assert problems == []
