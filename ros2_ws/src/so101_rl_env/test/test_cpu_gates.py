import numpy as np
import pytest

from so101_rl_env.cpu_gates import (
    classify_t1_miss,
    count_reopens,
    first_chunk_read,
    hold_interval,
    hold_verdict,
    summarize_chunks,
    summarize_t1,
    trace_miss_outcomes,
)


@pytest.mark.parametrize(
    ("closed_steps", "success", "stagnated"),
    [(99, False, False), (100, False, True), (101, False, True),
     (100, True, False)],
)
def test_stagnation_duration_and_success(closed_steps, success, stagnated):
    episode = {
        "grasp_events": [{"step": 1, "attached_after": False}],
        "trace": {"grip": [0.2, 0.8] + [0.8] * closed_steps},
        "success": success,
    }
    assert trace_miss_outcomes(episode) == (stagnated, False)


def test_stagnation_requires_uninterrupted_closure_without_attachment():
    episode = {
        "grasp_events": [{"step": 0, "attached_after": False},
                         {"step": 51, "attached_after": True}],
        "trace": {"grip": [0.8] * 50 + [0.2] + [0.9] * 101},
        "success": False,
    }
    assert trace_miss_outcomes(episode) == (False, True)


def test_reopen_counts_completed_sequences_and_requires_a_new_miss():
    grip = np.array([0.2, 0.8, 0.2, 0.8, 0.2, 0.8, 0.2, 0.8, 0.2],
                    dtype=np.float32)
    attached = [0, 0, 0, 0, 0, 1, 0, 1, 0]
    assert count_reopens(grip, attached) == 2


def test_t1_priority_and_single_count_per_episode():
    base = {"min_dist": 0.061, "object_pos": [0.1, 0.0, 0.02], "dz_at_min": 0.03,
            "t_min": 10, "grasp_events": [{"step": 10}]}
    episodes = [
        dict(base, object_pos=[0.0, -0.1, 0.02], dz_at_min=0.04),
        dict(base, dz_at_min=0.031),
        base,
        dict(base, grasp_events=[]),
        dict(base, grasp_events=[{"step": 11}]),
        dict(base, min_dist=0.06),
    ]
    categories = ["rear", "insufficient_descent", "early_close", "no_close",
                  "insufficient_horizontal"]
    assert list(map(classify_t1_miss, episodes)) == categories + [None]
    summary = summarize_t1({"policy": episodes})
    assert summary["by_policy"]["policy"] == {
        "t1_misses": 5, "counts": dict.fromkeys(categories, 1),
    }
    assert summary["combined"]["t1_misses"] == 5
    assert summary["verdict"] == "dispersed"


@pytest.mark.parametrize(
    ("heights", "expected"),
    [
        ([0.02] * 45 + [0.07] * 6, ("read", 5)),
        ([0.02] * 49 + [0.07] * 2, ("read", 1)),
        ([0.02] * 50 + [0.07] * 51, ("read", 50)),
        ([0.07] * 46 + [0.02] + [0.07] * 4, ("read", 3)),
        ([0.07] * 49 + [0.02, 0.07], ("read", 0)),
        ([0.02] * 51, ("height_not_reached", None)),
        ([0.02] * 49 + [0.07], ("no_read_point", None)),
    ],
)
def test_first_chunk_read(heights, expected):
    assert first_chunk_read(heights, 50) == expected


def test_chunk_fraction_includes_grasped_episodes_without_reads():
    def episode(heights, grasp=0):
        return {"grasp_first_step": grasp, "trace": {"obj_z": heights}}

    summary = summarize_chunks({
        "n_action_steps": 50,
        "results": [episode([0.07] * 51), episode([0.02] * 51),
                    episode([0.07] * 50), episode([0.07] * 51, grasp=None)],
    })
    assert summary["grasped_episodes"] == 3
    assert summary["height_not_reached"] == summary["no_read_point"] == 1
    assert summary["streak_5_or_more_fraction"] == 1 / 3
    assert summary["verdict"] == "hold"


def test_hold_interval_uses_first_height_since_grasp_and_strict_displacement():
    obs = np.zeros((7, 20), dtype=np.float32)
    obs[[0, 3, 4, 5, 6], 11] = 0.07
    obs[2:, 19] = 1
    obs[3:6, 9] = [0.0, 0.01, 0.02]
    assert hold_interval(obs) == 2
    assert hold_interval(obs[:5]) is None


@pytest.mark.parametrize(
    ("main", "short", "iqr", "expected"),
    [
        (0.70, 0.19, 5, "premise_met"),
        (0.69, 0.19, 5, "hold"),
        (0.70, 0.20, 5, "hold"),
        (0.70, 0.19, 6, "hold"),
        (0.70, 0.19, None, "hold"),
        (0.60, 0.39, 5, "hold"),
        (0.60, 0.40, 5, "premise_not_met"),
    ],
)
def test_hold_verdict(main, short, iqr, expected):
    assert hold_verdict(main, short, iqr) == expected
