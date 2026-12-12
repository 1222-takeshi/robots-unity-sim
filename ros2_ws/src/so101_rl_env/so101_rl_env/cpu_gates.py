"""保存済みの成果物から、第20ラウンド段階Aで登録した CPU 門の結果を集計する。"""

import argparse
from collections import Counter, defaultdict
import json
from math import atan2, pi
from pathlib import Path

import numpy as np


HEIGHT_M = 0.07
CLOSED = 0.8
OPEN = 0.2
DEMO_SOURCES = {"demo", "full_demo"}
T1_CATEGORIES = ("rear", "insufficient_descent", "early_close", "no_close",
                 "insufficient_horizontal")


def hold_interval(obs):
    """Return t_carry - t_height, or None if a landmark is missing."""
    grasp = np.flatnonzero(obs[:, 19] > 0.5)
    if not grasp.size:
        return None
    obj = obs[:, 9:12]
    above = np.flatnonzero(obj[grasp[0]:, 2] >= HEIGHT_M)
    if not above.size:
        return None
    height = grasp[0] + above[0]
    displacement = np.linalg.norm(obj[height + 1:, :2] - obj[height, :2], axis=1)
    carry = np.flatnonzero(displacement > 0.01)
    return int(carry[0] + 1) if carry.size else None


def hold_stats(values):
    if not values:
        return {"n": 0, "median": None, "p25": None, "p75": None, "iqr": None}
    p25, median, p75 = np.percentile(values, [25, 50, 75]).tolist()
    return {"n": len(values), "median": median, "p25": p25, "p75": p75,
            "iqr": p75 - p25}


def hold_verdict(main_fraction, short_fraction, demo_iqr):
    if short_fraction >= 0.40:
        return "premise_not_met"
    if (main_fraction >= 0.70 and short_fraction < 0.20
            and demo_iqr is not None and demo_iqr <= 5):
        return "premise_met"
    return "hold"


def fraction(count, total):
    return count / total if total else 0.0


def summarize_hold(by_source, reference):
    all_values = [value for values in by_source.values() for value in values]
    demos = [value for source in DEMO_SOURCES for value in by_source.get(source, [])]
    branches = [value for source, values in by_source.items()
                if "branch" in source or "correction" in source for value in values]
    overall = hold_stats(all_values)
    demo_group = hold_stats(demos)
    main = fraction(sum(50 <= value <= 52 for value in all_values), overall["n"])
    short = fraction(sum(value <= 10 for value in all_values), overall["n"])
    expected = reference["overall"]["hold"]
    matches = {key: overall[key] == expected[key] for key in ("n", "median", "iqr")}
    return {
        "overall": overall,
        "main_cluster_fraction": main,
        "short_tail_fraction": short,
        "by_source": {source: hold_stats(values) for source, values in by_source.items()},
        "by_source_group": {"demo/full_demo": demo_group,
                            "branch/correction": hold_stats(branches)},
        "diag1_teacher_hold": {
            "reference": {key: expected[key] for key in matches},
            "matches": matches,
            "all_match": all(matches.values()),
        },
        "verdict": hold_verdict(main, short, demo_group["iqr"]),
    }


def trace_miss_outcomes(episode):
    """Return (stagnated, reopened) after the first failed close."""
    events = episode["grasp_events"]
    miss = next((event["step"] for event in events if not event["attached_after"]), None)
    if miss is None:
        return False, False
    grip = episode["trace"]["grip"]
    reopened = any(value <= OPEN for value in grip[miss + 1:])
    if episode["success"]:
        return False, reopened

    attached_steps = {event["step"] for event in events if event["attached_after"]}
    streak = 0
    # 閉じて把持に成功した後は、閉じた状態が途切れるまで停滞判定の対象から外す。
    attached_in_run = False
    for step in range(miss + 1, len(grip)):
        if grip[step] < CLOSED:
            streak = 0
            attached_in_run = False
        elif step in attached_steps:
            attached_in_run = True
        elif not attached_in_run:
            streak += 1
            if streak >= 100:
                return True, reopened
    return False, reopened


def count_reopens(grip, attached):
    """Count completed missed-close, open, close sequences in an episode."""
    missed = False
    opened = False
    count = 0
    grip = np.asarray(grip)
    closed = grip >= CLOSED
    opened_grip = grip <= OPEN
    closes = closed[1:] & ~closed[:-1]
    opens = opened_grip[1:] & ~opened_grip[:-1]
    for step in np.flatnonzero(closes | opens) + 1:
        if closed[step]:
            count += int(opened)
            missed = attached[step] == 0
            opened = False
        elif missed:
            opened = True
    return count


def summarize_stagnation(traces, reopens):
    by_policy = {}
    for policy, episodes in traces.items():
        outcomes = [trace_miss_outcomes(episode) for episode in episodes]
        by_policy[policy] = {
            "episodes": len(episodes),
            "stagnated": sum(stagnated for stagnated, _ in outcomes),
            "naturally_reopened": sum(reopened for _, reopened in outcomes),
        }
    counts = [policy["stagnated"] for policy in by_policy.values()]
    reopened_episodes = sum(count > 0 for count in reopens)
    if reopened_episodes >= 30 or sum(count < 10 for count in counts) >= 2:
        verdict = "premise_not_met"
    elif sum(count >= 50 for count in counts) >= 2:
        verdict = "premise_met"
    else:
        verdict = "hold"
    return {
        "by_policy": by_policy,
        "v10": {"episodes": len(reopens), "reopened_episodes": reopened_episodes,
                "reopen_sequences": sum(reopens)},
        "verdict": verdict,
    }


def classify_t1_miss(episode):
    if episode["min_dist"] <= 0.06:
        return None
    x, y = episode["object_pos"][:2]
    if abs(atan2(y, x)) >= pi / 2:
        return "rear"
    if episode["dz_at_min"] > 0.03:
        return "insufficient_descent"
    events = episode["grasp_events"]
    if not events:
        return "no_close"
    if events[0]["step"] <= episode["t_min"]:
        return "early_close"
    return "insufficient_horizontal"


def summarize_t1(traces):
    by_policy = {}
    combined = Counter(dict.fromkeys(T1_CATEGORIES, 0))
    for policy, episodes in traces.items():
        counts = Counter(map(classify_t1_miss, episodes))
        breakdown = {category: counts[category] for category in T1_CATEGORIES}
        by_policy[policy] = {"t1_misses": sum(breakdown.values()), "counts": breakdown}
        combined.update(breakdown)
    total = sum(combined.values())
    largest = max(combined, key=combined.get) if total else None
    share = fraction(combined[largest], total)
    verdict = "hold"
    if share >= 0.50:
        verdict = "focused"
    elif total and share < 0.35:
        verdict = "dispersed"
    return {
        "by_policy": by_policy,
        "combined": {"t1_misses": total, "counts": dict(combined),
                     "largest_category": largest, "largest_fraction": share},
        "verdict": verdict,
    }


def first_chunk_read(obj_z, n_action_steps):
    """Return (status, lift_streak) at the first eligible policy call."""
    high = np.asarray(obj_z) >= HEIGHT_M
    lift = np.flatnonzero(high)
    if not lift.size:
        return "height_not_reached", None
    start = int(lift[0]) + 1
    boundary = ((start + n_action_steps - 1) // n_action_steps) * n_action_steps
    if boundary >= len(high):
        return "no_read_point", None
    # 方策を呼び出す境界は、先頭から boundary ステップを実行した直後に当たる。
    below = np.flatnonzero(~high[:boundary])
    streak = boundary - (int(below[-1]) + 1) if below.size else boundary
    return "read", streak


def summarize_chunks(trace):
    chunk_size = trace["n_action_steps"]
    outcomes = [
        first_chunk_read(episode["trace"]["obj_z"], chunk_size)
        for episode in trace["results"] if episode["grasp_first_step"] is not None
    ]
    statuses = Counter(status for status, _ in outcomes)
    reads = [value for status, value in outcomes if status == "read"]
    high = sum(value >= 5 for value in reads)
    low = len(reads) - high
    high_fraction = fraction(high, len(outcomes))
    low_fraction = fraction(low, len(outcomes))
    verdict = "hold"
    if high_fraction >= 0.70:
        verdict = "expectation_kept"
    elif low_fraction >= 0.50:
        verdict = "expectation_low"
    return {
        "n_action_steps": chunk_size,
        "grasped_episodes": len(outcomes),
        "height_not_reached": statuses["height_not_reached"],
        "no_read_point": statuses["no_read_point"],
        "lift_streak_histogram": dict(sorted(Counter(reads).items())),
        "streak_5_or_more": high,
        "streak_5_or_more_fraction": high_fraction,
        "streak_0_to_4": low,
        "streak_0_to_4_fraction": low_fraction,
        "verdict": verdict,
    }


def read_json(path):
    return json.loads(path.read_text(encoding="utf-8"))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--staging", type=Path,
                        default=Path.home() / "so101_il_datasets/pick_place_sim_v10_staging")
    parser.add_argument("--runs", type=Path, default=Path.home() / "so101_il_runs")
    args = parser.parse_args(argv)
    staging = args.staging.expanduser()
    runs = args.runs.expanduser()
    stage_a = runs / "act_pickplace_v19_stagea_work"
    stage_b = runs / "act_pickplace_v19_stageb_work"
    stage_c = runs / "act_pickplace_v19_stagec_work"

    episodes = read_json(staging / "collection_summary.json")["episodes"]
    hold_by_source = defaultdict(list)
    reopens = []
    with np.load(staging / "episodes.npz") as data:
        for index, episode in enumerate(episodes):
            obs = data[f"ep{index}_obs"]
            interval = hold_interval(obs)
            values = hold_by_source[episode.get("source", "demo")]
            if interval is not None:
                values.append(interval)
            reopens.append(count_reopens(obs[:, 5], obs[:, 19]))

    traces = {
        "v17final": read_json(stage_a / "trace_v17final_dev.json")["results"],
        "base_s1": read_json(stage_b / "trace_base_s1_dev.json")["results"],
        "base_s2": read_json(stage_b / "trace_base_s2_dev.json")["results"],
    }
    result = {
        "gate_1": summarize_hold(hold_by_source, read_json(stage_c / "diag1_teacher_hold.json")),
        "gate_2": summarize_stagnation(traces, reopens),
        "gate_3": summarize_t1(traces),
        "gate_4": summarize_chunks(read_json(stage_c / "trace_v17_dev_full.json")),
    }
    out = args.out.expanduser()
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(result, indent=2, allow_nan=False) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
