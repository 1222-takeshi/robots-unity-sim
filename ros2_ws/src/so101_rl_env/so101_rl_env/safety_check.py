"""正式評価の出力の安全確認。"""

import argparse
import json
import math
from pathlib import Path


def check_results(results, summary, expected_count, lower, upper, tolerance=1e-4):
    """正式評価の安全記録と問題の一覧を返す。"""
    problems = []
    nonfinite = []
    out_of_range = 0
    max_abs_action = 0.0
    qualification = summary["formal_qualification"]
    if len(results) != expected_count or not qualification["qualified"]:
        problems.append(f"正式評価の資格なし: n={len(results)} {qualification}")

    for result in results:
        actions = result["trace"]["action"]
        steps = result["steps"]
        index = result["index"]
        if len(actions) != steps:
            problems.append(f"index={index} 行動トレース長 {len(actions)} != steps {steps}")
        for step, action in enumerate(actions):
            if all(math.isfinite(value) for value in action):
                max_abs_action = max(max_abs_action, max(abs(value) for value in action))
            else:
                nonfinite.append((index, step, action))
        for q in result["trace"]["q"]:
            out_of_range += any(
                value < lo - tolerance or value > hi + tolerance
                for value, lo, hi in zip(q, lower, upper)
            )

    if nonfinite:
        problems.append(f"非有限の行動 {len(nonfinite)} ステップ。先頭: {nonfinite[:20]}")
    record = {
        "n_results": len(results),
        "nonfinite_action_steps": len(nonfinite),
        "max_abs_action": max_abs_action,
        "q_out_of_urdf_range_steps": out_of_range,
        "note": "env は q を可動範囲へ clip する。行動は clip 前の値",
    }
    return record, problems


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--result", type=Path, required=True)
    parser.add_argument("--expected-count", type=int, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--anomaly-out", type=Path)
    args = parser.parse_args(argv)

    from so101_rl_env.pickplace import PickPlaceEnv

    data = json.loads(args.result.read_text(encoding="utf-8"))
    env = PickPlaceEnv()
    record, problems = check_results(
        data["results"], data["summary"], args.expected_count, env.lower, env.upper
    )
    args.out.write_text(json.dumps(record, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(record)
    if problems and args.anomaly_out is not None:
        args.anomaly_out.write_text("\n".join(problems) + "\n", encoding="utf-8")
    return int(bool(problems))


if __name__ == "__main__":
    raise SystemExit(main())
