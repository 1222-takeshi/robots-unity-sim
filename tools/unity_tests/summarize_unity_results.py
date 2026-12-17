#!/usr/bin/env python3
"""Summarize one Unity EditMode batchmode run from its NUnit 3 result XML.

Inputs are the result XML, the editor's exit code and whether the run was
stopped for taking too long. The script only reads the XML and writes a JSON
record; it adds no pass criteria of its own.

  summarize_unity_results.py --results R.xml --exit-code N [--timed-out] [--out S.json]
"""
import argparse
import json
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

COUNT_KEYS = ("total", "passed", "failed", "inconclusive", "skipped")

# EditMode fixtures whose result also depends on the machine.
ENV_HINTS = {
    "VirtualPicoServerTests": "TCP on 127.0.0.1 and wall-clock waits",
    "VirtualPicoServerFailureTests": "TCP on 127.0.0.1 and wall-clock waits",
    "QuadrupedGeometryTests": "reads ros2_ws/ next to unity/",
    "QuadrupedModelTests": "reads ros2_ws/ next to unity/",
    "DiffDriveProfileTests": "profiles/ is looked up from the current directory first",
    "SO101ProfileTests": "profiles/ is looked up from the current directory first",
}


def _count(root, key):
    try:
        return int(root.get(key, ""))
    except ValueError:
        return None


def _fixture(case):
    name = case.get("classname") or case.get("fullname", "").split("(")[0].rsplit(".", 1)[0]
    return name.rsplit(".", 1)[-1]


def _first_line(text):
    text = (text or "").strip()
    return text.splitlines()[0][:200] if text else ""


def read_results(path):
    root = ET.parse(path).getroot()
    if root.tag != "test-run":
        raise ValueError(f"unexpected root element: {root.tag}")
    counts = {k: _count(root, k) for k in COUNT_KEYS}
    if None in counts.values():
        raise ValueError("test-run is missing a count attribute")
    if min(counts.values()) < 0:
        raise ValueError("test-run has a negative count")
    parts = sum(counts[k] for k in COUNT_KEYS if k != "total")
    if parts != counts["total"]:
        raise ValueError(f"counts do not add up: total={counts['total']} parts={parts}")
    failures = []
    for case in root.iter("test-case"):
        if case.get("result") not in ("Failed", "Inconclusive"):
            continue
        failures.append({
            "test": case.get("fullname", case.get("name", "")),
            "result": case.get("result"),
            "label": case.get("label", ""),
            "message": _first_line(case.findtext("failure/message") or case.findtext("reason/message")),
            "env_hint": ENV_HINTS.get(_fixture(case), ""),
        })
    return {"counts": counts, "failures": failures}


def classify(summary, exit_code, timed_out):
    if timed_out:
        return "timeout"
    if "counts" not in summary:
        return summary.get("category", "no_results")
    c = summary["counts"]
    if c["total"] == 0:
        return "no_tests_run"
    if c["failed"] or c["inconclusive"] or summary["failures"]:
        return "test_failures"
    if c["passed"] == 0:
        return "only_skipped"
    if exit_code != 0:
        return "exit_code_nonzero"
    return "tests_passed"


def summarize(results_path, exit_code, timed_out=False):
    summary = {"exit_code": exit_code, "timed_out": timed_out, "results_file": str(results_path)}
    if not Path(results_path).is_file():
        summary["category"] = "no_results"
    else:
        try:
            summary.update(read_results(results_path))
        except (ET.ParseError, ValueError, OSError) as exc:
            summary["category"] = "results_unreadable"
            summary["detail"] = str(exc)[:200]
    summary["category"] = classify(summary, exit_code, timed_out)
    return summary


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--results", required=True)
    p.add_argument("--exit-code", type=int, required=True)
    p.add_argument("--timed-out", action="store_true")
    p.add_argument("--out")
    a = p.parse_args(argv)
    s = summarize(a.results, a.exit_code, a.timed_out)
    text = json.dumps(s, ensure_ascii=False, indent=2)
    if a.out:
        Path(a.out).write_text(text + "\n")
    else:
        print(text)
    c = s.get("counts", {})
    print(f"category={s['category']} total={c.get('total', '-')} failed={c.get('failed', '-')} "
          f"skipped={c.get('skipped', '-')} exit_code={a.exit_code}", file=sys.stderr)
    return 0


if __name__ == "__main__":
    sys.exit(main())
