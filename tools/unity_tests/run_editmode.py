#!/usr/bin/env python3
"""Run Unity EditMode tests repeatedly and classify each run.

Starts the editor the same way as `tools/sim_common/run_f3a_tests.sh <distro>
unity-edit` (batchmode, EditMode only), with a repeat count, an optional test
filter and a per-run timeout. Each run leaves its XML, log and summary under
--out-dir; meta.json describes the whole invocation. Exit 0 only if every run
is classified tests_passed.

  run_editmode.py [--repeat N] [--timeout SEC] [--filter NAME] [--out-dir DIR]
"""
import argparse
import json
import math
import os
import signal
import subprocess
import sys
from datetime import datetime, timezone
from pathlib import Path

import summarize_unity_results as summarizer

REPO = Path(__file__).resolve().parents[2]
# Same default as tools/sim_common/run_f3a_tests.sh; override with $UNITY.
DEFAULT_UNITY = "/Applications/Unity/Hub/Editor/6000.0.85f1/Unity.app/Contents/MacOS/Unity"


def positive(kind):
    def parse(text):
        try:
            value = kind(text)
        except ValueError:
            raise argparse.ArgumentTypeError(f"not a number: {text!r}")
        if not (math.isfinite(value) and value > 0):
            raise argparse.ArgumentTypeError(f"must be a finite number greater than 0: {text}")
        return value
    return parse


def test_filter(text):
    # The filter is one argv element after -testFilter; a leading "-" would
    # let it read as another editor option (e.g. a platform switch).
    if not text.strip() or text.startswith("-") or "\n" in text:
        raise argparse.ArgumentTypeError(f"invalid test filter: {text!r}")
    return text


def build_command(unity, project, results, log, filter_=None):
    cmd = [str(unity), "-batchmode", "-nographics", "-projectPath", str(project),
           "-runTests", "-testPlatform", "EditMode",
           "-testResults", str(results), "-logFile", str(log)]
    if filter_:
        cmd += ["-testFilter", filter_]
    return cmd


def kill_group_and_reap(proc):
    """SIGKILL the editor's process group and reap it, returning its exit code; Ctrl-C during this is ignored."""
    while True:
        try:
            try:
                os.killpg(proc.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            return proc.wait()
        except KeyboardInterrupt:
            continue


def write_json_atomic(path, data):
    """Write via a temp file and rename, so a Ctrl-C leaves the old file or the whole new one, never half."""
    tmp = path.with_name(path.name + ".tmp")
    tmp.write_text(json.dumps(data, ensure_ascii=False, indent=2) + "\n")
    os.replace(tmp, path)


def run_unity(cmd, timeout):
    """Return (exit_code, timed_out); the editor's process group is killed on timeout or Ctrl-C."""
    proc = None
    early = []
    swapped = False
    try:
        # Until Popen has returned and proc is bound there is no pid to clean up, so a Ctrl-C in that
        # window is only recorded and replayed once the try below can handle it.
        old = signal.signal(signal.SIGINT, lambda *_: early.append(True))
        swapped = True
    except ValueError:  # not the main thread: no handler swap possible
        pass
    try:
        try:
            try:
                proc = subprocess.Popen(cmd, start_new_session=True)
            finally:
                if swapped:
                    # signal.signal returns None when the old handler was not set from Python.
                    signal.signal(signal.SIGINT, old if old is not None else signal.default_int_handler)
            if early:
                raise KeyboardInterrupt
            return proc.wait(timeout=timeout), False
        except subprocess.TimeoutExpired:
            return kill_group_and_reap(proc), True
    except KeyboardInterrupt:
        # Unity runs in its own session, so Ctrl-C does not reach it: kill the group, then re-raise.
        # This also covers a Ctrl-C that lands inside the timeout handler above.
        if proc is not None:
            kill_group_and_reap(proc)
        raise


def make_run_dir(parent):
    """Create run-<UTC second>[-N] under parent; never fails on a same-second restart."""
    parent.mkdir(parents=True, exist_ok=True)
    stem = datetime.now(timezone.utc).strftime("run-%Y%m%dT%H%M%SZ")
    for n in range(1000):
        out = parent / (stem if n == 0 else f"{stem}-{n}")
        try:
            out.mkdir()
            return out
        except FileExistsError:
            continue
    raise FileExistsError(f"no free run directory under {parent}")


def redact(text, out_dir):
    # Absolute paths are not recorded: the repo and output dir become placeholders.
    return str(text).replace(str(out_dir), "<out>").replace(str(REPO), "<repo>")


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--repeat", type=positive(int), default=1)
    p.add_argument("--timeout", type=positive(float), default=1800, help="seconds per run")
    p.add_argument("--filter", type=test_filter)
    p.add_argument("--out-dir", type=Path, default=REPO / "eval" / "unity_editmode")
    a = p.parse_args(argv)
    unity = Path(os.environ.get("UNITY", DEFAULT_UNITY))
    if not unity.is_file():
        print("Unity editor not found; set UNITY to its executable", file=sys.stderr)
        return 2
    if not os.access(unity, os.X_OK):
        print("Unity editor is not executable; fix its permissions or set UNITY", file=sys.stderr)
        return 2
    out = make_run_dir(a.out_dir.resolve())
    meta = {"started": datetime.now(timezone.utc).isoformat(), "repeat": a.repeat,
            "timeout_seconds": a.timeout, "filter": a.filter, "unity": unity.name, "runs": []}
    interrupted = False
    i = 0
    try:
        for i in range(1, a.repeat + 1):
            results, log = out / f"results_{i}.xml", out / f"unity_{i}.log"
            cmd = build_command(unity, REPO / "unity", results, log, a.filter)
            began = datetime.now(timezone.utc).isoformat()
            code, timed_out = run_unity(cmd, a.timeout)
            summary = summarizer.summarize(results, code, timed_out)
            summary["results_file"] = results.name
            (out / f"summary_{i}.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2) + "\n")
            meta["runs"].append({"run": i, "started": began, "exit_code": code, "timed_out": timed_out,
                                 "category": summary["category"],
                                 "command": [redact(c, out) for c in cmd[1:]]})
            print(f"run {i}/{a.repeat}: category={summary['category']} exit_code={code}", file=sys.stderr)
    except KeyboardInterrupt:
        interrupted = True
        print(f"run {i}/{a.repeat}: interrupted; Unity process group (if started) killed", file=sys.stderr)
    meta["finished"] = datetime.now(timezone.utc).isoformat()
    if interrupted:
        meta["interrupted"] = True
    write_json_atomic(out / "meta.json", meta)
    if interrupted:
        return 130
    return 0 if all(r["category"] == "tests_passed" for r in meta["runs"]) else 1


if __name__ == "__main__":
    sys.exit(main())
