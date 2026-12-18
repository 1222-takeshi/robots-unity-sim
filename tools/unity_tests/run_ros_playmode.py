#!/usr/bin/env python3
"""Run the InvertedPendulum PlayMode tests that need a live ROS-TCP endpoint.

Starts one private container (ROS-TCP-Endpoint on 127.0.0.1:10002, the port the
tests connect to), builds balance_bot_control inside it, then for each test
restarts the controller and runs that test in the Unity editor. Each test is
classified by summarize_unity_results. Only the four tests in TESTS can be
selected; the 30 s hold test is not one of them.

  run_ros_playmode.py --control-src DIR --params YAML [--image IMG] [--timeout SEC] [TEST ...]
"""
import argparse
import json
import os
import shutil
import socket
import subprocess
import sys
import time
from datetime import datetime, timezone
from pathlib import Path

import run_editmode as base
import summarize_unity_results as summarizer

TESTS = ("LiveConnection", "DriveDiagnostics", "LoopDelay", "Trace")
FIXTURE = "Robots.InvertedPendulum.Tests.InvertedPendulum{}Tests"
PORT, DOMAIN = 10002, 201  # the tests hard-code 127.0.0.1:10002
ENV = "source /opt/ros/humble/setup.bash"


def test_name(text):
    short = text[len("InvertedPendulum"):-len("Tests")] if text.startswith("InvertedPendulum") else text
    if short not in TESTS:
        raise argparse.ArgumentTypeError(f"not a selectable test: {text!r} (choose from {', '.join(TESTS)})")
    return short


def docker_run_cmd(name, image, control_src, out):
    return ["docker", "run", "-d", "--name", name, "-e", f"ROS_DOMAIN_ID={DOMAIN}", "-e", "ROS_TCP_PORT=10000",
            "-e", "START_FOXGLOVE=0", "-e", "ENDPOINT_EXECUTOR=st", "-p", f"127.0.0.1:{PORT}:10000",
            "-v", f"{control_src}:/ws/src/balance_bot_control:ro", "-v", f"{out}:/work", image]


def controller_cmd(test):
    return (f"{ENV}; source /ws/install/setup.bash; exec ros2 run balance_bot_control balance_controller_node "
            f"--ros-args -r __node:=balance_controller --params-file /work/balance_controller.yaml "
            f"-p use_sim_time:=true >> /work/controller-{test}.log 2>&1")


def sh(argv, **kw):
    return subprocess.run(argv, capture_output=True, text=True, **kw)


def exec_in(name, script, detach=False):
    return sh(["docker", "exec"] + (["-d"] if detach else []) + [name, "bash", "-c", script])


def port_free():
    with socket.socket() as s:
        return s.connect_ex(("127.0.0.1", PORT)) != 0


def preflight(a, unity):
    errs = []
    for label, path, want in (("Unity editor", unity, "is_file"), ("--control-src", a.control_src, "is_dir"),
                              ("--params", a.params, "is_file")):
        if not getattr(Path(path), want)():
            errs.append(f"{label} not found: {path}")
    if Path(unity).is_file() and not os.access(unity, os.X_OK):
        errs.append(f"Unity editor is not executable: {unity}")
    if (base.REPO / "unity" / "Temp" / "UnityLockfile").exists():
        errs.append("unity/Temp/UnityLockfile exists (editor open or left over)")
    if not port_free():
        errs.append(f"port {PORT} is in use")
    if shutil.which("docker") is None:
        errs.append("docker not found")
    else:
        if sh(["docker", "image", "inspect", a.image]).returncode:
            errs.append(f"image not present (no pull is done): {a.image}")
        if sh(["docker", "ps", "-a", "-q", "--filter", f"name=^/{a.container}$"]).stdout.strip():
            errs.append(f"container already exists, not touched: {a.container}")
    return errs


def remove_container(name):
    """docker rm -f our container (preflight showed the name was free); a further Ctrl-C only restarts it."""
    while True:
        try:
            sh(["docker", "rm", "-f", name])
            return
        except KeyboardInterrupt:
            continue


def wait_listening(name, seconds):
    hexport = f"{10000:04X}"
    for _ in range(seconds):
        if exec_in(name, f"grep -qiE ':{hexport} [0-9A-F:]+ 0A' /proc/net/tcp /proc/net/tcp6").returncode == 0:
            return True
        time.sleep(1)
    return False


def run_test(a, unity, out, test):
    exec_in(a.container, 'pkill -f "[b]alance_controller_node"; sleep 1')
    exec_in(a.container, controller_cmd(test), detach=True)
    time.sleep(3)
    results, log = out / f"{test}.xml", out / f"{test}.log"
    cmd = base.build_command(unity, base.REPO / "unity", results, log, FIXTURE.format(test))
    cmd[cmd.index("-testPlatform") + 1] = "PlayMode"
    code, timed_out = base.run_unity(cmd, a.timeout)
    summary = summarizer.summarize(results, code, timed_out)
    summary["results_file"] = results.name
    # a skipped test is not a pass for a live-connection run
    if summary["category"] == "tests_passed" and summary["counts"]["skipped"]:
        summary["category"] = "skipped_present"
    return summary


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("tests", nargs="*", type=test_name, metavar="TEST", help=f"default: {' '.join(TESTS)}")
    p.add_argument("--control-src", type=Path, required=True, help="balance_bot_control package directory")
    p.add_argument("--params", type=Path, required=True, help="balance_controller parameter YAML")
    p.add_argument("--image", default="robots-unity-sim/ros-humble:f1")
    p.add_argument("--container", default="sim-ros-unity-runner")
    p.add_argument("--timeout", type=base.positive(float), default=900, help="seconds per test")
    p.add_argument("--listen-timeout", type=base.positive(int), default=60)
    p.add_argument("--out-dir", type=Path, default=base.REPO / "eval" / "ros_playmode")
    a = p.parse_args(argv)
    tests = a.tests or list(TESTS)
    unity = Path(os.environ.get("UNITY", base.DEFAULT_UNITY))
    errs = preflight(a, unity)
    if errs:
        print("preflight failed:\n  " + "\n  ".join(errs), file=sys.stderr)
        return 2
    out = base.make_run_dir(a.out_dir.resolve())
    shutil.copy(a.params, out / "balance_controller.yaml")
    meta = {"started": datetime.now(timezone.utc).isoformat(), "image": a.image, "timeout_seconds": a.timeout,
            "tests": {}}
    try:
        run = sh(docker_run_cmd(a.container, a.image, a.control_src.resolve(), out))
        if run.returncode or not wait_listening(a.container, a.listen_timeout):
            print(f"container did not start listening on {PORT}: {run.stderr.strip()}", file=sys.stderr)
            return 3
        build = exec_in(a.container, f"{ENV}; cd /ws && colcon build --packages-select balance_bot_control "
                                     "--base-paths /ws/src")
        (out / "colcon-build.log").write_text(build.stdout + build.stderr)
        if build.returncode:
            print(f"colcon build failed, see {out / 'colcon-build.log'}", file=sys.stderr)
            return 3
        for t in tests:
            s = run_test(a, unity, out, t)
            (out / f"summary_{t}.json").write_text(json.dumps(s, ensure_ascii=False, indent=2) + "\n")
            meta["tests"][t] = {"category": s["category"], "exit_code": s["exit_code"], "counts": s.get("counts")}
            print(f"{t}: category={s['category']} exit_code={s['exit_code']}", file=sys.stderr)
    except KeyboardInterrupt:
        print("interrupted; any running Unity process group was killed, removing container", file=sys.stderr)
        meta["interrupted"] = True
        return 130
    finally:
        remove_container(a.container)
        meta["finished"] = datetime.now(timezone.utc).isoformat()
        base.write_json_atomic(out / "meta.json", meta)
    return 0 if all(t["category"] == "tests_passed" for t in meta["tests"].values()) else 1


if __name__ == "__main__":
    sys.exit(main())
