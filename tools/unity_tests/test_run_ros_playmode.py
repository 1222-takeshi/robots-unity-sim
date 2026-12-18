"""Tests for run_ros_playmode.py (no docker or Unity: both are replaced)."""
import json
import subprocess

import pytest

import run_ros_playmode as r

XML = ('<test-run total="1" passed="{p}" failed="{f}" inconclusive="0" skipped="{s}">'
       '<test-case fullname="A.B.C" result="{res}"/></test-run>')
OK = XML.format(p=1, f=0, s=0, res="Passed")


@pytest.fixture
def env(tmp_path, monkeypatch):
    unity = tmp_path / "Unity"; unity.write_text(""); unity.chmod(0o755)
    src = tmp_path / "ctl"; src.mkdir()
    yml = tmp_path / "p.yaml"; yml.write_text("x: 1\n")
    monkeypatch.setenv("UNITY", str(unity))
    monkeypatch.setattr(r.base, "REPO", tmp_path / "repo")
    monkeypatch.setattr(r, "port_free", lambda: True)
    monkeypatch.setattr(r.time, "sleep", lambda s: None)
    monkeypatch.setattr(r.shutil, "which", lambda n: "/usr/bin/docker")
    calls = []

    def sh(argv, **kw):
        calls.append(argv)
        out = ""
        if argv[:2] == ["docker", "ps"]:
            out = ""
        return subprocess.CompletedProcess(argv, 0, out, "")
    monkeypatch.setattr(r, "sh", sh)
    args = ["--control-src", str(src), "--params", str(yml), "--out-dir", str(tmp_path / "o")]
    return tmp_path, calls, args


def fake_unity(monkeypatch, outcomes):
    seen = []

    def run(cmd, timeout):
        code, timed_out, xml = outcomes[len(seen)]
        seen.append(cmd)
        if xml is not None:
            open(cmd[cmd.index("-testResults") + 1], "w").write(xml)
        return code, timed_out
    monkeypatch.setattr(r.base, "run_unity", run)
    return seen


@pytest.mark.parametrize("name", ["Hold", "HoldThirtySeconds", "InvertedPendulumHoldTests", "Physics", "a b", "-x"])
def test_only_listed_tests_are_selectable(env, monkeypatch, name):
    _, calls, args = env
    seen = fake_unity(monkeypatch, [])
    with pytest.raises(SystemExit) as e:
        r.main(args + [name])
    assert e.value.code == 2 and seen == [] and calls == []


def test_long_names_map_to_short_and_filter_is_playmode(env, monkeypatch):
    tmp, calls, args = env
    seen = fake_unity(monkeypatch, [(0, False, OK)])
    monkeypatch.setattr(r, "wait_listening", lambda n, s: True)
    assert r.main(args + ["InvertedPendulumLoopDelayTests"]) == 0
    cmd = seen[0]
    assert cmd[cmd.index("-testPlatform") + 1] == "PlayMode"
    assert cmd[cmd.index("-testFilter") + 1] == "Robots.InvertedPendulum.Tests.InvertedPendulumLoopDelayTests"


def test_preflight_failures_start_nothing(env, monkeypatch):
    tmp, calls, args = env
    monkeypatch.setattr(r, "port_free", lambda: False)
    (tmp / "repo" / "unity" / "Temp").mkdir(parents=True)
    (tmp / "repo" / "unity" / "Temp" / "UnityLockfile").write_text("")
    seen = fake_unity(monkeypatch, [])
    assert r.main(args) == 2
    assert seen == [] and not any(c[:2] == ["docker", "run"] for c in calls)


def test_existing_container_is_not_touched(env, monkeypatch):
    tmp, calls, args = env
    monkeypatch.setattr(r, "sh", lambda argv, **kw: subprocess.CompletedProcess(
        argv, 0, "abc123\n" if argv[:2] == ["docker", "ps"] else "", ""))
    assert r.main(args) == 2


def test_one_failing_test_gives_exit_1_and_container_removed(env, monkeypatch):
    tmp, calls, args = env
    seen = fake_unity(monkeypatch, [(0, False, OK), (1, False, XML.format(p=0, f=1, s=0, res="Failed")),
                                    (0, False, OK), (0, False, OK)])
    monkeypatch.setattr(r, "wait_listening", lambda n, s: True)
    assert r.main(args) == 1
    run_dir = next((tmp / "o").iterdir())
    meta = json.loads((run_dir / "meta.json").read_text())
    assert [t["category"] for t in meta["tests"].values()] == [
        "tests_passed", "test_failures", "tests_passed", "tests_passed"]
    assert (run_dir / "balance_controller.yaml").is_file()
    assert calls[-1] == ["docker", "rm", "-f", "sim-ros-unity-runner"]


def test_skipped_is_not_a_pass(env, monkeypatch):
    tmp, calls, args = env
    xml = ('<test-run total="2" passed="1" failed="0" inconclusive="0" skipped="1">'
           '<test-case fullname="A.B.C" result="Passed"/></test-run>')
    fake_unity(monkeypatch, [(0, False, xml)])
    monkeypatch.setattr(r, "wait_listening", lambda n, s: True)
    assert r.main(args + ["Trace"]) == 1
    assert json.loads((next((tmp / "o").iterdir()) / "meta.json").read_text())["tests"]["Trace"]["category"] == "skipped_present"


def test_timeout_and_missing_results_are_classified(env, monkeypatch):
    tmp, calls, args = env
    fake_unity(monkeypatch, [(-9, True, None), (0, False, None)])
    monkeypatch.setattr(r, "wait_listening", lambda n, s: True)
    assert r.main(args + ["Trace", "LoopDelay"]) == 1
    t = json.loads((next((tmp / "o").iterdir()) / "meta.json").read_text())["tests"]
    assert (t["Trace"]["category"], t["LoopDelay"]["category"]) == ("timeout", "no_results")


def test_listen_timeout_and_build_failure_exit_3_and_clean_up(env, monkeypatch):
    tmp, calls, args = env
    seen = fake_unity(monkeypatch, [])
    monkeypatch.setattr(r, "wait_listening", lambda n, s: False)
    assert r.main(args) == 3 and seen == [] and calls[-1][:3] == ["docker", "rm", "-f"]
    monkeypatch.setattr(r, "wait_listening", lambda n, s: True)
    monkeypatch.setattr(r, "exec_in", lambda n, s, detach=False: subprocess.CompletedProcess([], 1, "", "boom"))
    args2 = [a if a != str(tmp / "o") else str(tmp / "o2") for a in args]
    assert r.main(args2) == 3 and seen == []


def test_container_command_mounts_source_read_only_on_loopback_only():
    cmd = r.docker_run_cmd("c", "img", "/src", "/out")
    assert "127.0.0.1:10002:10000" in cmd and "/src:/ws/src/balance_bot_control:ro" in cmd
    assert "--privileged" not in cmd and cmd[-1] == "img"


# --- hardening tests -------------------------------------------------------

@pytest.mark.parametrize("value", ["inf", "-inf", "1e400", "nan", "0", "-1"])
def test_timeout_must_be_a_positive_finite_number(env, monkeypatch, value):
    _, calls, args = env
    seen = fake_unity(monkeypatch, [])
    with pytest.raises(SystemExit) as e:
        r.main(args + ["--timeout", value])
    assert e.value.code == 2 and seen == [] and calls == []


def test_listen_timeout_rejects_inf(env):
    _, _, args = env
    with pytest.raises(SystemExit) as e:
        r.main(args + ["--listen-timeout", "inf"])
    assert e.value.code == 2


def test_same_second_restart_gets_a_unique_dir_without_traceback(env, monkeypatch):
    from datetime import datetime as real
    tmp, calls, args = env

    class Frozen(real):
        @classmethod
        def now(cls, tz=None):
            return real(2026, 1, 1, 0, 0, 0, tzinfo=tz)
    monkeypatch.setattr(r.base, "datetime", Frozen)
    fake_unity(monkeypatch, [(0, False, OK)] * 8)
    monkeypatch.setattr(r, "wait_listening", lambda n, s: True)
    assert r.main(args + ["Trace"]) == 0
    assert r.main(args + ["Trace"]) == 0
    assert sorted(d.name for d in (tmp / "o").iterdir()) == ["run-20260101T000000Z", "run-20260101T000000Z-1"]


def test_unexecutable_unity_is_a_preflight_exit_2(env, monkeypatch, capsys):
    tmp, calls, args = env
    (tmp / "Unity").chmod(0o644)
    seen = fake_unity(monkeypatch, [])
    assert r.main(args) == 2
    assert "not executable" in capsys.readouterr().err
    assert seen == [] and not any(c[:2] == ["docker", "run"] for c in calls)


def test_sigint_during_unity_returns_130_and_removes_container(env, monkeypatch):
    tmp, calls, args = env
    monkeypatch.setattr(r, "wait_listening", lambda n, s: True)

    def interrupted(cmd, timeout):
        raise KeyboardInterrupt
    monkeypatch.setattr(r.base, "run_unity", interrupted)
    assert r.main(args + ["Trace"]) == 130
    assert calls[-1] == ["docker", "rm", "-f", "sim-ros-unity-runner"]
    assert json.loads((next((tmp / "o").iterdir()) / "meta.json").read_text())["interrupted"] is True


def test_interrupt_before_unity_does_not_claim_a_kill(env, monkeypatch, capsys):
    tmp, calls, args = env

    def interrupted(n, s):
        raise KeyboardInterrupt
    monkeypatch.setattr(r, "wait_listening", interrupted)
    seen = fake_unity(monkeypatch, [])
    assert r.main(args + ["Trace"]) == 130
    err = capsys.readouterr().err
    assert seen == [] and "Unity process group killed" not in err and "Traceback" not in err
    assert calls[-1] == ["docker", "rm", "-f", "sim-ros-unity-runner"]


def test_second_ctrl_c_while_removing_the_container_is_absorbed(env, monkeypatch, capsys):
    tmp, calls, args = env
    monkeypatch.setattr(r, "wait_listening", lambda n, s: True)
    seen = fake_unity(monkeypatch, [])

    def interrupted(cmd, timeout):
        raise KeyboardInterrupt
    monkeypatch.setattr(r.base, "run_unity", interrupted)
    inner, rm = r.sh, []

    def sh(argv, **kw):
        if argv[:3] == ["docker", "rm", "-f"]:
            rm.append(argv)
            if len(rm) == 1:
                raise KeyboardInterrupt  # double Ctrl-C while the container is being removed
        return inner(argv, **kw)
    monkeypatch.setattr(r, "sh", sh)
    assert r.main(args + ["Trace"]) == 130
    err = capsys.readouterr().err
    assert "Traceback" not in err and len(rm) == 2
    assert "container removed" not in err  # removal had not happened when the message was printed
    assert json.loads((next((tmp / "o").iterdir()) / "meta.json").read_text())["interrupted"] is True
