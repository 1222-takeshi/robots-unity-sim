"""Tests for run_editmode.py (no Unity needed; the editor process is replaced)."""
import json
import os
import signal
import subprocess
import sys
import time

import pytest

import run_editmode as r

PASSED = ('<test-run total="1" passed="1" failed="0" inconclusive="0" skipped="0">'
          '<test-case fullname="A.B.C" result="Passed"/></test-run>')


@pytest.fixture
def env(tmp_path, monkeypatch):
    unity = tmp_path / "Unity"
    unity.write_text("")
    unity.chmod(0o755)
    monkeypatch.setenv("UNITY", str(unity))
    return tmp_path


def fake_unity(monkeypatch, outcomes):
    """outcomes: list of (exit_code, timed_out, xml or None), one per run."""
    seen = []

    def run(cmd, timeout):
        code, timed_out, xml = outcomes[len(seen)]
        seen.append((cmd, timeout))
        if xml is not None:
            open(cmd[cmd.index("-testResults") + 1], "w").write(xml)
        return code, timed_out
    monkeypatch.setattr(r, "run_unity", run)
    return seen


@pytest.mark.parametrize("args", [
    ["--timeout", "0"], ["--timeout", "-5"], ["--repeat", "0"], ["--repeat", "-1"],
    ["--repeat", "1.5"], ["--timeout", "nan"], ["--filter", ""],
    ["--filter", "-testPlatform"], ["--filter", "-testPlatform PlayMode"],
])
def test_bad_arguments_are_rejected_before_unity_runs(env, monkeypatch, args):
    seen = fake_unity(monkeypatch, [])
    with pytest.raises(SystemExit) as e:
        r.main(args + ["--out-dir", str(env / "o")])
    assert e.value.code != 0 and seen == []


def test_command_is_editmode_only_and_filter_is_one_argument(tmp_path):
    cmd = r.build_command("U", "P", "R.xml", "L.log", "Foo;Bar -testPlatform PlayMode")
    assert cmd[cmd.index("-testPlatform") + 1] == "EditMode"
    assert cmd.count("-testPlatform") == 1 and "PlayMode" not in cmd
    assert cmd[-2:] == ["-testFilter", "Foo;Bar -testPlatform PlayMode"]
    assert "-testFilter" not in r.build_command("U", "P", "R.xml", "L.log")


def test_repeat_writes_artifacts_and_meta_without_absolute_paths(env, monkeypatch):
    seen = fake_unity(monkeypatch, [(0, False, PASSED)] * 2)
    assert r.main(["--repeat", "2", "--timeout", "9", "--out-dir", str(env / "o")]) == 0
    (run,) = (env / "o").iterdir()
    assert sorted(f.name for f in run.iterdir()) == [
        "meta.json", "results_1.xml", "results_2.xml", "summary_1.json", "summary_2.json"]
    assert [t for _, t in seen] == [9, 9]
    meta_text = (run / "meta.json").read_text()
    meta = json.loads(meta_text)
    assert [x["category"] for x in meta["runs"]] == ["tests_passed"] * 2
    assert str(env) not in meta_text and str(r.REPO) not in meta_text
    assert json.loads((run / "summary_1.json").read_text())["results_file"] == "results_1.xml"


def test_timeout_is_passed_to_the_summarizer(env, monkeypatch):
    fake_unity(monkeypatch, [(-9, True, PASSED)])
    assert r.main(["--out-dir", str(env / "o")]) == 1
    (run,) = (env / "o").iterdir()
    meta = json.loads((run / "meta.json").read_text())["runs"][0]
    assert (meta["category"], meta["timed_out"]) == ("timeout", True)


def test_abnormal_exit_and_missing_results_are_classified(env, monkeypatch):
    fake_unity(monkeypatch, [(3, False, PASSED), (1, False, None)])
    assert r.main(["--repeat", "2", "--out-dir", str(env / "o")]) == 1
    (run,) = (env / "o").iterdir()
    cats = [x["category"] for x in json.loads((run / "meta.json").read_text())["runs"]]
    assert cats == ["exit_code_nonzero", "no_results"]


def test_missing_editor_is_an_error(env, monkeypatch):
    monkeypatch.setenv("UNITY", str(env / "nope"))
    assert r.main(["--out-dir", str(env / "o")]) == 2


# --- hardening tests -------------------------------------------------------

@pytest.mark.parametrize("value", ["inf", "-inf", "1e400", "Infinity", "nan", "0", "-1"])
def test_timeout_must_be_a_positive_finite_number(env, monkeypatch, capsys, value):
    seen = fake_unity(monkeypatch, [])
    with pytest.raises(SystemExit) as e:
        r.main(["--timeout", value, "--out-dir", str(env / "o")])
    assert e.value.code == 2 and seen == []


def test_same_second_restart_gets_a_unique_dir_without_traceback(env, monkeypatch):
    from datetime import datetime as real

    class Frozen(real):
        @classmethod
        def now(cls, tz=None):
            return real(2026, 1, 1, 0, 0, 0, tzinfo=tz)
    monkeypatch.setattr(r, "datetime", Frozen)
    fake_unity(monkeypatch, [(0, False, PASSED)] * 2)
    assert r.main(["--out-dir", str(env / "o")]) == 0
    assert r.main(["--out-dir", str(env / "o")]) == 0
    names = sorted(d.name for d in (env / "o").iterdir())
    assert names == ["run-20260101T000000Z", "run-20260101T000000Z-1"]
    for d in (env / "o").iterdir():
        assert (d / "meta.json").is_file()


def test_unexecutable_unity_is_a_clean_exit_2(env, monkeypatch, capsys):
    (env / "Unity").chmod(0o644)
    seen = fake_unity(monkeypatch, [])
    assert r.main(["--out-dir", str(env / "o")]) == 2
    assert "not executable" in capsys.readouterr().err
    assert seen == [] and not (env / "o").exists()


def _alive(pgid):
    try:
        os.killpg(pgid, 0)
        return True
    except ProcessLookupError:
        return False


def test_sigint_kills_the_unity_process_group(tmp_path):
    """Real run_unity with a fake Unity that spawns a grandchild; SIGINT the runner."""
    pidfile = tmp_path / "pids"
    fake = tmp_path / "fakeunity.sh"
    fake.write_text(f"#!/bin/bash\nsleep 300 &\necho $$ $! > {pidfile}\nwait\n")
    fake.chmod(0o755)
    driver = ("import sys, run_editmode as r\n"
              "sys.exit(r.main(['--out-dir', sys.argv[1], '--timeout', '300']))\n")
    here = os.path.dirname(os.path.abspath(__file__))
    proc = subprocess.Popen([sys.executable, "-c", driver, str(tmp_path / "o")], cwd=here,
                            env={**os.environ, "UNITY": str(fake)}, stderr=subprocess.PIPE, text=True)
    for _ in range(100):
        if pidfile.exists() and len(pidfile.read_text().split()) == 2:
            break
        time.sleep(0.1)
    pgid, child = map(int, pidfile.read_text().split())
    assert _alive(pgid)
    proc.send_signal(signal.SIGINT)
    _, err = proc.communicate(timeout=20)
    assert proc.returncode == 130 and "Traceback" not in err
    for _ in range(50):
        if not _alive(pgid):
            break
        time.sleep(0.1)
    assert not _alive(pgid)
    meta = json.loads(next((tmp_path / "o").iterdir()).joinpath("meta.json").read_text())
    assert meta["interrupted"] is True
