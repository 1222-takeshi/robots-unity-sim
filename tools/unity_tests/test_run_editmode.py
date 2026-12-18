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


class _InterruptingPopen(subprocess.Popen):
    """Real Popen that lets SIGINT land right after the child has started (before run_unity's try)."""
    def __init__(self, *a, **kw):
        super().__init__(*a, **kw)
        self.spawned.append(self)
        os.kill(os.getpid(), signal.SIGINT)
        time.sleep(0.2)  # let the handler run before Popen() returns


def _spawn_fake_unity(tmp_path):
    fake = tmp_path / "fakeunity.sh"
    fake.write_text("#!/bin/bash\nsleep 300 &\nwait\n")
    fake.chmod(0o755)
    return fake


def test_sigint_right_after_popen_still_kills_group_and_records_meta(tmp_path, monkeypatch, capsys):
    fake = _spawn_fake_unity(tmp_path)
    monkeypatch.setenv("UNITY", str(fake))
    spawned = []
    _InterruptingPopen.spawned = spawned
    monkeypatch.setattr(r.subprocess, "Popen", _InterruptingPopen)
    try:
        assert r.main(["--out-dir", str(tmp_path / "o"), "--timeout", "300"]) == 130
        pgid = spawned[0].pid
        for _ in range(50):
            if not _alive(pgid):
                break
            time.sleep(0.1)
        assert not _alive(pgid)
    finally:
        for p in spawned:
            try:
                os.killpg(p.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            p.wait()
    assert "Traceback" not in capsys.readouterr().err
    meta = json.loads(next((tmp_path / "o").iterdir()).joinpath("meta.json").read_text())
    assert meta["interrupted"] is True and meta["runs"] == []


@pytest.mark.parametrize("where", ["summarize", "summary_write"])
def test_sigint_after_unity_returns_records_meta_and_exits_130(env, monkeypatch, capsys, where):
    fake_unity(monkeypatch, [(0, False, PASSED)])
    if where == "summarize":
        def boom(*a, **kw):
            raise KeyboardInterrupt
        monkeypatch.setattr(r.summarizer, "summarize", boom)
    else:
        real = r.Path.write_text

        def write_text(self, *a, **kw):
            if self.name.startswith("summary_"):
                raise KeyboardInterrupt
            return real(self, *a, **kw)
        monkeypatch.setattr(r.Path, "write_text", write_text)
    assert r.main(["--out-dir", str(env / "o")]) == 130
    assert "Traceback" not in capsys.readouterr().err
    meta = json.loads(next((env / "o").iterdir()).joinpath("meta.json").read_text())
    assert meta["interrupted"] is True and meta["runs"] == []


def test_second_ctrl_c_while_reaping_is_absorbed(tmp_path):
    class Proc:
        pid = None
        def __init__(self):
            self.waits = 0
        def wait(self, timeout=None):
            self.waits += 1
            if self.waits <= 2:
                raise KeyboardInterrupt  # 1st: user Ctrl-C in main wait; 2nd: double Ctrl-C after killpg
            return -9
    p = Proc()
    child = subprocess.Popen(["sleep", "300"], start_new_session=True)
    p.pid = child.pid
    try:
        with pytest.raises(KeyboardInterrupt):
            orig = r.subprocess.Popen
            r.subprocess.Popen = lambda *a, **k: p
            try:
                r.run_unity(["x"], 300)
            finally:
                r.subprocess.Popen = orig
        assert p.waits == 3
        child.wait(timeout=5)
        assert child.returncode == -9
    finally:
        if child.poll() is None:
            child.kill()
            child.wait()


def test_sigint_between_repeat_runs_records_meta_and_exits_130(env, monkeypatch, capsys):
    fake_unity(monkeypatch, [(0, False, PASSED), (0, False, PASSED)])
    real = r.build_command
    n = []

    def build(*a, **kw):
        n.append(1)
        if len(n) == 2:  # between run 1 finishing and run 2 reaching run_unity
            raise KeyboardInterrupt
        return real(*a, **kw)
    monkeypatch.setattr(r, "build_command", build)
    assert r.main(["--repeat", "2", "--out-dir", str(env / "o")]) == 130
    err = capsys.readouterr().err
    assert "Traceback" not in err and "run 2/2: interrupted" in err
    run_dir = next((env / "o").iterdir())
    meta = json.loads((run_dir / "meta.json").read_text())
    assert meta["interrupted"] is True and [x["run"] for x in meta["runs"]] == [1]


class _TimeoutThenReap:
    """wait(): 1st TimeoutExpired (the run timed out); later a Ctrl-C, then the reaped exit code."""
    def __init__(self, pid, interrupt_in_reap):
        self.pid, self.waits, self.interrupt = pid, 0, interrupt_in_reap

    def wait(self, timeout=None):
        self.waits += 1
        if self.waits == 1:
            raise subprocess.TimeoutExpired("x", timeout)
        if self.waits == 2 and self.interrupt:
            raise KeyboardInterrupt
        return -9


def test_ctrl_c_while_reaping_after_timeout_is_absorbed(tmp_path, monkeypatch):
    child = subprocess.Popen(["sleep", "300"], start_new_session=True)
    try:
        monkeypatch.setattr(r.subprocess, "Popen", lambda *a, **k: _TimeoutThenReap(child.pid, True))
        assert r.run_unity(["x"], 1) == (-9, True)
        child.wait(timeout=5)
        assert child.returncode == -9
    finally:
        if child.poll() is None:
            child.kill()
            child.wait()


def test_ctrl_c_at_start_of_timeout_handler_still_kills_group(tmp_path, monkeypatch):
    child = subprocess.Popen(["sleep", "300"], start_new_session=True)
    real = r.kill_group_and_reap
    calls = []

    def reap(proc):
        calls.append(1)
        if len(calls) == 1:
            raise KeyboardInterrupt  # lands inside the TimeoutExpired handler, before any kill
        return real(proc)
    try:
        monkeypatch.setattr(r.subprocess, "Popen", lambda *a, **k: _TimeoutThenReap(child.pid, False))
        monkeypatch.setattr(r, "kill_group_and_reap", reap)
        with pytest.raises(KeyboardInterrupt):
            r.run_unity(["x"], 1)
        child.wait(timeout=5)
        assert child.returncode == -9 and len(calls) == 2
    finally:
        if child.poll() is None:
            child.kill()
            child.wait()


def test_sigint_handler_is_restored_after_a_normal_run():
    before = signal.getsignal(signal.SIGINT)
    assert r.run_unity(["true"], 10) == (0, False)
    assert signal.getsignal(signal.SIGINT) is before


def test_non_python_previous_handler_is_restored_to_the_default_handler(monkeypatch):
    real, calls = signal.signal, []

    def fake(sig, handler):
        calls.append(handler)
        return None if len(calls) == 1 else real(sig, handler)  # first call: old handler not set from Python
    monkeypatch.setattr(r.signal, "signal", fake)
    before = signal.getsignal(signal.SIGINT)
    try:
        assert r.run_unity(["true"], 10) == (0, False)
    finally:
        real(signal.SIGINT, before)
    assert calls[-1] is signal.default_int_handler


def test_interrupted_meta_write_leaves_the_old_file_whole(tmp_path, monkeypatch):
    meta = tmp_path / "meta.json"
    r.write_json_atomic(meta, {"v": 1})
    real = r.Path.write_text

    def write_text(self, *a, **kw):
        real(self, "{\"v\": 2, \"half", *a[1:], **kw)  # a partial write ...
        raise KeyboardInterrupt  # ... then Ctrl-C
    monkeypatch.setattr(r.Path, "write_text", write_text)
    with pytest.raises(KeyboardInterrupt):
        r.write_json_atomic(meta, {"v": 2})
    assert json.loads(meta.read_text()) == {"v": 1}
