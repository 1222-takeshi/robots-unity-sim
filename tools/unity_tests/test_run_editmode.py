"""Tests for run_editmode.py (no Unity needed; the editor process is replaced)."""
import json

import pytest

import run_editmode as r

PASSED = ('<test-run total="1" passed="1" failed="0" inconclusive="0" skipped="0">'
          '<test-case fullname="A.B.C" result="Passed"/></test-run>')


@pytest.fixture
def env(tmp_path, monkeypatch):
    unity = tmp_path / "Unity"
    unity.write_text("")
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
