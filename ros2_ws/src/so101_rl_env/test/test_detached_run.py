from datetime import datetime, timezone
import fcntl
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import pytest

from so101_rl_env import detached_run, eval_pipeline


# 実評価や推論は起動しない。解放ファイルが置かれるまで待つ軽量の合成
# コマンドだけを使い、起動・二重起動・終了の記録を決定的に確かめる。
_STUB = """
import os
from pathlib import Path
import sys
import time
release, code = Path(sys.argv[1]), int(sys.argv[2])
print(f"sid={os.getsid(0)} stdin={sys.stdin.read()!r}", flush=True)
while not release.exists():
    time.sleep(0.01)
print('stub done', flush=True)
print('stub error', file=sys.stderr, flush=True)
raise SystemExit(code)
"""


def _command(tmp_path, code=0):
    return [sys.executable, '-c', _STUB, str(tmp_path / 'release'), str(code)]


def _wait_for(output_dir, observed):
    deadline = time.monotonic() + 10
    while time.monotonic() < deadline:
        record = detached_run.status(output_dir)
        if record is not None and record['observed'] == observed:
            return record
        time.sleep(0.01)
    raise AssertionError(f'detached run never became {observed}: {record}')


def test_status_without_a_record_is_none(tmp_path):
    assert detached_run.status(tmp_path) is None


def test_detached_run_outlives_the_launcher_and_records_completion(tmp_path):
    output_dir = tmp_path / 'out'
    record = detached_run.launch(_command(tmp_path), output_dir)
    # 起動は実行の完了を待たずに戻り、記録には実行と監視役の双方が残る。
    assert record['state'] == 'running'
    assert record['pid'] != record['supervisor_pid']
    assert record['exit_code'] is None and record['ended_utc'] is None
    assert detached_run.status(output_dir)['observed'] == 'running'
    released = datetime.now(timezone.utc).isoformat()
    (tmp_path / 'release').write_text('', encoding='utf-8')
    finished = _wait_for(output_dir, 'finished')
    assert finished['exit_code'] == 0 and finished['error'] is None
    assert finished['ended_utc'] >= released
    assert finished['pid'] == record['pid'] and finished['ended_utc']
    log = (output_dir / detached_run.RUN_LOG).read_text(encoding='utf-8')
    # 新しいセッションで標準入力が閉じているため、起動した接続の切断や
    # 端末の終了で巻き込まれない。標準出力と標準エラーは同じログに残る。
    sid = int(log.split('sid=')[1].split()[0])
    assert sid != os.getsid(0) and "stdin=''" in log
    assert 'stub done' in log and 'stub error' in log
    assert json.loads((output_dir / detached_run.RUN_RECORD).read_text(
        encoding='utf-8'))['command'] == _command(tmp_path)


def test_second_launch_is_refused_without_rewriting_the_record(tmp_path):
    output_dir = tmp_path / 'out'
    record = detached_run.launch(_command(tmp_path), output_dir)
    with pytest.raises(ValueError, match='already running'):
        detached_run.launch(_command(tmp_path), output_dir)
    assert detached_run.status(output_dir)['pid'] == record['pid']
    (tmp_path / 'release').write_text('', encoding='utf-8')
    assert _wait_for(output_dir, 'finished')['exit_code'] == 0
    # 終わった後は同じ出力先で再び起動でき、ログは追記される。
    again = detached_run.launch(
        [sys.executable, '-c', "print('second run')"], output_dir)
    assert again['pid'] != record['pid']
    assert _wait_for(output_dir, 'finished')['exit_code'] == 0
    log = (output_dir / detached_run.RUN_LOG).read_text(encoding='utf-8')
    assert 'stub done' in log and 'second run' in log


def test_failure_exit_code_is_recorded(tmp_path):
    (tmp_path / 'release').write_text('', encoding='utf-8')
    detached_run.launch(_command(tmp_path, code=3), tmp_path / 'out')
    finished = _wait_for(tmp_path / 'out', 'finished')
    assert finished['exit_code'] == 3 and finished['error'] is None


def test_held_guard_lock_refuses_before_any_record(tmp_path):
    output_dir = tmp_path / 'out'
    output_dir.mkdir()
    with (output_dir / eval_pipeline.LOCK_FILE).open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        with pytest.raises(ValueError, match='pipeline already running'):
            detached_run.launch(_command(tmp_path), output_dir,
                                guard_lock=output_dir / eval_pipeline.LOCK_FILE)
    assert detached_run.status(output_dir) is None


def test_missing_command_is_reported_and_recorded(tmp_path):
    output_dir = tmp_path / 'out'
    with pytest.raises(ValueError, match='FileNotFoundError'):
        detached_run.launch([str(tmp_path / 'no-such-command')], output_dir)
    record = detached_run.status(output_dir)
    assert record['observed'] == 'finished' and record['exit_code'] is None
    assert 'FileNotFoundError' in record['error']


def test_supervisor_death_is_not_reported_as_finished(tmp_path):
    output_dir = tmp_path / 'out'
    record = detached_run.launch(_command(tmp_path), output_dir)
    os.kill(record['supervisor_pid'], signal.SIGKILL)
    try:
        gone = _wait_for(output_dir, 'supervisor_gone')
        assert gone['state'] == 'running' and gone['exit_code'] is None
    finally:
        (tmp_path / 'release').write_text('', encoding='utf-8')


def test_stopping_the_supervisor_stops_the_run_and_records_the_signal(tmp_path):
    output_dir = tmp_path / 'out'
    record = detached_run.launch(_command(tmp_path), output_dir)
    os.kill(record['supervisor_pid'], signal.SIGTERM)
    finished = _wait_for(output_dir, 'finished')
    assert finished['exit_code'] == -signal.SIGTERM


def test_pipeline_detach_hands_the_same_run_to_the_launcher(tmp_path, monkeypatch, capsys):
    output_dir = tmp_path / 'out'
    plan = tmp_path / 'plan.json'
    plan.write_text(json.dumps({'output_dir': str(output_dir)}), encoding='utf-8')
    calls = []

    def launch(command, directory, guard_lock=None):
        calls.append((command, directory, guard_lock))
        return {'pid': 123, 'output_dir': str(directory)}

    monkeypatch.setattr(eval_pipeline.detached_run, 'launch', launch)
    def validate(plan_data, *, plan_path, detached):
        assert plan_path == plan and detached
        assert plan_data == {'output_dir': str(output_dir)}

    monkeypatch.setattr(eval_pipeline, 'validate_plan', validate)
    assert eval_pipeline.main(
        ['run', '--plan', str(plan), '--detach', '--retry', 'a', '--retry', 'b']) == 0
    assert calls == [(
        [sys.executable, '-m', 'so101_rl_env.eval_pipeline', 'run',
         '--plan', str(plan),
         '--plan-sha256', hashlib.sha256(plan.read_bytes()).hexdigest(),
         '--retry', 'a', '--retry', 'b'],
        output_dir, output_dir / eval_pipeline.LOCK_FILE)]
    assert 'detached: pid=123' in capsys.readouterr().out


def test_pipeline_status_shows_the_detached_record(tmp_path, capsys):
    output_dir = tmp_path / 'out'
    output_dir.mkdir()
    eval_pipeline.run_manifest.write_manifest(output_dir / detached_run.RUN_RECORD, {
        'state': 'finished', 'pid': 123, 'supervisor_pid': 122,
        'exit_code': 3, 'error': None})
    plan = tmp_path / 'plan.json'
    plan.write_text(json.dumps({'output_dir': str(output_dir)}), encoding='utf-8')
    assert eval_pipeline.main(['status', '--plan', str(plan)]) == 0
    out = capsys.readouterr().out
    assert 'detached: finished pid=123 supervisor_pid=122 exit_code=3' in out
    assert 'No pipeline state file' in out


def test_run_outlives_the_process_that_launched_it(tmp_path):
    # 起動したプロセス自体が終了しても、実行は続いて記録まで残る。
    output_dir = tmp_path / 'out'
    source = str(Path(detached_run.__file__).resolve().parents[1])
    launcher = (
        'import sys; from so101_rl_env import detached_run; '
        'detached_run.launch(sys.argv[2:], sys.argv[1])')
    subprocess.run([sys.executable, '-c', launcher, str(output_dir),
                    *_command(tmp_path)], check=True,
                   env={**os.environ, 'PYTHONPATH': source})
    assert detached_run.status(output_dir)['observed'] == 'running'
    (tmp_path / 'release').write_text('', encoding='utf-8')
    assert _wait_for(output_dir, 'finished')['exit_code'] == 0


def test_plan_replaced_after_launch_is_not_run(tmp_path):
    plan = tmp_path / 'plan.json'
    plan.write_text(json.dumps({'output_dir': str(tmp_path / 'out')}), encoding='utf-8')
    reason = eval_pipeline.run_pipeline(plan, expected_sha256='0' * 64)
    assert reason == 'plan changed since it was launched'
    assert not (tmp_path / 'out').exists()
