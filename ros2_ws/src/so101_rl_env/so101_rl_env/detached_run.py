"""接続の切断に耐えるデタッチ起動と、その実行記録を扱う。

起動した側の端末や SSH 接続が切れても実行が途中で終わらないよう、監視役を
新しいセッションで起こし、標準入力を閉じ、出力はログへ回す。監視役が実行の
間ずっと起動ロックを持つため、二重起動の拒否と「今も動いているか」の確認は
PID の再利用に左右される PID の生存確認ではなくロックで判定できる。

実行そのものの排他（評価パイプラインのロックや段の状態記録）は既存の仕組み
のままで、ここでは置き換えない。タイムアウト、並行数、出力先のような未確定
の正式値はここでは決めず、コマンドと出力先は呼び出し側が明示する。
"""

import argparse
from datetime import datetime, timezone
import fcntl
import json
import os
from pathlib import Path
import signal
import subprocess
import sys

from . import run_manifest


RUN_RECORD = 'pipeline_run.json'
RUN_LOG = 'pipeline_detached.log'
LAUNCH_LOCK = '.pipeline.launch.lock'

# 起動したプロセスが残る間（テストなど）に監視役をゾンビにしないための控え。
# CLI は起動直後に終了し、監視役は init に引き取られる。
_supervisors = []


def _utc_now():
    return datetime.now(timezone.utc).isoformat()


def _lock_held(path):
    if not Path(path).exists():
        return False
    with Path(path).open('a') as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            return True
        fcntl.flock(lock, fcntl.LOCK_UN)
    return False


def _reap():
    _supervisors[:] = [process for process in _supervisors if process.poll() is None]


def status(output_dir):
    """直近のデタッチ実行の記録に、ロックから見た現在の様子を付けて返す。

    記録が無ければ None。`observed` は、起動ロックが保持されていれば
    `running`、終了が記録されていれば `finished`、記録上は実行中なのに
    ロックが空いていれば `supervisor_gone`（監視役が終了コードを書く前に
    消えた。実行側が残っているかは実行自身のロックと状態記録で確かめる）。
    """
    _reap()
    output_dir = Path(output_dir).expanduser()
    path = output_dir / RUN_RECORD
    if not path.exists():
        return None
    record = run_manifest.load_manifest(path)
    held = _lock_held(output_dir / LAUNCH_LOCK)
    latest = run_manifest.load_manifest(path)
    if latest != record:
        # 観測の途中で次の実行へ移った。古い記録と新しいロックを組み合わせない。
        record, held = latest, _lock_held(output_dir / LAUNCH_LOCK)
    if held:
        record['observed'] = 'running'
    elif record.get('state') == 'finished':
        record['observed'] = 'finished'
    else:
        record['observed'] = 'supervisor_gone'
    return record


def launch(command, output_dir, guard_lock=None):
    """コマンドをデタッチ起動し、実行が始まった時点の記録を返す。

    既にデタッチ実行が動いている場合と、`guard_lock`（実行自身のロック）が
    保持されている場合は、何も起動せず記録も書き換えずに ValueError で
    拒否する。監視役が起動の成否をパイプで知らせるまで待つため、拒否や
    起動失敗を成功と取り違えない。
    """
    if not command or not all(isinstance(part, str) for part in command):
        raise ValueError('detached command must be a non-empty list of strings')
    output_dir = Path(output_dir).expanduser()
    output_dir.mkdir(parents=True, exist_ok=True)
    _reap()
    env = dict(os.environ)
    source = str(Path(__file__).resolve().parents[1])
    paths = env.get('PYTHONPATH', '').split(os.pathsep)
    if source not in paths:
        env['PYTHONPATH'] = os.pathsep.join([source, *filter(None, paths)])
    read_fd, write_fd = os.pipe()
    argv = [sys.executable, '-m', 'so101_rl_env.detached_run',
            '--output-dir', str(output_dir), '--ready-fd', str(write_fd)]
    if guard_lock is not None:
        argv += ['--guard-lock', str(guard_lock)]
    argv += ['--', *command]
    try:
        with (output_dir / RUN_LOG).open('a', encoding='utf-8') as log:
            process = subprocess.Popen(
                argv, stdin=subprocess.DEVNULL, stdout=log,
                stderr=subprocess.STDOUT, start_new_session=True,
                pass_fds=(write_fd,), env=env)
    except BaseException:
        os.close(read_fd)
        raise
    finally:
        os.close(write_fd)
    _supervisors.append(process)
    with os.fdopen(read_fd, encoding='utf-8') as ready:
        line = ready.readline()
    if not line:
        raise ValueError(f'detached supervisor exited before reporting; see {RUN_LOG}')
    message = json.loads(line)
    if 'error' in message:
        raise ValueError(message['error'])
    return message['record']


def _report(ready_fd, message):
    try:
        os.write(ready_fd, (json.dumps(message) + '\n').encode('utf-8'))
    except OSError:
        # 起動した側が通知の前に消えても、監視役は実行を見届けて記録する。
        pass
    finally:
        os.close(ready_fd)


def _supervise(output_dir, ready_fd, guard_lock, command):
    with (output_dir / LAUNCH_LOCK).open('a') as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            _report(ready_fd, {'error': f'detached run already running: {output_dir}'})
            return 1
        if guard_lock is not None and _lock_held(guard_lock):
            _report(ready_fd, {'error': f'pipeline already running: {output_dir}'})
            return 1
        record = {
            'schema_version': 1, 'state': 'starting', 'command': command,
            'output_dir': str(output_dir), 'supervisor_pid': os.getpid(),
            'pid': None, 'started_utc': _utc_now(), 'ended_utc': None,
            'exit_code': None, 'error': None, 'log': RUN_LOG,
        }
        path = output_dir / RUN_RECORD
        run_manifest.write_manifest(path, record)
        child, pending = None, []

        def forward(signum, _frame):
            # 監視役だけ止めて実行やその段のプロセスを取り残さない。
            # 起動の途中で届いた停止要求は、実行ができてから届ける。
            if child is None:
                pending.append(signum)
            elif child.poll() is None:
                try:
                    os.killpg(child.pid, signum)
                except OSError:
                    child.send_signal(signum)

        for signum in (signal.SIGTERM, signal.SIGINT):
            signal.signal(signum, forward)
        try:
            # 出力は監視役の標準出力（ログ）をそのまま継ぐ。実行側にも専用の
            # セッションを作り、停止を段のプロセスまでまとめて届けられるようにする。
            child = subprocess.Popen(command, stdin=subprocess.DEVNULL,
                                     start_new_session=True)
        except OSError as exc:
            record.update(state='finished', ended_utc=_utc_now(),
                          error=f'{type(exc).__name__}: {exc}')
            run_manifest.write_manifest(path, record)
            _report(ready_fd, {'error': record['error']})
            return 1
        for signum in pending:
            forward(signum, None)
        record.update(state='running', pid=child.pid)
        run_manifest.write_manifest(path, record)
        _report(ready_fd, {'record': record})
        exit_code = child.wait()
        record.update(state='finished', ended_utc=_utc_now(), exit_code=exit_code)
        run_manifest.write_manifest(path, record)
    return 0


def main(argv=None):
    """監視役の入口。`launch` からのみ起こされる。"""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir', required=True)
    parser.add_argument('--ready-fd', required=True, type=int)
    parser.add_argument('--guard-lock')
    parser.add_argument('command', nargs=argparse.REMAINDER)
    args = parser.parse_args(argv)
    command = args.command[1:] if args.command[:1] == ['--'] else args.command
    return _supervise(Path(args.output_dir), args.ready_fd, args.guard_lock, command)


if __name__ == '__main__':
    raise SystemExit(main())
