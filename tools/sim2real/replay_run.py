#!/usr/bin/env python3
"""replay_run.py - 実行記録の指令入力だけを sim に再生し、sim の出力を別の run として記録する。

記録仕様 v1（docs/sim2real/recording_spec.md）の run（meta.json、MCAP の bag、scenario.yaml）を
入力にする。再生方法は新しく定めず R-08 の層（ros2 bag play）に従う。対象は diffdrive だけ。
sim（Unity プレイヤー、ROS-TCP-Endpoint、ddr_bringup の sim.launch.py）が動いている状態で使う。

使い方:
    replay_run.py <source_run_dir> [--out-dir <dir>] [--topics <topic>...] [--qos-override <file>]
                  [--ready-timeout 60] [--settle-s 3] [--camera]

    --out-dir        新しい run の置き場の親。省略時は source_run_dir の親
    --topics         bag から再生する入力トピック。省略時は /cmd_vel
    --qos-override   記録と再生の両方に渡す QoS override ファイル
    --ready-timeout  sim の準備完了を待つ時間 [s]（壁時計）
    --settle-s       再生終了後に記録を続ける時間 [s]（シミュ時刻）
    --camera         カメラと真値も bag_camera/ に分けて記録し、meta に camera を書く

終了コード 0: 記録できた、1: 記録できなかった。
"""
import argparse
from datetime import datetime, timezone
import hashlib
import json
import math
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import time

import yaml


TOOL_PATH = 'tools/sim2real/replay_run.py'
REPO_ROOT = Path(__file__).resolve().parents[2]
# 記録仕様 §4.1（共通）と §4.3（2 輪車両）
RECORD_TOPICS = {
    'diffdrive': ('/cmd_vel', '/odom', '/imu', '/scan', '/joint_states',
                  '/tf', '/tf_static', '/clock', '/eval/event',
                  '/sim/truth', '/sonar/front'),
}
# 記録仕様 §4.6（任意：カメラ）。本体 bag/ とは分けて bag_camera/ に記録する
CAMERA_RECORD_TOPICS = ('/camera/image_raw', '/camera/camera_info', '/sim/truth')
# --camera で meta.json に書く camera（記録仕様 §3。diffdrive の sim の値）
CAMERA_META = {
    'frame_id': 'camera_frame',
    'base_frame': 'base_link',
    'image_topic': '/camera/image_raw',
    'info_topic': '/camera/camera_info',
    'bag_path': 'bag_camera',
    'truth_pose_topic': '/sim/truth',
    'unit_profile': None,
}

RECORDER_TIMEOUT_S = 30.0     # 記録側の購読がそろうまで（壁時計）
PLAYER_APPEAR_S = 15.0        # player のサービスが現れるまで（壁時計）
PLAYER_GATE_S = 3.0           # paused の確認から resume まで（壁時計）
PLAYER_EXTRA_S = 0.4          # publisher を確認してから resume するまで
SETTLE_TIMEOUT_S = 30.0       # --settle-s 分の /clock を待つ上限（壁時計）
EVENT_FLUSH_S = 0.5           # 終了の節目を出してから記録を止めるまで
STOP_TIMEOUT_S = 30.0         # SIGINT から SIGTERM まで


class ReplayError(Exception):
    pass


# ---- 計算部分（ROS 非依存） ----

def _fallback_scenario_name(source_run_id):
    return source_run_id.partition('_')[2] or 'replay'


def make_run_id(started, scenario_name, source_run_id):
    """開始時刻（UTC）とシナリオ名の小文字から run_id を作る。started は timezone 付き。"""
    name = scenario_name or _fallback_scenario_name(source_run_id)
    stamp = started.astimezone(timezone.utc).strftime('%Y%m%dT%H%M%SZ')
    return f'{stamp}_{str(name).lower().replace("/", "_")}'


def bag_sha256(bag_dir):
    """bag ディレクトリ内の各ファイルの SHA-256（16 進）をファイル名順に連結した文字列の SHA-256。"""
    files = sorted((p for p in Path(bag_dir).iterdir() if p.is_file()), key=lambda p: p.name)
    return hashlib.sha256(''.join(file_sha256(p) for p in files).encode('ascii')).hexdigest()


def file_sha256(path):
    digest = hashlib.sha256()
    with open(path, 'rb') as f:
        for chunk in iter(lambda: f.read(1 << 20), b''):
            digest.update(chunk)
    return digest.hexdigest()


def import_bag_io():
    path = str(REPO_ROOT / 'ros2_ws/src/sim2real_bringup')
    if path not in sys.path:
        sys.path.insert(0, path)
    from sim2real_bringup import bag_io
    return bag_io


def find_missing_topics(bag_dir, topics):
    """topics のうち bag の metadata.yaml に無いものを、指定順で返す。"""
    present = import_bag_io().bag_topics(str(bag_dir))
    return [topic for topic in topics if topic not in present]


def record_topics_for(robot):
    if robot not in RECORD_TOPICS:
        raise ValueError(f'対象外の robot です: {robot!r}（対応は {", ".join(RECORD_TOPICS)} のみ）')
    return list(RECORD_TOPICS[robot])


def build_meta(source_meta, run_id, started, git, scenario_sha256, qos_override, source_bag_sha256,
               camera=None):
    """再生 run の meta.json の中身。キーは記録仕様 §3 の順で、最後に source_run。

    拡張キー ground_truth は、元の run にあれば引き継ぐ（再生 run の評価に使う
    真値は、元の記録と同じ取り方による）。

    拡張キー camera は、元の run にあっても引き継がず、引数で渡された場合だけ書く。
    camera はその run の bag に何を記録したかの記述であり、台帳と連番画像は run 固有のため。
    """
    hashes = dict(source_meta.get('hashes') or {})
    hashes['scenario'] = scenario_sha256
    meta = {
        'robot': source_meta['robot'],
        'run_id': run_id,
        'mode': 'replay',
        'started_at': started.astimezone(timezone.utc).strftime('%Y-%m-%dT%H:%M:%SZ'),
        'git': git,
        'seed': source_meta.get('seed'),
        'clock_source': 'sim',
        'hashes': hashes,
        'profile': source_meta.get('profile'),
        'bag': {'storage_id': 'mcap', 'path': 'bag'},
        'qos_override': qos_override,
    }
    if 'ground_truth' in source_meta:
        meta['ground_truth'] = source_meta['ground_truth']
    if camera is not None:
        meta['camera'] = camera
    meta['source_run'] = {'run_id': source_meta['run_id'], 'bag_sha256': source_bag_sha256}
    return meta


def replay_scenario_yaml(source_text, source_run_id, input_topics):
    """元の scenario.yaml の本文に replay 節を足す。元が None なら name と replay 節だけにする。"""
    if source_text is None:
        body = f'name: {json.dumps(_fallback_scenario_name(source_run_id))}\n'
    else:
        # 再生 run をさらに再生する場合は、キーが重複しないように前の replay 節を置き換える
        body = re.sub(r'(?m)^replay:.*(?:\n(?:[ \t].*)?)*(?:\n|\Z)', '', source_text)
        if body and not body.endswith('\n'):
            body += '\n'
    return (body
            + 'replay:\n'
            + f'  source_run_id: {source_run_id}\n'
            + f'  input_topics: [{", ".join(input_topics)}]\n'
            + f'  tool: {TOOL_PATH}\n')


def scenario_name_of(source_text):
    data = yaml.safe_load(source_text) if source_text is not None else None
    return data.get('name') if isinstance(data, dict) else None


# ---- 実行部分 ----

def git_state():
    def git(*args):
        return subprocess.run(['git', '-C', str(REPO_ROOT), *args], check=True,
                              capture_output=True, text=True).stdout.strip()
    try:
        return {'sha': git('rev-parse', 'HEAD'), 'dirty': bool(git('status', '--porcelain'))}
    except (OSError, subprocess.CalledProcessError):
        return {'sha': None, 'dirty': None}


def start_process(cmd, log=None):
    # 端末の Ctrl-C が子へ直接届かないように別セッションにし、止める順はこのツールが決める
    return subprocess.Popen(cmd, stdin=subprocess.DEVNULL, stdout=log,
                            stderr=subprocess.STDOUT if log else None, start_new_session=True)


def stop_process(proc):
    """SIGINT で止める。STOP_TIMEOUT_S で終わらなければ SIGTERM、さらに SIGKILL。"""
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGKILL):
        if proc.poll() is not None:
            break
        try:
            os.killpg(proc.pid, sig)
            proc.wait(timeout=STOP_TIMEOUT_S)
        except ProcessLookupError:
            break
        except subprocess.TimeoutExpired:
            print(f'replay_run: {sig.name} で終了しません（pid={proc.pid}）', file=sys.stderr)
    return proc.wait()


def make_node():
    """ツール自身のノードを作る。rclpy の import は実行時だけにする。"""
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import qos_profile_sensor_data
    from rosgraph_msgs.msg import Clock
    from rosidl_runtime_py.utilities import get_message
    from std_msgs.msg import String

    class ReplayNode(Node):
        def __init__(self):
            super().__init__('replay_run',
                             parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)])
            self.first_clock = None
            self.clock_advanced = False
            self.odom_count = 0
            # 記録側は publisher のあるトピックを購読するので、記録を始める前に作っておく
            self.event_pub = self.create_publisher(String, '/eval/event', 10)
            self.create_subscription(Clock, '/clock', self.on_clock, qos_profile_sensor_data)
            self.create_subscription(Odometry, '/odom', self.on_odom, 10)

        def on_clock(self, msg):
            t = (msg.clock.sec, msg.clock.nanosec)
            if self.first_clock is None:
                self.first_clock = t
            elif t > self.first_clock:
                self.clock_advanced = True

        def on_odom(self, _):
            self.odom_count += 1

        def now_s(self):
            return self.get_clock().now().nanoseconds / 1e9

        def spin(self, timeout=0.02):
            rclpy.spin_once(self, timeout_sec=timeout)

        def spin_for(self, duration):
            end = time.monotonic() + duration
            while time.monotonic() < end:
                self.spin()

        def hold_publishers(self, types):
            """何も出さない publisher を作る。

            ros2 bag record は publisher の無いトピックを購読しないため、再生前の入力トピックは
            このままでは記録側の購読がそろわない。
            """
            return [self.create_publisher(get_message(type_name), topic, 10)
                    for topic, type_name in types.items()]

        def event(self, text):
            self.event_pub.publish(String(data=text))

        def wait_recorder(self, topics, recorder, log_name='bag_record.log'):
            end = time.monotonic() + RECORDER_TIMEOUT_S
            while True:
                self.spin()
                if recorder.poll() is not None:
                    raise ReplayError(f'記録が終了しました（終了コード {recorder.returncode}。{log_name} を確認）')
                waiting = [t for t in topics if self.count_subscribers(t) < 1]
                if not waiting:
                    return
                if time.monotonic() > end:
                    raise ReplayError(f'{RECORDER_TIMEOUT_S} 秒以内に記録側の購読がそろいません: '
                                      f'{" ".join(waiting)}')

        def wait_ready(self, timeout):
            end = time.monotonic() + timeout
            while time.monotonic() < end:
                self.spin(0.05)
                if (self.clock_advanced and self.now_s() > 0 and self.odom_count > 0
                        and self.count_subscribers('/cmd_vel') >= 2):
                    return
            raise ReplayError(f'{timeout} 秒以内にそろいません（clock_advanced={self.clock_advanced} '
                              f'clock={self.now_s():.3f} odom={self.odom_count} '
                              f'cmd_vel_subscribers={self.count_subscribers("/cmd_vel")}）')

        def call(self, client, request, timeout):
            future = client.call_async(request)
            end = time.monotonic() + timeout
            while not future.done() and time.monotonic() < end:
                self.spin()
            return future.result() if future.done() else None

        def resume_player(self, topics, player):
            """--start-paused の player を、入力トピックの publisher を確認してから再開する。"""
            from rosbag2_interfaces.srv import IsPaused, Resume
            resume = self.create_client(Resume, '/rosbag2_player/resume')
            is_paused = self.create_client(IsPaused, '/rosbag2_player/is_paused')

            end = time.monotonic() + PLAYER_APPEAR_S
            while not is_paused.service_is_ready() and time.monotonic() < end and player.poll() is None:
                self.spin()
            if not is_paused.service_is_ready():
                print('replay_run: player が見つかりません。ゲートなしで進めます', file=sys.stderr)
                return

            deadline = time.monotonic() + PLAYER_GATE_S
            state = None
            while state is None and time.monotonic() < deadline:
                state = self.call(is_paused, IsPaused.Request(), 0.5)
            if state is not None and not state.paused:
                print('replay_run: player は止まっていません。ゲートなしで進めます', file=sys.stderr)
                return
            if state is None:
                # 止まったままだと終了しないので、確認できなくても resume は呼ぶ
                print('replay_run: player の paused を確認できません。そのまま再開します', file=sys.stderr)

            while time.monotonic() < deadline and not all(self.count_publishers(t) > 0 for t in topics):
                self.spin()
            self.spin_for(PLAYER_EXTRA_S)
            if self.call(resume, Resume.Request(), 1.0) is None:
                print('replay_run: resume の応答がありません', file=sys.stderr)

        def wait_player(self, player, recorders):
            while player.poll() is None:
                self.spin()
                for recorder in recorders:
                    if recorder.poll() is not None:
                        raise ReplayError(f'再生中に記録が終了しました（終了コード {recorder.returncode}）')
            if player.returncode != 0:
                raise ReplayError(f'ros2 bag play が失敗しました（終了コード {player.returncode}）')

        def settle(self, duration):
            start = self.now_s()
            end = time.monotonic() + SETTLE_TIMEOUT_S
            while self.now_s() - start < duration:
                if time.monotonic() > end:
                    raise ReplayError(f'{SETTLE_TIMEOUT_S} 秒以内に /clock が {duration} 秒進みません')
                self.spin()

    return ReplayNode()


def record_and_play(run_dir, bag_dir, input_types, record_topics, qos_path,
                    source_run_id, ready_timeout, settle_s, camera=False):
    """記録を始め、sim の準備を待って再生し、記録を止める。失敗は例外にする。

    camera が True なら、2 つ目のレコーダで CAMERA_RECORD_TOPICS を bag_camera/ に記録する。
    """
    import rclpy
    from rclpy.signals import SignalHandlerOptions

    input_topics = list(input_types)
    qos_args = ['--qos-profile-overrides-path', str(qos_path)] if qos_path else []
    recorder = camera_recorder = player = node = None
    # シグナルは例外にして、finally で子プロセスを止める
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    try:
        node = make_node()
        held = node.hold_publishers(input_types)
        with (run_dir / 'bag_record.log').open('wb') as log:
            recorder = start_process(['ros2', 'bag', 'record', '-s', 'mcap', '-o', str(run_dir / 'bag'),
                                      '--topics', *record_topics, *qos_args], log)
        recorders = [recorder]
        if camera:
            with (run_dir / 'bag_camera_record.log').open('wb') as log:
                camera_recorder = start_process(
                    ['ros2', 'bag', 'record', '-s', 'mcap', '-o', str(run_dir / 'bag_camera'),
                     '--topics', *CAMERA_RECORD_TOPICS, *qos_args], log)
            recorders.append(camera_recorder)
        node.wait_recorder(record_topics, recorder)
        if camera:
            node.wait_recorder(CAMERA_RECORD_TOPICS, camera_recorder, 'bag_camera_record.log')
        node.wait_ready(ready_timeout)
        # 再生開始のゲートが player の publisher を確かめられるように、ここで破棄する
        for publisher in held:
            node.destroy_publisher(publisher)
        node.event(f'replay_start source_run_id={source_run_id}')
        # --clock は付けない。時刻源は Unity の /clock
        player = start_process(['ros2', 'bag', 'play', str(bag_dir),
                                '--topics', *input_topics, '--rate', '1.0', '--start-paused', *qos_args])
        node.resume_player(input_topics, player)
        node.wait_player(player, recorders)
        node.settle(settle_s)
        node.event(f'replay_end source_run_id={source_run_id}')
        node.spin_for(EVENT_FLUSH_S)
        for proc in recorders:
            if proc.poll() is not None:
                raise ReplayError(f'記録が途中で終了しました（終了コード {proc.returncode}）')
        for proc in recorders:
            stop_process(proc)
    finally:
        for proc in (player, recorder, camera_recorder):
            if proc is not None:
                stop_process(proc)
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def replay(args):
    source = args.source_run_dir.resolve()
    with (source / 'meta.json').open(encoding='utf-8') as f:
        source_meta = json.load(f)
    robot, source_run_id = source_meta['robot'], source_meta['run_id']
    if robot != 'diffdrive':
        raise ReplayError(f'対象は diffdrive だけです（元の robot={robot!r}）')
    bag = source_meta.get('bag') or {}
    bag_dir = source / bag.get('path', 'bag')

    if '/clock' in args.topics:
        raise ReplayError('/clock は再生しません（時刻源は Unity の /clock）')
    missing = find_missing_topics(bag_dir, args.topics)
    if missing:
        raise ReplayError(f'bag に無いトピックがあります: {" ".join(missing)}')
    source_bag_sha256 = bag_sha256(bag_dir)
    qos_path = args.qos_override.resolve() if args.qos_override else None
    qos_hash = file_sha256(qos_path) if qos_path else None

    scenario_path = source / 'scenario.yaml'
    source_scenario = scenario_path.read_text(encoding='utf-8') if scenario_path.exists() else None
    started = datetime.now(timezone.utc)
    run_id = make_run_id(started, scenario_name_of(source_scenario), source_run_id)
    run_dir = (args.out_dir.resolve() if args.out_dir else source.parent) / run_id
    if run_dir.is_relative_to(source):
        raise ReplayError(f'出力先が元の run の中にあります: {run_dir}')
    if run_dir.exists():
        raise ReplayError(f'出力先が既にあります: {run_dir}')
    git = git_state()   # run ディレクトリを作る前の状態を残す
    run_dir.mkdir(parents=True)

    source_topics = import_bag_io().bag_topics(str(bag_dir))
    input_types = {topic: source_topics[topic][0] for topic in args.topics}

    record_and_play(run_dir, bag_dir, input_types, record_topics_for(robot), qos_path,
                    source_run_id, args.ready_timeout, args.settle_s, camera=args.camera)

    # 記録した bag が読めることを確かめてから meta.json を書く
    recorded = import_bag_io().bag_topics(str(run_dir / 'bag'))
    if args.camera:
        camera_topics = import_bag_io().bag_topics(str(run_dir / 'bag_camera'))
        for topic in CAMERA_RECORD_TOPICS:
            if camera_topics.get(topic, (None, 0))[1] == 0:
                raise ReplayError(f'bag_camera に記録がありません: {topic}')
    scenario = replay_scenario_yaml(source_scenario, source_run_id, args.topics).encode('utf-8')
    (run_dir / 'scenario.yaml').write_bytes(scenario)
    meta = build_meta(source_meta, run_id, started, git, hashlib.sha256(scenario).hexdigest(),
                      qos_hash, source_bag_sha256, camera=CAMERA_META if args.camera else None)
    (run_dir / 'meta.json').write_text(json.dumps(meta, ensure_ascii=False, indent=2) + '\n',
                                       encoding='utf-8')
    counts = ' '.join(f'{topic}={count}' for topic, (_, count) in sorted(recorded.items()))
    print(f'replay_run: {run_dir} {counts}')


def interrupt(signum, _):
    raise KeyboardInterrupt(signal.Signals(signum).name)


def main():
    p = argparse.ArgumentParser(description='実行記録の指令入力を sim に再生して記録し直す')
    p.add_argument('source_run_dir', type=Path, help='元の run ディレクトリ')
    p.add_argument('--out-dir', type=Path, help='新しい run の置き場の親')
    p.add_argument('--topics', nargs='+', default=['/cmd_vel'], help='再生する入力トピック')
    p.add_argument('--qos-override', type=Path, help='QoS override ファイル')
    p.add_argument('--ready-timeout', type=float, default=60.0, help='sim の準備を待つ時間 [s]')
    p.add_argument('--settle-s', type=float, default=3.0, help='再生後に記録を続ける時間 [s]')
    p.add_argument('--camera', action='store_true',
                   help='カメラと真値も bag_camera/ に分けて記録し、meta に camera を書く')
    a = p.parse_args()
    if not (math.isfinite(a.ready_timeout) and a.ready_timeout > 0):
        p.error('--ready-timeout は正にしてください')
    if not (math.isfinite(a.settle_s) and a.settle_s >= 0):
        p.error('--settle-s は 0 以上にしてください')

    # 親で SIGINT を受けるように設定すると、子は既定の動作で起動する（無視を引き継がない）
    signal.signal(signal.SIGINT, interrupt)
    signal.signal(signal.SIGTERM, interrupt)
    try:
        replay(a)
    except KeyboardInterrupt as e:
        print(f'replay_run: 中断しました（{e}）', file=sys.stderr)
        return 1
    except (ReplayError, OSError, ValueError, KeyError, RuntimeError, ImportError, yaml.YAMLError) as e:
        print(f'replay_run: {e}', file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
