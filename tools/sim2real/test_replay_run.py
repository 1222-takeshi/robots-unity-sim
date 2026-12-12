"""ROS を使わず、合成データで再生実行ツールの計算部分を確かめる。"""
from datetime import datetime, timedelta, timezone
import hashlib

import pytest
import yaml

from replay_run import (CAMERA_META, CAMERA_RECORD_TOPICS, bag_sha256, build_meta,
                        find_missing_topics, make_run_id, record_topics_for, replay_scenario_yaml)

STARTED = datetime(2026, 11, 28, 6, 4, 53, tzinfo=timezone.utc)
SOURCE_ID = '20261128T060453Z_s01'


def test_make_run_id():
    assert make_run_id(STARTED, 'S01', 'x_other') == '20261128T060453Z_s01'
    jst = STARTED.astimezone(timezone(timedelta(hours=9)))
    assert make_run_id(jst, 'S01', SOURCE_ID) == '20261128T060453Z_s01'
    assert make_run_id(STARTED, None, '20260101T000000Z_Loop_A') == '20261128T060453Z_loop_a'
    assert make_run_id(STARTED, None, 'manual') == '20261128T060453Z_replay'


def test_bag_sha256(tmp_path):
    # 作る順と名前順を逆にして、名前順で連結することを確かめる
    (tmp_path / 'metadata.yaml').write_bytes(b'meta')
    (tmp_path / 'bag_0.mcap').write_bytes(b'data')
    joined = hashlib.sha256(b'data').hexdigest() + hashlib.sha256(b'meta').hexdigest()
    assert bag_sha256(tmp_path) == hashlib.sha256(joined.encode('ascii')).hexdigest()


def test_find_missing_topics(tmp_path):
    info = {'topics_with_message_count': [
        {'topic_metadata': {'name': '/cmd_vel', 'type': 'geometry_msgs/msg/Twist',
                            'serialization_format': 'cdr'},
         'message_count': 3},
    ]}
    (tmp_path / 'metadata.yaml').write_text(
        yaml.safe_dump({'rosbag2_bagfile_information': info}), encoding='utf-8')
    assert find_missing_topics(tmp_path, ['/cmd_vel']) == []
    assert find_missing_topics(tmp_path, ['/cmd_vel', '/odom']) == ['/odom']


def test_build_meta():
    source = {
        'robot': 'diffdrive', 'run_id': SOURCE_ID, 'mode': 'sim', 'seed': 7,
        'clock_source': 'sim', 'hashes': {'urdf': 'u', 'scenario': 'old'},
        'profile': {'unit': 'a', 'resolved_hash': 'p'},
    }
    git = {'sha': 'abc', 'dirty': False}
    meta = build_meta(source, 'new_id', STARTED, git, 'new', 'qos', 'baghash')
    assert list(meta) == ['robot', 'run_id', 'mode', 'started_at', 'git', 'seed', 'clock_source',
                          'hashes', 'profile', 'bag', 'qos_override', 'source_run']
    assert meta['run_id'] == 'new_id'
    assert meta['mode'] == 'replay'
    assert meta['started_at'] == '2026-11-28T06:04:53Z'
    assert meta['git'] == git
    assert meta['seed'] == 7
    assert meta['clock_source'] == 'sim'
    assert meta['hashes'] == {'urdf': 'u', 'scenario': 'new'}
    assert source['hashes']['scenario'] == 'old'
    assert meta['profile'] == source['profile']
    assert meta['bag'] == {'storage_id': 'mcap', 'path': 'bag'}
    assert meta['qos_override'] == 'qos'
    assert meta['source_run'] == {'run_id': SOURCE_ID, 'bag_sha256': 'baghash'}
    assert build_meta(source, 'new_id', STARTED, git, 'new', None, 'h')['qos_override'] is None
    # 欄が無い元の run からは付けない（既存の記録の形を変えない）
    assert 'ground_truth' not in meta


def test_build_meta_carries_ground_truth():
    source = {
        'robot': 'diffdrive', 'run_id': SOURCE_ID, 'mode': 'real', 'seed': None,
        'clock_source': 'wall', 'hashes': {}, 'profile': None,
        'ground_truth': {'method': 'apriltag', 'position_error_m': 0.012, 'yaw_error_deg': None},
    }
    git = {'sha': 'abc', 'dirty': False}
    meta = build_meta(source, 'new_id', STARTED, git, 'new', None, 'baghash')
    assert meta['ground_truth'] == source['ground_truth']
    assert list(meta)[-2:] == ['ground_truth', 'source_run']


def test_build_meta_camera():
    source = {
        'robot': 'diffdrive', 'run_id': SOURCE_ID, 'mode': 'sim', 'seed': None,
        'clock_source': 'sim', 'hashes': {}, 'profile': None,
        'ground_truth': {'method': 'sim', 'position_error_m': None, 'yaw_error_deg': None},
    }
    git = {'sha': 'abc', 'dirty': False}
    meta = build_meta(source, 'new_id', STARTED, git, 'new', None, 'baghash', camera=CAMERA_META)
    assert meta['camera'] == {
        'frame_id': 'camera_frame', 'base_frame': 'base_link',
        'image_topic': '/camera/image_raw', 'info_topic': '/camera/camera_info',
        'bag_path': 'bag_camera', 'truth_pose_topic': '/sim/truth', 'unit_profile': None,
    }
    assert list(meta)[-3:] == ['ground_truth', 'camera', 'source_run']


def test_build_meta_does_not_carry_camera():
    source = {
        'robot': 'diffdrive', 'run_id': SOURCE_ID, 'mode': 'real', 'seed': None,
        'clock_source': 'wall', 'hashes': {}, 'profile': None,
        'camera': dict(CAMERA_META, frame_id='real_camera_frame', truth_pose_topic=None),
    }
    git = {'sha': 'abc', 'dirty': False}
    assert 'camera' not in build_meta(source, 'new_id', STARTED, git, 'new', None, 'baghash')
    meta = build_meta(source, 'new_id', STARTED, git, 'new', None, 'baghash', camera=CAMERA_META)
    assert meta['camera'] == CAMERA_META


def test_camera_record_topics():
    assert CAMERA_RECORD_TOPICS == ('/camera/image_raw', '/camera/camera_info', '/sim/truth')


def test_replay_scenario_yaml():
    source = 'name: S01\ndistance_m: 1.0'
    text = replay_scenario_yaml(source, SOURCE_ID, ['/cmd_vel'])
    assert text.startswith(source + '\nreplay:\n')
    replay = {'source_run_id': SOURCE_ID, 'input_topics': ['/cmd_vel'],
              'tool': 'tools/sim2real/replay_run.py'}
    assert yaml.safe_load(text) == {'name': 'S01', 'distance_m': 1.0, 'replay': replay}
    minimal = yaml.safe_load(replay_scenario_yaml(None, SOURCE_ID, ['/cmd_vel']))
    assert minimal == {'name': 's01', 'replay': replay}


def test_replay_scenario_yaml_replaces_previous_section():
    first = replay_scenario_yaml('name: S01\n', 'first', ['/cmd_vel'])
    second = replay_scenario_yaml(first, 'second', ['/cmd_vel'])
    assert second.count('replay:\n') == 1
    assert yaml.safe_load(second)['replay']['source_run_id'] == 'second'


def test_record_topics_for():
    assert sorted(record_topics_for('diffdrive')) == sorted([
        '/tf', '/tf_static', '/eval/event', '/clock',                  # 記録仕様 §4.1
        '/cmd_vel', '/odom', '/imu', '/scan', '/joint_states',         # 記録仕様 §4.3
        '/sim/truth', '/sonar/front',                                  # 記録仕様 §4.3（任意）
    ])
    with pytest.raises(ValueError):
        record_topics_for('so101')
