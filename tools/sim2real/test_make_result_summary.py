"""合成した記録と 1-P1a PoC の golden を使い、ROS なしで結果サマリ変換を検証する。"""
import json

import pytest

from make_result_summary import build_summary, main


GOLDEN_PREFIX = '/example/workspace/eval'


def write_json(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data), encoding='utf-8')


def write_text(path, text):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text, encoding='utf-8')


def meta(run_id):
    """1-P1a PoC の基盤側実記録（20261128T060453Z_s01 系）の meta.json。"""
    return {
        'robot': 'diffdrive',
        'run_id': run_id,
        'mode': 'sim',
        'started_at': '2026-11-28T06:04:53Z',
        'git': {'sha': '5db684da39965d479badbf76bfe3190362a180f8', 'dirty': True},
        'seed': None,
        'clock_source': 'sim',
        'hashes': {
            'urdf': None,
            'calibration': None,
            'unity_config': '1a2eee0e56551f0d66b379b5e11deeaf891f43bf20c8599dd089fab0af76818a',
            'scenario': '3872b20f6768c568f7f1949960a56159008208ee5399d48ed81668d88aef8e04',
            'container_digest': 'sha256:edb49728b6f9b312b4515c6b543831094c3cbc02882feeed3f872b22cfd9f2b5',
        },
        'profile': {'unit': 'default', 'resolved_hash': 'c7a535da8fa1'},
        'bag': {'storage_id': 'mcap', 'path': 'bag'},
        'qos_override': None,
    }


def compare(run_a, run_b, final_position, final_yaw):
    """PoC の実記録の compare.json（stamp_axis を持たない旧形式）。"""
    return {
        'run_a': {'run_id': run_a, 'dir': f'/ws/eval/{run_a}'},
        'run_b': {'run_id': run_b, 'dir': f'/ws/eval/{run_b}'},
        'odom': {
            'samples_compared': 1183,
            'interval_s': [0.0, 59.055],
            'position_deviation_m': {
                'mean': final_position, 'max': final_position, 'rmse': final_position,
            },
            'final_position_deviation_m': final_position,
            'final_yaw_deviation_rad': final_yaw,
        },
        'joint_states': {
            'left_wheel_joint': {'mean': 0.0, 'max': 0.0, 'rmse': 0.0},
            'right_wheel_joint': {'mean': 0.0, 'max': 0.0, 'rmse': 0.0},
        },
    }


# 叩き台文書の付録B（1-P1a PoC が基盤側の実記録から生成した version 0 の
# エントリー）。path と artifacts の基点（GOLDEN_PREFIX）は生成時の置き場所。
GOLDEN_ENTRIES = [
    {
        'run': {
            'run_id': '20261128T060453Z_s01_offset',
            'robot': 'diffdrive',
            'repo': 'robots-unity-sim',
            'mode': 'sim',
            'started_at': '2026-11-28T06:04:53Z',
            'scenario': {'name': 'S01'},
            'subject': {
                'git_sha': '5db684da39965d479badbf76bfe3190362a180f8',
                'profile_unit': 'default',
                'profile_hash': 'c7a535da8fa1',
            },
            'path': GOLDEN_PREFIX + '/20261128T060453Z_s01_offset',
        },
        'evaluation': {
            'kind': 'replay_compare',
            'tool': {'name': 'compare_runs.py', 'repo': 'robots-unity-sim'},
            'pair': {
                'run_a': '20261128T060453Z_s01',
                'run_b': '20261128T060453Z_s01_offset',
            },
        },
        'verdict': {
            'status': 'unjudged',
            'source': {'file': 'compare.json', 'field': '(判定なし: 記録値のみ)'},
            'criterion_ref': None,
        },
        'metrics': {
            'comparable': None,
            'samples_compared': 1183,
            'final_position_deviation_m': 0.1118033988749895,
            'final_yaw_deviation_rad': 0.03000000000000025,
        },
        'exit_code': None,
        'artifacts': [GOLDEN_PREFIX + '/compare/s01_offset_final/compare.json'],
    },
    {
        'run': {
            'run_id': '20261128T060453Z_s01',
            'robot': 'diffdrive',
            'repo': 'robots-unity-sim',
            'mode': 'sim',
            'started_at': '2026-11-28T06:04:53Z',
            'scenario': {'name': 'S01'},
            'subject': {
                'git_sha': '5db684da39965d479badbf76bfe3190362a180f8',
                'profile_unit': 'default',
                'profile_hash': 'c7a535da8fa1',
            },
            'path': GOLDEN_PREFIX + '/20261128T060453Z_s01',
        },
        'evaluation': {
            'kind': 'replay_compare',
            'tool': {'name': 'compare_runs.py', 'repo': 'robots-unity-sim'},
            'pair': {
                'run_a': '20261128T060453Z_s01',
                'run_b': '20261128T060453Z_s01',
            },
        },
        'verdict': {
            'status': 'unjudged',
            'source': {'file': 'compare.json', 'field': '(判定なし: 記録値のみ)'},
            'criterion_ref': None,
        },
        'metrics': {
            'comparable': None,
            'samples_compared': 1183,
            'final_position_deviation_m': 0.0,
            'final_yaw_deviation_rad': 0.0,
        },
        'exit_code': None,
        'artifacts': [GOLDEN_PREFIX + '/compare/s01_self_final/compare.json'],
    },
]


@pytest.fixture
def poc_root(tmp_path):
    """PoC の実記録と同じ並びの fixture（run 2件と比較記録2件）。"""
    root = tmp_path / 'eval'
    for run_id in ('20261128T060453Z_s01', '20261128T060453Z_s01_offset'):
        write_json(root / run_id / 'meta.json', meta(run_id))
        write_text(root / run_id / 'scenario.yaml', 'name: S01\n')
    write_json(root / 'compare' / 's01_offset_final' / 'compare.json',
               compare('20261128T060453Z_s01', '20261128T060453Z_s01_offset',
                       0.1118033988749895, 0.03000000000000025))
    write_json(root / 'compare' / 's01_self_final' / 'compare.json',
               compare('20261128T060453Z_s01', '20261128T060453Z_s01', 0.0, 0.0))
    return root


def test_golden_replay_compare(poc_root):
    summary = build_summary([str(poc_root)])
    assert summary['format'] == 'result-summary'
    assert summary['version'] == 1
    assert summary['status'] == 'confirmed'
    assert summary['generator'] == {'name': 'make_result_summary.py', 'version': '1'}
    assert isinstance(summary['generated_at'], str)
    expected = {}
    for entry in GOLDEN_ENTRIES:
        copied = json.loads(json.dumps(entry).replace(GOLDEN_PREFIX, str(poc_root)))
        expected[copied['evaluation']['pair']['run_b']] = copied
    actual = {entry['evaluation']['pair']['run_b']: entry
              for entry in summary['entries']}
    assert actual == expected


def test_comparable_false_is_invalid(tmp_path):
    root = tmp_path / 'eval'
    write_json(root / 'run-a' / 'meta.json', meta('run-a'))
    write_json(root / 'compare' / 'x' / 'compare.json', {
        'run_a': {'run_id': 'run-a', 'dir': '/ws/eval/run-a'},
        'run_b': {'run_id': 'run-a', 'dir': '/ws/eval/run-a'},
        'stamp_axis': {
            'a': {'samples': 10, 'distinct_stamps': 1, 'span_s': 0.0},
            'b': {'samples': 10, 'distinct_stamps': 1, 'span_s': 0.0},
            'comparable': False,
        },
        'odom': None,
        'joint_states': {},
    })
    entry, = build_summary([str(root)])['entries']
    assert entry['verdict']['status'] == 'invalid'
    assert entry['verdict']['source'] == {
        'file': 'compare.json', 'field': 'stamp_axis.comparable'}
    assert entry['metrics'] == {
        'comparable': False, 'samples_compared': None,
        'final_position_deviation_m': None, 'final_yaw_deviation_rad': None,
    }


def test_comparable_true_is_unjudged(tmp_path):
    root = tmp_path / 'eval'
    write_json(root / 'run-a' / 'meta.json', meta('run-a'))
    data = compare('run-a', 'run-a', 0.01, 0.002)
    data['stamp_axis'] = {
        'a': {'samples': 10, 'distinct_stamps': 10, 'span_s': 9.0},
        'b': {'samples': 10, 'distinct_stamps': 10, 'span_s': 9.0},
        'comparable': True,
    }
    write_json(root / 'compare' / 'x' / 'compare.json', data)
    entry, = build_summary([str(root)])['entries']
    assert entry['verdict']['status'] == 'unjudged'
    assert entry['metrics']['comparable'] is True
    assert entry['metrics']['samples_compared'] == 1183


def localization_result(main_pass, label='run-loc'):
    """eval_localization の result.json の形（合成）。"""
    return {
        'unit': {'label': label, 'config': 'F1'},
        'criterion': {
            'document': 'indoor-localization-criterion-2026-12-04.md',
            'main': {'pos_p95_limit_m': 0.05, 'pos_max_limit_m': 0.10,
                     'yaw_p95_limit_deg': 3.0},
            'sub_threshold': None,
        },
        'inputs': [{'estimate_samples': 10, 'truth_samples': 10,
                    'matched_samples': 10, 'stops': 3}],
        'matched_samples': 10,
        'stops': {
            'count': 3,
            'unmatched': 0,
            'estimation_error': {
                'position': {'count': 3, 'mean': 0.03, 'rms': 0.032,
                             'max': 0.04, 'p95': 0.039},
                'yaw': {'count': 3, 'mean': 1.0, 'rms': 1.1,
                        'max': 1.5, 'p95': 1.4},
            },
        },
        'drift': {'segments': [], 'growth_m_per_m': {'max': 0.001, 'median': 0.0005},
                  'threshold': None, 'pass': None},
        'holds': [],
        'main_pass': main_pass,
        'overall_pass': None,
        'overall_status': '保留（副基準の合格線の数値が未決定のため）',
    }


def test_localization_entry(tmp_path):
    root = tmp_path / 'eval'
    write_json(root / 'run-loc' / 'meta.json', meta('run-loc'))
    write_json(root / 'run-loc' / 'localization' / 'result.json',
               localization_result(True))
    entry, = build_summary([str(root)])['entries']
    assert entry['run']['run_id'] == 'run-loc'
    assert entry['evaluation'] == {
        'kind': 'localization',
        'tool': {'name': 'eval_localization.py', 'repo': 'robots-unity-sim'},
    }
    assert entry['verdict']['status'] == 'pass'
    assert entry['verdict']['scope'] == 'main'
    assert entry['verdict']['source'] == {'file': 'result.json', 'field': 'main_pass'}
    assert entry['verdict']['criterion_ref'] == {
        'document': 'indoor-localization-criterion-2026-12-04.md',
        'embedded_values': {
            'main': {'pos_p95_limit_m': 0.05, 'pos_max_limit_m': 0.10,
                     'yaw_p95_limit_deg': 3.0},
            'sub_threshold': None,
        },
    }
    assert entry['verdict']['reasons'] == ['保留（副基準の合格線の数値が未決定のため）']
    assert entry['metrics'] == {
        'stops_count': 3,
        'position_error_p95_m': 0.039,
        'position_error_max_m': 0.04,
        'yaw_error_p95_deg': 1.4,
        'drift_growth_max_m_per_m': 0.001,
    }
    assert entry['artifacts'] == [
        str(root / 'run-loc' / 'localization' / 'result.json')]


def test_localization_fail_and_unassociated(tmp_path, capsys):
    root = tmp_path / 'eval'
    write_json(root / 'run-loc' / 'meta.json', meta('run-loc'))
    write_json(root / 'run-loc' / 'result.json', localization_result(False))
    # run に対応づけられない結果（unit.label がどの run_id とも一致しない）
    write_json(root / 'loose' / 'result.json',
               localization_result(True, label='unknown-unit'))
    # eval_localization でない result.json は対象にしない
    write_json(root / 'other' / 'result.json', {'foo': 1})
    entries = build_summary([str(root)])['entries']
    entry, = entries
    assert entry['verdict']['status'] == 'fail'
    assert '対応づける run がない' in capsys.readouterr().err


def test_localization_associated_by_unit_label(tmp_path):
    root = tmp_path / 'eval'
    write_json(root / 'run-loc' / 'meta.json', meta('run-loc'))
    # run ディレクトリの外にある結果は、unit.label と run_id の一致で対応づける
    write_json(root / 'results' / 'result.json', localization_result(True))
    entry, = build_summary([str(root)])['entries']
    assert entry['run']['run_id'] == 'run-loc'
    assert entry['evaluation']['kind'] == 'localization'


def test_cli_output(tmp_path, poc_root):
    output = tmp_path / 'summary.json'
    assert main([str(poc_root), '--out', str(output)]) == 0
    data = json.loads(output.read_text(encoding='utf-8'))
    assert data['format'] == 'result-summary'
    assert len(data['entries']) == 2
    assert output.read_bytes().endswith(b'\n')


def test_cli_missing_root(tmp_path):
    with pytest.raises(SystemExit) as exc:
        main([str(tmp_path / 'missing')])
    assert exc.value.code == 2
