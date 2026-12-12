"""合成した eval_vla 出力で再現確認の判定を検証する。"""

import copy
import json

from so101_rl_env.repro_check import compare_outputs, main


def _result(index, **over):
    row = {
        'index': index, 'color': 'red', 'zone_color': 'blue',
        'block_pos': [0.2, 0.01 * index, 0.02], 'success': True,
        'failure_stage': None, 'steps': 100 + index,
        'final_object_pos': [0.1, 0.2, 0.03],
        'trace': {'dist': [0.3, 0.1], 'dist_xy': [0.2, 0.1],
                  'dz': [0.1, 0.0], 'grip': [0.0, 1.0]},
    }
    row.update(over)
    return row


def _output(seed=0, n=3):
    return {
        'summary': {'provenance': {
            'tasks_sha256': 'abc', 'checkpoint': '/ckpt',
            'observation_mode': {'inference_seed': seed}}},
        'results': [_result(i) for i in range(n)],
    }


def test_identical_ok():
    verdict = compare_outputs(_output(), _output())
    assert verdict['ok'] and verdict['reasons'] == [] and verdict['mismatches'] == []
    assert verdict['n_tasks'] == 3 and verdict['seeds'] == (0, 0)


def test_steps_differ():
    second = _output()
    second['results'][1]['steps'] = 999
    verdict = compare_outputs(_output(), second)
    assert not verdict['ok']
    assert verdict['mismatches'] == [
        {'index': 1, 'field': 'steps', 'first': 101, 'second': 999}]


def test_failure_stage_and_success_differ():
    second = _output()
    second['results'][0].update(success=False, failure_stage='grasp')
    fields = {m['field'] for m in compare_outputs(_output(), second)['mismatches']}
    assert fields == {'success', 'failure_stage'}


def test_task_identity_differs():
    second = _output()
    second['results'][2]['block_pos'] = [0.0, 0.0, 0.0]
    del second['results'][0]['zone_color']
    second['results'][0]['color'] = 'blue'
    fields = {(m['index'], m['field']) for m in compare_outputs(_output(), second)['mismatches']}
    assert (2, 'block_pos') in fields and (0, 'color') in fields


def test_missing_zone_color_defaults_to_color():
    first, second = _output(), _output()
    for output in (first, second):
        del output['results'][0]['zone_color']
    second['results'][0]['zone_color'] = 'red'
    assert compare_outputs(first, second)['ok']


def test_seed_unrecorded_and_mismatch():
    verdict = compare_outputs(_output(seed=None), _output(seed=None))
    assert not verdict['ok'] and 'seed_unrecorded' in verdict['reasons']
    verdict = compare_outputs(_output(seed=0), _output(seed=None))
    assert 'seed_unrecorded' in verdict['reasons']
    verdict = compare_outputs(_output(seed=0), _output(seed=1))
    assert not verdict['ok'] and verdict['reasons'] == ['seed_mismatch']


def test_tasks_and_checkpoint_differ():
    second = _output()
    second['summary']['provenance']['tasks_sha256'] = 'zzz'
    assert 'tasks_mismatch' in compare_outputs(_output(), second)['reasons']
    second = _output()
    second['summary']['provenance']['checkpoint'] = '/other'
    verdict = compare_outputs(_output(), second)
    assert not verdict['ok'] and 'checkpoint_mismatch' in verdict['reasons']


def test_count_differs():
    verdict = compare_outputs(_output(n=3), _output(n=2))
    assert not verdict['ok'] and 'task_set_mismatch' in verdict['reasons']


def test_same_count_different_indices():
    second = _output()
    second['results'][2]['index'] = 7
    assert 'task_set_mismatch' in compare_outputs(_output(), second)['reasons']


def test_final_pos_and_trace_only_strict():
    second = _output()
    second['results'][0]['final_object_pos'] = [0.5, 0.5, 0.5]
    assert compare_outputs(_output(), second)['ok']
    strict = compare_outputs(_output(), second, strict=True)
    assert not strict['ok'] and strict['mismatches'][0]['field'] == 'final_object_pos'
    third = copy.deepcopy(_output())
    third['results'][1]['trace']['grip'] = [0.0, 0.5]
    assert compare_outputs(_output(), third)['ok']
    strict = compare_outputs(_output(), third, strict=True)
    assert [m['field'] for m in strict['mismatches']] == ['trace.grip']


def test_main_exit_codes(tmp_path, capsys):
    a, b, c = (tmp_path / n for n in ('a.json', 'b.json', 'c.json'))
    a.write_text(json.dumps(_output()))
    b.write_text(json.dumps(_output()))
    changed = _output()
    changed['results'][0]['steps'] = 1
    c.write_text(json.dumps(changed))
    assert main([str(a), str(b)]) == 0
    assert '一致' in capsys.readouterr().out
    assert main([str(a), str(c)]) == 1
    assert 'steps' in capsys.readouterr().out
