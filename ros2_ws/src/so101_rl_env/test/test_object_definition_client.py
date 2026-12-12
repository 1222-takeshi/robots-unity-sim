"""object_definition_client の単体テスト（実 compat CLI および異常系モック）。"""

import json
from pathlib import Path
import shutil
import subprocess

import numpy as np
import pytest

from so101_rl_env import object_definition_client as client
from so101_rl_env.object_definition_client import (
    DEFAULT_SURFACE_ID,
    REPO_ENV_VAR,
    RESOLVED_OBJECT_KEY,
    ObjectDefinitionError,
    load_generation_context,
    load_render_context,
    load_resolved_tasks,
    resolve_generated_tasks,
)
from so101_rl_env.pickplace import COLORS, tasks_to_jsonable
from so101_rl_env.task_registry import load_registry, register_task_set


LEGACY_HASH = '576b66a6df9caa1fdbb7ce7cda04ece97cab59c9069383ff0e30a46863c9a7c4'
EXPLICIT_REF = {
    'type_id': 'block_cube_40',
    'schema_version': 1,
    'definition_version': 1,
}
EXPECTED_PROVENANCE_OBJ = {
    **EXPLICIT_REF,
    'normalized_text_sha256': LEGACY_HASH,
    'repository': '1222-takeshi/robots-unity-sim-public',
    'index_path': 'object_definitions/index.yaml',
}


def _repo_root() -> Path:
    root = Path(__file__).resolve().parents[4]
    if (root / 'object_definitions' / 'index.yaml').is_file():
        return root
    tools_link = root / 'tools'
    if tools_link.exists():
        candidate = tools_link.resolve().parent
        if (candidate / 'object_definitions' / 'index.yaml').is_file():
            return candidate
    return root


REPO_ROOT = _repo_root()


@pytest.fixture(autouse=True)
def _set_repo_env(monkeypatch):
    monkeypatch.setenv(REPO_ENV_VAR, str(REPO_ROOT))


def _write_tasks(path: Path, rows: list[dict]) -> Path:
    path.write_text(json.dumps({'tasks': rows}, ensure_ascii=False), encoding='utf-8')
    return path


def _row(color='red', pos=(0.1, 0.2, 0.02), **extra) -> dict:
    return {'color': color, 'block_pos': list(pos), **extra}


def _head_commit(repo_root: Path) -> str:
    return subprocess.check_output(
        ['git', '-c', f'safe.directory={repo_root}', '-C', str(repo_root), 'rev-parse', 'HEAD'],
        text=True,
    ).strip()


def _cli_payload(heights=None, colors=None, task_rows=None) -> dict:
    payload = {
        'legacy_reference': dict(EXPECTED_PROVENANCE_OBJ),
        'provenance': {'object_definition': dict(EXPECTED_PROVENANCE_OBJ)},
        'current_path_values': {
            'dimensions_m': [0.04, 0.04, 0.04],
            'render_box_half_extents_m': [0.02, 0.02, 0.02],
            'rest_center_height_m': heights if heights is not None else {'reference_desk': 0.02},
            'colors': colors if colors is not None else {c: [0.5, 0.5, 0.5] for c in COLORS},
            'center_to_render_origin': {
                'translation_m': [0.0, 0.0, 0.0],
                'rotation_xyzw': [0.0, 0.0, 0.0, 1.0],
                'render_scale': 1.0,
            },
        },
    }
    if task_rows is not None:
        payload['task_rows'] = task_rows
    return payload


def test_legacy_rows_resolved_with_real_cli(tmp_path, monkeypatch):
    rows = [
        _row('red', [0.1, 0.2, 0.02]),
        _row('blue', [-0.05, 0.15, 0.02], zone_color='yellow', template_id='tpl_a'),
    ]
    path = _write_tasks(tmp_path / 'legacy.json', rows)

    cli_calls = []
    real_run = subprocess.run

    def spy_run(cmd, *args, **kwargs):
        if len(cmd) >= 2 and str(cmd[1]).endswith('object_definition_compat.py'):
            cli_calls.append(list(cmd))
        return real_run(cmd, *args, **kwargs)

    monkeypatch.setattr(client.subprocess, 'run', spy_run)
    tasks, provenance = load_resolved_tasks(task_path=path)

    assert len(cli_calls) == 2
    assert '--tasks' in cli_calls[0]
    assert '--tasks' not in cli_calls[1]
    tmp_tasks_arg = Path(cli_calls[0][cli_calls[0].index('--tasks') + 1])
    assert not tmp_tasks_arg.exists()

    assert provenance == {
        'object_definition': EXPECTED_PROVENANCE_OBJ,
        'object_definition_repo_commit': _head_commit(REPO_ROOT),
    }
    assert len(tasks) == 2
    assert [t['color'] for t in tasks] == ['red', 'blue']
    assert tasks[1]['zone_color'] == 'yellow'
    assert tasks[1]['template_id'] == 'tpl_a'
    assert tasks[0][RESOLVED_OBJECT_KEY] == {
        'start_center_m': [0.1, 0.2, 0.02],
        'start_rest_center_height_m': 0.02,
        'release_rest_center_height_m': 0.02,
        'zone_center_m': None,
        'start_surface_id': DEFAULT_SURFACE_ID,
        'release_surface_id': DEFAULT_SURFACE_ID,
    }
    assert np.allclose(tasks[0]['block_pos'], [0.1, 0.2, 0.02])

    serialized = tasks_to_jsonable(tasks)
    assert all(RESOLVED_OBJECT_KEY not in row for row in serialized)
    assert serialized == rows


@pytest.mark.parametrize('extra', [
    EXPLICIT_REF,
    {**EXPLICIT_REF, 'normalized_text_sha256': LEGACY_HASH},
    {**EXPLICIT_REF, 'normalized_text_sha256': LEGACY_HASH.upper()},
])
def test_explicit_reference_matching_legacy_succeeds(tmp_path, extra):
    path = _write_tasks(tmp_path / 'explicit.json', [
        _row('green', [0.12, -0.08, 0.02], **extra),
        _row('yellow', [0.05, 0.05, 0.02]),
    ])
    tasks, provenance = load_resolved_tasks(task_path=path)
    assert len(tasks) == 2
    assert [t['color'] for t in tasks] == ['green', 'yellow']
    assert tasks[0][RESOLVED_OBJECT_KEY]['start_rest_center_height_m'] == 0.02
    assert tasks[0][RESOLVED_OBJECT_KEY]['release_rest_center_height_m'] == 0.02
    assert provenance['object_definition'] == EXPECTED_PROVENANCE_OBJ


def test_hash_mismatch_fails_with_real_cli(tmp_path):
    path = _write_tasks(tmp_path / 'bad_hash.json', [
        _row('red', [0.1, 0.2, 0.02], **EXPLICIT_REF, normalized_text_sha256='0' * 64),
    ])
    with pytest.raises(ObjectDefinitionError) as exc_info:
        load_resolved_tasks(task_path=path)
    message = str(exc_info.value)
    assert str(path) in message
    assert 'exit_code=' in message


@pytest.mark.parametrize('bad_ref', [
    {'type_id': 'block_cube_40'},
    {'schema_version': 1},
    {'definition_version': 1},
    {'type_id': 'block_cube_40', 'schema_version': 1},
    {'normalized_text_sha256': LEGACY_HASH},
    {'normalized_text_sha256': '0' * 64},
])
def test_partial_or_hash_only_reference_fails(tmp_path, bad_ref):
    path = _write_tasks(tmp_path / 'partial.json', [_row('red', [0.1, 0.2, 0.02], **bad_ref)])
    with pytest.raises(ObjectDefinitionError) as exc_info:
        load_resolved_tasks(task_path=path)
    assert 'exit_code=' in str(exc_info.value)


def test_different_explicit_type_id_fails_via_real_cli_and_client_check(tmp_path, monkeypatch):
    bad_row = _row('red', [0.1, 0.2, 0.02], type_id='block_cube_50',
                   schema_version=1, definition_version=1)
    path = _write_tasks(tmp_path / 'other_type.json', [bad_row])
    with pytest.raises(ObjectDefinitionError):
        load_resolved_tasks(task_path=path)

    # CLI が別型式を受理する構成であっても互換参照との不一致で失敗することを確認する。
    responses = iter([
        _cli_payload(task_rows={'total': 1, 'legacy': 0, 'explicit': 1}),
        _cli_payload(),
    ])
    monkeypatch.setattr(client, '_run_compat_cli', lambda *a, **kw: next(responses))
    with pytest.raises(ObjectDefinitionError, match='行 0.*互換参照と異なる'):
        load_resolved_tasks(task_path=path)


@pytest.mark.parametrize('side', ['start', 'release'])
def test_unknown_surface_id_fails(tmp_path, side):
    path = _write_tasks(tmp_path / f'unknown_{side}.json', [
        _row('red', [0.1, 0.2, 0.02], **{f'{side}_surface_id': 'unknown_table'}),
    ])
    with pytest.raises(ObjectDefinitionError) as exc_info:
        load_resolved_tasks(task_path=path)
    message = str(exc_info.value)
    assert '行 0' in message
    assert side in message


def test_one_sided_surface_omission_defaults_only_missing_side(tmp_path, monkeypatch):
    # 実 CLI: 解放側だけ指定した場合、欠けた開始側が reference_desk になる。
    path_real = _write_tasks(tmp_path / 'one_side_real.json', [
        _row('red', [0.1, 0.2, 0.02],
             release_surface_id='reference_desk',
             release_rest_center_height_m=0.02,
             zone_center_m=[0.17, -0.19, 0.02]),
    ])
    tasks_real, _ = load_resolved_tasks(task_path=path_real)
    assert tasks_real[0][RESOLVED_OBJECT_KEY] == {
        'start_center_m': [0.1, 0.2, 0.02],
        'start_rest_center_height_m': 0.02,
        'release_rest_center_height_m': 0.02,
        'zone_center_m': [0.17, -0.19, 0.02],
        'start_surface_id': 'reference_desk',
        'release_surface_id': 'reference_desk',
    }

    # 複数支持面の対応表: 解放側だけ別面を指定すると、開始側のみ reference_desk が補われる。
    path_multi = _write_tasks(tmp_path / 'one_side_multi.json', [
        _row('blue', [0.1, 0.2, 0.02],
             release_surface_id='vehicle_deck',
             release_rest_center_height_m=0.05,
             zone_center_m=[0.2, 0.1, 0.05]),
    ])
    heights = {'reference_desk': 0.02, 'vehicle_deck': 0.05}
    responses = iter([
        _cli_payload(heights=heights, task_rows={'total': 1, 'legacy': 1, 'explicit': 0}),
        _cli_payload(heights=heights),
    ])
    monkeypatch.setattr(client, '_run_compat_cli', lambda *a, **kw: next(responses))
    tasks_multi, _ = load_resolved_tasks(task_path=path_multi)
    assert tasks_multi[0][RESOLVED_OBJECT_KEY] == {
        'start_center_m': [0.1, 0.2, 0.02],
        'start_rest_center_height_m': 0.02,
        'release_rest_center_height_m': 0.05,
        'zone_center_m': [0.2, 0.1, 0.05],
        'start_surface_id': 'reference_desk',
        'release_surface_id': 'vehicle_deck',
    }



def test_one_sided_surface_omission_defaults_only_missing_release_side(
        tmp_path, monkeypatch):
    # 実 CLI: 開始側だけ指定した場合、欠けた解放側が reference_desk になる。
    path_real = _write_tasks(tmp_path / 'one_side_release_real.json', [
        _row('red', [0.1, 0.2, 0.02],
             start_surface_id='reference_desk',
             start_rest_center_height_m=0.02,
             zone_center_m=[0.17, -0.19, 0.02]),
    ])
    tasks_real, _ = load_resolved_tasks(task_path=path_real)
    assert tasks_real[0][RESOLVED_OBJECT_KEY] == {
        'start_center_m': [0.1, 0.2, 0.02],
        'start_rest_center_height_m': 0.02,
        'release_rest_center_height_m': 0.02,
        'zone_center_m': [0.17, -0.19, 0.02],
        'start_surface_id': 'reference_desk',
        'release_surface_id': 'reference_desk',
    }

    # 複数支持面の対応表: 開始側だけ別面を指定すると、解放側のみ
    # reference_desk が補われる。
    path_multi = _write_tasks(tmp_path / 'one_side_release_multi.json', [
        _row('blue', [0.1, 0.2, 0.05],
             start_surface_id='vehicle_deck',
             start_rest_center_height_m=0.05,
             zone_center_m=[0.2, 0.1, 0.02]),
    ])
    heights = {'reference_desk': 0.02, 'vehicle_deck': 0.05}
    responses = iter([
        _cli_payload(heights=heights, task_rows={'total': 1, 'legacy': 1, 'explicit': 0}),
        _cli_payload(heights=heights),
    ])
    monkeypatch.setattr(client, '_run_compat_cli', lambda *a, **kw: next(responses))
    tasks_multi, _ = load_resolved_tasks(task_path=path_multi)
    assert tasks_multi[0][RESOLVED_OBJECT_KEY] == {
        'start_center_m': [0.1, 0.2, 0.05],
        'start_rest_center_height_m': 0.05,
        'release_rest_center_height_m': 0.02,
        'zone_center_m': [0.2, 0.1, 0.02],
        'start_surface_id': 'vehicle_deck',
        'release_surface_id': 'reference_desk',
    }

@pytest.mark.parametrize(('extra', 'expected_side'), [
    ({'start_rest_center_height_m': 0.025}, 'start'),
    ({'release_rest_center_height_m': 0.020001}, 'release'),
    ({'block_pos': [0.1, 0.2, 0.03]}, 'start'),
    ({'zone_center_m': [0.17, -0.19, 0.03]}, 'release'),
])
def test_row_fixed_height_mismatch_fails(tmp_path, extra, expected_side):
    row = _row('red', [0.1, 0.2, 0.02])
    row.update(extra)
    path = _write_tasks(tmp_path / 'height_mismatch.json', [row])
    with pytest.raises(ObjectDefinitionError) as exc_info:
        load_resolved_tasks(task_path=path)
    message = str(exc_info.value)
    assert '行 0' in message
    assert expected_side in message


@pytest.mark.parametrize(('extra', 'expected'), [
    ({'block_pos': [10**400, 0.2, 0.02]}, r'行 0 \(start\): block_pos は有限数'),
    ({'zone_center_m': [0.17, -10**400, 0.02]}, r'行 0 \(release\): zone_center_m は有限数'),
    ({'start_rest_center_height_m': 10**400},
     r'行 0 \(start\): start_rest_center_height_m は有限数'),
])
def test_row_huge_integer_fails_at_boundary(tmp_path, extra, expected):
    row = _row('red', [0.1, 0.2, 0.02])
    row.update(extra)
    path = _write_tasks(tmp_path / 'huge_integer.json', [row])
    with pytest.raises(ObjectDefinitionError, match=expected):
        load_resolved_tasks(task_path=path)


def test_registry_entry_modes_and_object_definition_check(tmp_path):
    raw_rows = [
        _row('red', [0.1, 0.2, 0.02], **EXPLICIT_REF, zone_center_m=[0.17, -0.19, 0.02]),
        _row('yellow', [0.05, -0.1, 0.02]),
    ]
    path = _write_tasks(tmp_path / 'registered.json', raw_rows)
    registry = load_registry(tmp_path / 'registry.json')
    entry = register_task_set(registry, 'eval_set', path, 42, ['評価'], 'ref-1')
    entry_with_obj = {**entry, 'object_definition': dict(EXPECTED_PROVENANCE_OBJ)}

    # ファイル + 台帳: 台帳照合を通し、原本ファイルの生行（zone_center_m 等）を保持する。
    tasks_both, prov_both = load_resolved_tasks(task_path=path, registry_entry=entry_with_obj)
    assert tasks_both[0][RESOLVED_OBJECT_KEY]['zone_center_m'] == [0.17, -0.19, 0.02]
    assert prov_both['object_definition'] == EXPECTED_PROVENANCE_OBJ

    # 台帳のみ: entry["rows"] を使う。
    tasks_only, _ = load_resolved_tasks(registry_entry=entry_with_obj)
    assert [t['color'] for t in tasks_only] == ['red', 'yellow']
    assert tasks_only[0][RESOLVED_OBJECT_KEY]['zone_center_m'] is None

    # 台帳の object_definition 不一致で失敗する。
    bad_entry = {**entry, 'object_definition': {**EXPECTED_PROVENANCE_OBJ, 'definition_version': 2}}
    with pytest.raises(ObjectDefinitionError, match='object_definition'):
        load_resolved_tasks(registry_entry=bad_entry)

    # 原本ファイル改ざんで台帳照合失敗。
    _write_tasks(path, [_row('blue', [0.1, 0.2, 0.02])])
    with pytest.raises(ObjectDefinitionError, match='台帳照合'):
        load_resolved_tasks(task_path=path, registry_entry=entry)

    # 両方未指定で失敗。
    with pytest.raises(ObjectDefinitionError):
        load_resolved_tasks()


def test_registry_verification_and_cli_use_same_snapshot(tmp_path, monkeypatch):
    rows = [_row(**EXPLICIT_REF, normalized_text_sha256=LEGACY_HASH), _row('yellow')]
    path = _write_tasks(tmp_path / 'registered.json', rows)
    registry = load_registry(tmp_path / 'registry.json')
    entry = register_task_set(registry, 'eval_set', path, 42, ['評価'], 'ref-1')
    replacement = _write_tasks(tmp_path / 'replacement.json', [_row('green'), _row('blue')])

    verify = client._verify_task_bytes

    def verify_then_replace(raw, entry):
        result = verify(raw, entry)
        assert result['ok']
        replacement.replace(path)
        return result

    cli_rows = []

    def run_cli(repo_root, source, tasks_json_path=None):
        if tasks_json_path is None:
            return _cli_payload()
        submitted = json.loads(tasks_json_path.read_text(encoding='utf-8'))['tasks']
        cli_rows.append(submitted)
        explicit = sum('type_id' in row for row in submitted)
        return _cli_payload(task_rows={
            'total': len(submitted), 'legacy': len(submitted) - explicit, 'explicit': explicit,
        })

    monkeypatch.setattr(client, '_discover_repo_root', lambda source: tmp_path)
    monkeypatch.setattr(client, '_read_repo_commit', lambda *a: 'a' * 40)
    monkeypatch.setattr(client, '_run_compat_cli', run_cli)
    with monkeypatch.context() as patch:
        patch.setattr(client, '_verify_task_bytes', verify_then_replace)
        tasks, _ = load_resolved_tasks(task_path=path, registry_entry=entry)

    assert cli_rows == [rows]
    assert [task['color'] for task in tasks] == ['red', 'yellow']
    assert not replacement.exists()

    # 差し替え後に読み取りを始めると、照合で停止する。
    with pytest.raises(ObjectDefinitionError, match="台帳照合が不一致です.*set_mismatch"):
        load_resolved_tasks(task_path=path, registry_entry=entry)
    assert cli_rows == [rows]


def test_generation_context_and_resolve_generated_tasks_single_value_fetch(monkeypatch):
    cli_calls = []
    real_run = subprocess.run

    def spy_run(cmd, *args, **kwargs):
        if len(cmd) >= 2 and str(cmd[1]).endswith('object_definition_compat.py'):
            cli_calls.append(list(cmd))
        return real_run(cmd, *args, **kwargs)

    monkeypatch.setattr(client.subprocess, 'run', spy_run)
    ctx = load_generation_context()
    assert len(cli_calls) == 1
    assert '--tasks' not in cli_calls[0]
    assert ctx.start_rest_center_height_m == 0.02
    assert ctx.rest_center_height_m == {'reference_desk': 0.02}
    assert ctx.provenance['object_definition'] == EXPECTED_PROVENANCE_OBJ

    rows_a = [_row('red', [0.1, 0.1, 0.02]), _row('green', [0.2, 0.0, 0.02])]
    rows_b = [_row('blue', [0.0, 0.2, 0.02], **EXPLICIT_REF)]
    tasks_a = resolve_generated_tasks(rows_a, ctx)
    tasks_b = resolve_generated_tasks(rows_b, ctx)

    assert len(cli_calls) == 3
    assert '--tasks' in cli_calls[1]
    assert '--tasks' in cli_calls[2]
    assert [t['color'] for t in tasks_a] == ['red', 'green']
    assert tasks_b[0][RESOLVED_OBJECT_KEY]['start_surface_id'] == 'reference_desk'
    assert all(RESOLVED_OBJECT_KEY not in r for r in tasks_to_jsonable(tasks_a))


def test_repo_discovery_without_env_and_dirty_repo_rejection(tmp_path, monkeypatch):
    # 環境変数未指定・別作業ディレクトリでも __file__ 祖先から探索できる。
    monkeypatch.delenv(REPO_ENV_VAR, raising=False)
    monkeypatch.chdir(tmp_path)
    path = _write_tasks(tmp_path / 'tasks.json', [_row('red', [0.1, 0.2, 0.02])])
    if any((p / '.git').exists() and (p / 'object_definitions' / 'index.yaml').is_file()
           for p in Path(client.__file__).resolve().parents):
        tasks, _ = load_resolved_tasks(task_path=path)
        assert len(tasks) == 1

    # 未コミット差分がある複製ルートは拒否する。
    fake_repo = tmp_path / 'repo'
    shutil.copytree(REPO_ROOT / 'object_definitions', fake_repo / 'object_definitions')
    tools_dir = fake_repo / 'tools' / 'sim2real'
    tools_dir.mkdir(parents=True)
    for name in (
        'object_definition_compat.py',
        'object_definitions.py',
        'normalize_object_definition.py',
    ):
        shutil.copy2(REPO_ROOT / 'tools' / 'sim2real' / name, tools_dir / name)
    subprocess.run(['git', 'init'], cwd=fake_repo, check=True, capture_output=True)
    subprocess.run(['git', 'config', 'user.email', 'test@example.com'], cwd=fake_repo, check=True)
    subprocess.run(['git', 'config', 'user.name', 'Test'], cwd=fake_repo, check=True)
    subprocess.run(['git', 'add', '.'], cwd=fake_repo, check=True)
    subprocess.run(['git', 'commit', '-m', 'init'], cwd=fake_repo, check=True, capture_output=True)

    monkeypatch.setenv(REPO_ENV_VAR, str(fake_repo))
    tasks_clean, prov_clean = load_resolved_tasks(task_path=path)
    assert len(tasks_clean) == 1
    assert prov_clean['object_definition_repo_commit'] == _head_commit(fake_repo)

    (fake_repo / 'object_definitions' / 'block_cube_40.yaml').write_text('# dirty\n', encoding='utf-8')
    with pytest.raises(ObjectDefinitionError, match='未コミット差分'):
        load_resolved_tasks(task_path=path)


def test_process_and_response_anomalies_mocked(tmp_path, monkeypatch):
    path = _write_tasks(tmp_path / 'tasks.json', [_row('red', [0.1, 0.2, 0.02])])

    # 存在しない複製ルート
    monkeypatch.setenv(REPO_ENV_VAR, str(tmp_path / 'no_such_repo'))
    with pytest.raises(ObjectDefinitionError, match='複製ルート'):
        load_resolved_tasks(task_path=path)
    monkeypatch.setenv(REPO_ENV_VAR, str(REPO_ROOT))

    # CLI 起動不能
    commit = _head_commit(REPO_ROOT)
    monkeypatch.setattr(client, '_read_repo_commit', lambda *a: commit)

    def raise_oserror(cmd, *args, **kwargs):
        raise FileNotFoundError('missing python')

    monkeypatch.setattr(client.subprocess, 'run', raise_oserror)
    with pytest.raises(ObjectDefinitionError, match='起動できません'):
        load_resolved_tasks(task_path=path)

    # タイムアウト
    def raise_timeout(cmd, *args, **kwargs):
        raise subprocess.TimeoutExpired(cmd, timeout=client.CLI_TIMEOUT_SEC)

    monkeypatch.setattr(client.subprocess, 'run', raise_timeout)
    with pytest.raises(ObjectDefinitionError, match='タイムアウト'):
        load_resolved_tasks(task_path=path)

    # 非0終了
    monkeypatch.setattr(
        client.subprocess, 'run',
        lambda cmd, *a, **kw: subprocess.CompletedProcess(cmd, 3, stdout='', stderr='boom'))
    with pytest.raises(ObjectDefinitionError, match='exit_code=3'):
        load_resolved_tasks(task_path=path)

    # 不正 JSON
    monkeypatch.setattr(
        client.subprocess, 'run',
        lambda cmd, *a, **kw: subprocess.CompletedProcess(cmd, 0, stdout='{broken', stderr=''))
    with pytest.raises(ObjectDefinitionError, match='不正な JSON'):
        load_resolved_tasks(task_path=path)

    # task_rows 件数不一致
    monkeypatch.setattr(
        client, '_run_compat_cli',
        lambda *a, **kw: _cli_payload(task_rows={'total': 2, 'legacy': 2, 'explicit': 0}))
    with pytest.raises(ObjectDefinitionError, match='件数が不一致'):
        load_resolved_tasks(task_path=path)

    # 色名集合不一致
    bad_colors = iter([
        _cli_payload(task_rows={'total': 1, 'legacy': 1, 'explicit': 0}),
        _cli_payload(colors={'red': [1, 0, 0], 'green': [0, 1, 0], 'blue': [0, 0, 1]}),
    ])
    monkeypatch.setattr(client, '_run_compat_cli', lambda *a, **kw: next(bad_colors))
    with pytest.raises(ObjectDefinitionError, match='色名集合'):
        load_resolved_tasks(task_path=path)


def test_render_context_from_real_cli():
    ctx = load_render_context()
    assert ctx.colors == {
        'red': (0.91, 0.12, 0.10),
        'green': (0.15, 0.73, 0.21),
        'blue': (0.08, 0.39, 0.98),
        'yellow': (0.97, 0.78, 0.12),
    }
    assert list(ctx.colors) == list(COLORS)
    assert ctx.render_box_half_extents_m == (0.02, 0.02, 0.02)
    assert ctx.center_to_render_origin == {
        'translation_m': [0.0, 0.0, 0.0],
        'rotation_xyzw': [0.0, 0.0, 0.0, 1.0],
        'render_scale': 1.0,
    }
    assert ctx.rest_center_height_m == {'reference_desk': 0.02}
    assert ctx.provenance['object_definition'] == EXPECTED_PROVENANCE_OBJ
    assert ctx.provenance['object_definition_repo_commit'] == _head_commit(REPO_ROOT)


@pytest.mark.parametrize('mutate', [
    lambda v: v['colors'].__setitem__('red', [1.1, 0.0, 0.0]),
    lambda v: v.__setitem__('render_box_half_extents_m', [0.02, 0.0, 0.02]),
    lambda v: v.__setitem__('render_box_half_extents_m', [0.02, 0.02]),
    lambda v: v['center_to_render_origin'].__setitem__('translation_m', [0.0, 0.0]),
    lambda v: v['center_to_render_origin'].__setitem__(
        'rotation_xyzw', [0.0, 0.0, 0.0, 2.0]),
    lambda v: v['center_to_render_origin'].__setitem__('render_scale', 0.0),
    lambda v: v.pop('center_to_render_origin'),
    lambda v: v['rest_center_height_m'].__setitem__('reference_desk', 10**400),
    lambda v: v['center_to_render_origin'].__setitem__('render_scale', 10**400),
])
def test_render_context_rejects_invalid_values(monkeypatch, mutate):
    payload = _cli_payload()
    mutate(payload['current_path_values'])
    monkeypatch.setattr(client, '_run_compat_cli', lambda *a, **kw: payload)
    with pytest.raises(ObjectDefinitionError, match='render_context'):
        load_render_context()
