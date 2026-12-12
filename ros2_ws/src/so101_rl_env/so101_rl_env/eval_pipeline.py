"""評価パイプラインの計画検証、実行状態の記録、再開を扱う。"""

import argparse
from contextlib import contextmanager, redirect_stderr, redirect_stdout
from copy import deepcopy
from datetime import datetime, timezone
import fcntl
from graphlib import CycleError, TopologicalSorter
import hashlib
import json
import math
import os
from pathlib import Path
import shlex
import subprocess
import sys
import unicodedata
from zoneinfo import ZoneInfo

from . import (
    detached_run,
    failure_analysis,
    object_definition_client,
    repro_check,
    run_manifest,
    safety_check,
)
from .object_definition_client import (
    ObjectDefinitionError,
    load_generation_context,
    load_resolved_tasks,
    resolve_generated_tasks,
)
from .task_registry import file_sha256, load_registry


STATE_FILE = 'pipeline_state.json'
STATUS_LOG = 'pipeline_status.log'
LOCK_FILE = '.pipeline.lock'


EVAL_KINDS = {'formal_eval', 'record_eval'}
REPRO_RUNS = ('repro1', 'repro2')
REPRO_REPORTS = ('repro_check.txt', 'repro_check_strict.txt')
ROOT_ARTIFACTS = {
    'safety_check': ('safety_record.json', 'ANOMALY.txt'),
    'analysis': ('analysis.json', 'failure_analysis_draft.md'),
}
# 出力先直下は段の生成物だけの場所ではない。状態・ログ・ロックと、出力先内に
# 置かれた入力（登録・台帳・フロア定義）も名前を占める。分析が固定名で読む
# 対照・英語参考・再現の名前は参考側のもので、正式評価には使わせない。
# 値や出力先そのものはここで決めず、既存の読み取り契約との取り違えだけを止める。
_PIPELINE_ROOT_FILES = (
    STATE_FILE, STATUS_LOG, LOCK_FILE,
    detached_run.RUN_RECORD, detached_run.RUN_LOG, detached_run.LAUNCH_LOCK)
_REFERENCE_OUTPUT_NAMES = {'contrast', 'english_ref', *REPRO_RUNS}
STAGE_KINDS = EVAL_KINDS | {
    'train_complete', 'repro', 'safety_check', 'derive_tasks', 'analysis',
}
# 版 2: 条件に gate_discard_chunk / image_size / device を既定なしの明示必須で
# 追加した。正式登録の条件（eval_vla 版 2）と同じ項目を計画にも独立に記入し、
# 評価コマンドへ明示して渡すことで（破棄は真のときだけフラグ）、
# CLI 既定値への暗黙の依存をなくす。
# 値そのものはここで決めない。版 1 の計画はこの 3 条件を持たないため受け付けない。
PLAN_SCHEMA_VERSION = 2
CONDITIONS = {
    'action_mode': str, 'language': str, 'template': str, 'seed': int,
    'close_gate_radius': (int, float, type(None)),
    'gate_discard_chunk': bool, 'image_size': int, 'device': str,
}


def _fields(data, fields, label):
    if not isinstance(data, dict):
        raise ValueError(f'{label} must be an object')
    for key, types in fields.items():
        _field(data, key, types, label)


def _field(data, key, types, label):
    if not isinstance(data, dict):
        raise ValueError(f'{label} must be an object')
    if key not in data:
        raise ValueError(f'{label}.{key} is required')
    value = data[key]
    allowed = types if isinstance(types, tuple) else (types,)
    if type(value) not in allowed or (isinstance(value, str) and not value.strip()):
        raise ValueError(f'{label}.{key} has an invalid value')
    return value


def _component(value, label):
    if (not isinstance(value, str) or not value.strip()
            or value in {'.', '..'} or '/' in value or '\x00' in value):
        raise ValueError(f'{label} must be a single path component')


def _validate_conditions(conditions, label):
    """計画条件（override 適用後を含む）の過不足と値を、登録側と同じ基準で検証する。"""
    _fields(conditions, CONDITIONS, label)
    extra = sorted(set(conditions) - set(CONDITIONS))
    if extra:
        raise ValueError(f'{label}: unknown condition {extra}')
    for key in ('action_mode', 'language', 'template', 'device'):
        if conditions[key] != conditions[key].strip():
            raise ValueError(f'{label}.{key} has an invalid value')
    if conditions['device'].startswith('-'):
        raise ValueError(f'{label}.device has an invalid value')
    radius = conditions['close_gate_radius']
    try:
        valid_radius = radius is None or (math.isfinite(radius) and radius > 0)
    except OverflowError:
        valid_radius = False
    if not valid_radius:
        raise ValueError(f'{label}.close_gate_radius must be null or a positive number')
    if conditions['gate_discard_chunk'] and radius is None:
        raise ValueError(f'{label}.gate_discard_chunk requires close_gate_radius')
    if conditions['image_size'] <= 0:
        raise ValueError(f'{label}.image_size must be a positive integer')


def _input_path(plan, key):
    return Path(plan['output_dir']).expanduser() / Path(plan[key]['path']).expanduser()


def _root_name_key(name):
    """大文字小文字や正規化の違いだけの名前を、同じ出力先として扱う鍵を返す。"""
    return unicodedata.normalize('NFC', name).casefold()


def _claim_root_name(claimed, name, owner):
    key = _root_name_key(name)
    if key in claimed:
        raise ValueError(
            f'output name collision: {name!r} ({owner}) conflicts with {claimed[key]}')
    claimed[key] = owner


def _input_files(plan):
    """計画の入力専用ファイル（台帳・登録・フロア定義）のパスを返す。"""
    inputs = {'registry': Path(plan['registry']).expanduser()}
    inputs.update({key: _input_path(plan, key)
                   for key in ('formal_registration', 'floor_criteria') if key in plan})
    return inputs


def _claimed_root_names(plan):
    """段より先に出力先直下を占める名前（パイプライン自身と入力）を返す。"""
    claimed = {}
    for name in _PIPELINE_ROOT_FILES:
        _claim_root_name(claimed, name, 'the pipeline itself')
    output = Path(plan['output_dir']).expanduser()
    for key, path in _input_files(plan).items():
        # 出力先内のリンク名と、その解決先の双方を押さえる。リンク名だけを
        # 見ないと、評価ログがリンクをたどって入力そのものを上書きし得る。
        for root, candidate in (
                (Path(os.path.normpath(output.absolute())),
                 Path(os.path.normpath(path.absolute()))),
                (output.resolve(), path.resolve())):
            try:
                relative = candidate.relative_to(root)
            except ValueError:
                continue
            if not relative.parts:
                raise ValueError(f'{key} input is the output directory itself')
            # 入力同士が同じ直下の場所を共有するのはよいが、段には使わせない。
            owner = claimed.get(_root_name_key(relative.parts[0]))
            if owner is None or not owner.endswith(' input'):
                _claim_root_name(claimed, relative.parts[0], f'the {key} input')
    return claimed


def _validate_output_role(plan, stage):
    """分析が固定名で読む正式・参考の出力名の取り違えを、計画の入口で止める。"""
    keys = {_root_name_key(name) for name in (
        stage['id'], *_stage_outputs(plan, stage), *_stage_artifact_names(plan, stage))}
    if stage['kind'] != 'formal_eval':
        if 'formal' in keys:
            raise ValueError(
                f"{stage['id']}: the \"formal\" output is reserved for formal_eval")
        return
    swapped = sorted(key for key in keys
                     if key in _REFERENCE_OUTPUT_NAMES or key.startswith('intermediate_'))
    if swapped:
        raise ValueError(
            f"{stage['id']}: formal_eval must not use reference output names {swapped}")


def _task_path(registry, set_id):
    task_sets = registry['task_sets']
    if set_id not in task_sets:
        raise ValueError(f'unknown registry set_id {set_id!r}')
    label = f'registry.task_sets[{set_id!r}]'
    entry = task_sets[set_id]
    _fields(entry, {'source_path': str}, label)
    return Path(entry['source_path']).expanduser()


def ordered_stages(plan):
    """成功条件と終了待ちの両方を満たす段順を返す。"""
    stages = {stage['id']: stage for stage in plan['stages']}
    dependencies = {
        name: stage.get('needs', []) + stage.get('after', [])
        for name, stage in stages.items()
    }
    try:
        return [stages[name] for name in TopologicalSorter(dependencies).static_order()]
    except CycleError as exc:
        raise ValueError(f'needs/after cycle: {" -> ".join(exc.args[1])}') from exc


def _validate_stages(plan):
    stages = {}
    outputs = set()
    claimed = _claimed_root_names(plan)
    for stage in plan['stages']:
        _fields(stage, {'id': str, 'kind': str}, 'stage')
        name, kind = stage['id'], stage['kind']
        _component(name, 'stage.id')
        if name in stages:
            raise ValueError(f'duplicate stage id {name!r}')
        stages[name] = stage
        if kind not in STAGE_KINDS:
            raise ValueError(f'{name}: unknown stage kind {kind!r}')
        for key in ('override', 'foreach'):
            if key in stage and kind != 'record_eval':
                raise ValueError(f'{name}: {key} is only allowed for record_eval')
        if 'override' in stage:
            override = _field(stage, 'override', dict, name)
            for key in override:
                if key not in CONDITIONS:
                    raise ValueError(f'{name}.override: unknown condition {key!r}')
                _field(override, key, CONDITIONS[key], f'{name}.override')
            _validate_conditions({**plan['conditions'], **override}, f'{name}.conditions')
        if 'foreach' in stage and stage['foreach'] != 'intermediate':
            raise ValueError(f'{name}.foreach must be "intermediate"')

        if kind == 'derive_tasks':
            _fields(stage, {'source_set': str, 'filter': dict, 'expected_count': int}, name)
        elif kind in {'formal_eval', 'repro'}:
            _field(stage, 'task_set', str, name)
        elif kind == 'safety_check':
            _field(stage, 'target', str, name)
        elif kind == 'analysis':
            if set(_field(stage, 'layers', dict, name)) != {'L1', 'L2', 'L3'}:
                raise ValueError(f'{name}.layers: specify L1, L2 and L3')
        elif kind == 'record_eval':
            if ('task_set' in stage) == ('tasks_from' in stage):
                raise ValueError(f'{name}: specify exactly one of task_set or tasks_from')

        _validate_output_role(plan, stage)
        for output in _stage_outputs(plan, stage):
            if output in outputs:
                raise ValueError(f'duplicate stage output {output!r}')
            outputs.add(output)
        # 評価段の標準出力・標準エラーも出力先直下に書くので、生成物と同じく
        # 名前を確保する。段の出力は単一要素名だけなので包含は起きず、同一と
        # 大文字小文字違い、入力や状態ファイルの上書きはここで全て止まる。
        names = list(_stage_artifact_names(plan, stage))
        if kind in EVAL_KINDS:
            names += _eval_log_names(plan, stage)
        for output in names:
            _claim_root_name(claimed, output, f'stage {name!r}')

    for name, stage in stages.items():
        for key in ('needs', 'after'):
            if key not in stage:
                continue
            for ref in _field(stage, key, list, name):
                if not isinstance(ref, str) or ref not in stages:
                    raise ValueError(f'{name}.{key}: unknown stage id {ref!r}')
        if stage['kind'] == 'record_eval' and 'tasks_from' in stage:
            source = _field(stage, 'tasks_from', str, name)
            if source not in stages or stages[source]['kind'] != 'derive_tasks':
                raise ValueError(f'{name}.tasks_from: expected a derive_tasks stage, got {source!r}')

        if stage['kind'] == 'safety_check':
            target = stage['target']
            if target not in stages or stages[target]['kind'] != 'formal_eval':
                raise ValueError(f'{name}.target: expected a formal_eval stage, got {target!r}')
        if stage['kind'] == 'analysis' and stages.get('formal', {}).get('kind') != 'formal_eval':
            raise ValueError(f'{name}: analysis requires a formal_eval stage with id "formal"')

    ordered_stages(plan)
    _validate_required_needs(plan, stages)


def _validate_required_needs(plan, stages):
    """入力を生成する段の成功が needs で保証されることを確かめる。

    needs の成功条件は推移するので間接の依存も認める。ただし展開結果が空の段は
    実行時の依存が残らないため、経由しない。after は成功を要求しない。
    """
    for name, stage in stages.items():
        kind = stage['kind']
        if kind == 'record_eval' and 'tasks_from' in stage and _stage_outputs(plan, stage):
            label, source, source_kind = f'{name}.tasks_from', stage['tasks_from'], 'derive_tasks'
        elif kind == 'safety_check':
            label, source, source_kind = f'{name}.target', stage['target'], 'formal_eval'
        elif kind == 'analysis':
            label, source, source_kind = name, 'formal', 'formal_eval'
        else:
            continue

        required, pending = set(), list(stage.get('needs', []))
        while pending:
            dependency = pending.pop()
            if dependency not in required and _stage_outputs(plan, stages[dependency]):
                required.add(dependency)
                pending += stages[dependency].get('needs', [])
        if source not in required:
            raise ValueError(
                f'{label}: needs must include {source_kind} stage {source!r} '
                '(directly or through other needs)')


def _stage_outputs(plan, stage):
    if stage.get('foreach') == 'intermediate':
        return [f'intermediate_{step}' for step in plan['checkpoints']['intermediate']]
    return [stage['id']]


def _eval_log_names(plan, stage):
    return [f'{output}.{stream}.log'
            for output in _stage_outputs(plan, stage)
            for stream in ('stdout', 'stderr')]


def _referenced_inputs(plan, registry, plan_path):
    inputs = _input_files(plan)
    if plan_path is not None:
        inputs['plan'] = Path(plan_path).expanduser()
    inputs.update({f'task_set {set_id!r}': _task_path(registry, set_id)
                   for set_id in _planned_task_set_ids(plan)})
    return inputs


def _same_file(left, right):
    # realpath also compares missing targets without raising on symlink loops.
    return os.path.realpath(left) == os.path.realpath(right) or (
        os.path.exists(left) and os.path.exists(right) and os.path.samefile(left, right))


def _same_regular_file(left, right):
    """同じ実体で、通常ファイルか未作成のものか。デバイスやパイプは含めない。"""
    if not _same_file(left, right):
        return False
    return not os.path.exists(left) or os.path.isfile(left)


def _reject_root_log_collisions(plan, *, detached):
    output_dir = Path(plan['output_dir']).expanduser()
    status_log = output_dir / STATUS_LOG
    eval_logs = [name for stage in plan['stages'] if stage['kind'] in EVAL_KINDS
                 for name in _eval_log_names(plan, stage)]
    pipeline_logs = [STATUS_LOG, *([detached_run.RUN_LOG] if detached else [])]
    # State is atomically replaced before the status log or an eval log is
    # opened. A hardlink to the old inode is safe, but a lookup through the
    # state entry is not. The detached log is opened for append by the
    # launcher, so a lookup through the state entry reaches it as well.
    state_entry = Path(os.path.realpath(output_dir)) / STATE_FILE
    for log in (*pipeline_logs, *eval_logs):
        if state_entry in _path_entries(output_dir / log):
            raise ValueError(f'output file collision: {log!r} follows {STATE_FILE!r}')
    # The run record of an earlier detached run is kept after it finishes, so a
    # log that reaches it would corrupt that record for good.
    record_entry = Path(os.path.realpath(output_dir)) / detached_run.RUN_RECORD
    for log in (*pipeline_logs, *eval_logs):
        if record_entry in _path_entries(output_dir / log):
            raise ValueError(
                f'output file collision: {log!r} follows {detached_run.RUN_RECORD!r}')
        if _same_file(output_dir / log, output_dir / detached_run.RUN_RECORD):
            raise ValueError(
                f'output file collision: {log!r} is the same file as '
                f'{detached_run.RUN_RECORD!r}')
    if detached and _same_file(status_log, output_dir / detached_run.RUN_LOG):
        raise ValueError(
            f'output file collision: {STATUS_LOG!r} is the same file as '
            f'{detached_run.RUN_LOG!r}')

    if detached and _same_file(output_dir / STATE_FILE, output_dir / detached_run.RUN_LOG):
        raise ValueError(
            f'output file collision: {detached_run.RUN_LOG!r} is the same file as '
            f'{STATE_FILE!r}')

    artifacts = [name for stage in plan['stages']
                 for name in _stage_artifact_names(plan, stage)]
    root = Path(os.path.realpath(output_dir))
    for log in (*pipeline_logs, *eval_logs):
        entries = set(_path_entries(output_dir / log))
        for name in artifacts:
            if root / name in entries:
                raise ValueError(f'output file collision: {log!r} follows {name!r}')
    for log in eval_logs:
        for name in pipeline_logs:
            if _same_file(output_dir / log, output_dir / name):
                raise ValueError(
                    f'output file collision: {log!r} is the same file as {name!r}')


def _object_definition_repo():
    """環境変数または自モジュールの位置から解決できるオブジェクト定義リポジトリ。解決できなければ None。"""
    try:
        return object_definition_client._discover_repo_root('validate_plan')
    except (ObjectDefinitionError, OSError, RuntimeError):
        return None


def _reject_external_aliases(plan, *, detached):
    """データセット・学習ディレクトリ・コードの場所が、出力先の書き込み先を指す構成を拒否する。"""
    output_dir = Path(plan['output_dir']).expanduser()
    root = Path(os.path.realpath(output_dir))
    written = [STATE_FILE, STATUS_LOG,
               *([detached_run.RUN_RECORD, detached_run.RUN_LOG] if detached else [])]
    for stage in plan['stages']:
        written += _stage_artifact_names(plan, stage)
        if stage['kind'] in EVAL_KINDS:
            written += _eval_log_names(plan, stage)
    external = {'dataset.root': plan['dataset']['root'],
                'training.run_dir': plan['training']['run_dir'],
                'runtime.src_dir': plan['runtime']['src_dir']}
    repo = _object_definition_repo()
    if repo is not None:
        external['object definition repository'] = repo
    for key, value in external.items():
        path = Path(value).expanduser()
        entries = set(_path_entries(path))
        for name in written:
            if root / name in entries or _same_file(path, output_dir / name):
                raise ValueError(f'output file collision: {name!r} is also the {key} dependency')


def _archived_files(output_dir, artifacts):
    """`--retry` で退避された `<生成物>.failed-*` にある通常ファイルを返す（リンクの退避は除く）。"""
    files = []
    for artifact in artifacts:
        prefix = f'{artifact.name}.failed-'
        if not artifact.parent.is_dir():
            continue
        archived = [path for path in sorted(artifact.parent.iterdir())
                    if path.name.startswith(prefix) and not path.is_symlink()]
        files += _artifact_files(output_dir, archived)
    return files


def _protected_outputs(output_dir, expanded, records):
    """書き換えを避ける段の出力を、出力先からの相対パスで返す。

    完了済みの段は状態に記録した出力、失敗・未完了（実行中のまま残ったものを含む）の段は
    出力先に残る出力。記録のある段は、退避された過去の失敗出力も含める。記録にない段は含めない。
    """
    protected = []
    for _, info in expanded:
        record = records.get(info['id'])
        if record is None:
            continue
        artifacts = info.get('artifacts', [info['output_dir']])
        if record['state'] == 'done':
            protected += record['outputs']
        elif record['state'] in ('failed', 'running'):
            # リンクの段ディレクトリは退避で動くだけで、リンク先は段の出力ではない。
            protected += _artifact_files(
                output_dir, [path for path in artifacts if not path.is_symlink()])
        protected += _archived_files(output_dir, artifacts)
    return protected


def _reject_logs_over_stage_outputs(output_dir, expanded, records, retry_ids):
    """今回の実行で書くログと、完了・失敗・未完了段の出力の同一実体を拒否する。"""
    logs = [STATUS_LOG]
    for stage, info in expanded:
        name = info['id']
        state = records[name]['state']
        if stage['kind'] in EVAL_KINDS and (
                state == 'pending' or (state == 'failed' and name in retry_ids)):
            logs += [f'{name}.stdout.log', f'{name}.stderr.log']
    protected = _protected_outputs(output_dir, expanded, records)
    for log in logs:
        for output in protected:
            if _same_file(output_dir / log, output_dir / output):
                raise ValueError(
                    f'output file collision: {log!r} is the same file as {output!r}')
    # 今回書く通常ファイル同士だけを見る。/dev/null などは対象にしない。
    for index, log in enumerate(logs):
        for other in logs[index + 1:]:
            if _same_regular_file(output_dir / log, output_dir / other):
                raise ValueError(
                    f'output file collision: {other!r} is the same file as {log!r}')


def _reject_detached_log_over_stage_outputs(plan, registry):
    """デタッチログと、保存済みの状態にある段の出力の同一実体を拒否する。

    起動側が追記で開くので、状態を軽く読んで照合する。状態が無ければ照合せず、
    読めない状態は起動を拒否する。
    """
    output_dir = Path(plan['output_dir']).expanduser()
    try:
        state = run_manifest.load_manifest(output_dir / STATE_FILE)
    except FileNotFoundError:
        return
    records = _field(state, 'stages', dict, 'state')
    for name, record in records.items():
        _fields(record, {'state': str, 'outputs': dict}, name)
    log = output_dir / detached_run.RUN_LOG
    for output in _protected_outputs(output_dir, _expanded_stages(plan, registry), records):
        if _same_file(log, output_dir / output):
            raise ValueError(
                f'output file collision: {detached_run.RUN_LOG!r} is the same file as {output!r}')


def _reject_input_logs(plan, registry, plan_path, *, detached):
    """上書き・追記されるログと、計画や参照入力の同一実体を拒否する。"""
    output_dir = Path(plan['output_dir']).expanduser()
    inputs = _referenced_inputs(plan, registry, plan_path)
    logs = [(STATUS_LOG, 'pipeline log')]
    if detached:
        logs.append((detached_run.RUN_LOG, 'pipeline log'))
    for stage in plan['stages']:
        if stage['kind'] in EVAL_KINDS:
            logs.extend((name, f"{stage['id']}: eval log")
                        for name in _eval_log_names(plan, stage))

    for name, label in logs:
        log = output_dir / name
        for key, path in inputs.items():
            if _same_file(log, path):
                raise ValueError(f"{label} {name!r} is the same file as the {key} input")


def _reject_record_over_inputs(output_dir, inputs):
    """デタッチ実行記録の書き込みで置き換わる計画や参照入力を拒否する。"""
    # 原子的な置換はディレクトリ項目を差し替える。ハードリンク先の実体は残る。
    entry = Path(os.path.realpath(output_dir)) / detached_run.RUN_RECORD
    for key, path in inputs.items():
        if entry in _path_entries(path):
            raise ValueError(f'detached run would replace the {key} input: {path}')


def _stage_artifact_names(plan, stage):
    if stage['kind'] == 'repro':
        return (*REPRO_RUNS, *REPRO_REPORTS)
    return ROOT_ARTIFACTS.get(stage['kind'], _stage_outputs(plan, stage))


def validate_plan(plan, *, plan_path=None, detached=False):
    """計画の構造、入力ハッシュ、段の参照を検証し、読み込んだ台帳を返す。"""
    _fields(plan, {
        'schema_version': int, 'round_id': str, 'output_dir': str, 'runtime': dict,
        'training': dict, 'checkpoints': dict, 'registry': str,
        'formal_registration': dict, 'dataset': dict, 'conditions': dict, 'stages': list,
    }, 'plan')
    if plan['schema_version'] != PLAN_SCHEMA_VERSION:
        raise ValueError(
            f'plan.schema_version must be {PLAN_SCHEMA_VERSION} '
            '(version 1 plans lack gate_discard_chunk / image_size / device; '
            'state them explicitly, no defaults are filled in)')
    _fields(plan['runtime'], {'python': str, 'src_dir': str, 'env': dict}, 'runtime')
    for key, value in plan['runtime']['env'].items():
        if not isinstance(value, str):
            raise ValueError(f'runtime.env[{key!r}] must be a string')
    _fields(plan['training'], {'run_dir': str, 'expected_steps': int}, 'training')
    _fields(plan['checkpoints'], {'final': str, 'intermediate': list}, 'checkpoints')
    _component(plan['checkpoints']['final'], 'checkpoints.final')
    for step in plan['checkpoints']['intermediate']:
        _component(step, 'checkpoints.intermediate item')
    _fields(plan['dataset'], {'root': str, 'repo_id': str}, 'dataset')
    _validate_conditions(plan['conditions'], 'conditions')

    for key in ('formal_registration', 'floor_criteria'):
        if key in plan:
            _fields(plan[key], {'path': str, 'sha256': str}, key)
            path = _input_path(plan, key)
            if file_sha256(path) != plan[key]['sha256']:
                raise ValueError(f'{key}.sha256 mismatch: {path}')

    _validate_stages(plan)
    registry = load_registry(plan['registry'])
    for stage in plan['stages']:
        name = stage['id']
        for key in ('task_set', 'source_set'):
            if key in stage:
                _task_path(registry, _field(stage, key, str, name))
        if 'layers' in stage:
            for layer in _field(stage, 'layers', dict, name):
                set_id = _field(stage['layers'], layer, str, f'{name}.layers')
                _task_path(registry, set_id)
    _reject_input_logs(plan, registry, plan_path, detached=detached)
    _reject_root_log_collisions(plan, detached=detached)
    _reject_external_aliases(plan, detached=detached)
    if detached:
        _reject_record_over_inputs(
            Path(plan['output_dir']).expanduser(),
            _referenced_inputs(plan, registry, plan_path))
    return registry


def load_plan(path):
    """JSON の計画を読み込み、検証済みの計画と台帳を返す。"""
    with Path(path).expanduser().open(encoding='utf-8') as source:
        plan = json.load(source)
    return plan, validate_plan(plan, plan_path=path)


def derived_tasks_path(plan, stage_id):
    """派生段が生成するタスクファイルの予定パスを返す。"""
    return Path(plan['output_dir']).expanduser() / stage_id / 'tasks.json'


def build_eval_commands(plan, stage, registry, *, absolute_paths=False):
    """検証済みの評価段から (出力名, argv) の列を組み立てる。"""
    if stage['kind'] not in EVAL_KINDS | {'repro'}:
        return []

    formal = stage['kind'] == 'formal_eval'
    conditions = {**plan['conditions'], **stage.get('override', {})}
    dataset = plan['dataset']
    def command_path(value):
        path = Path(value).expanduser()
        return path.absolute() if absolute_paths else path

    output_dir = command_path(plan['output_dir'])
    checkpoints_dir = command_path(plan['training']['run_dir']) / 'checkpoints'
    steps = (plan['checkpoints']['intermediate'] if stage.get('foreach') == 'intermediate'
             else [plan['checkpoints']['final']])

    common = [
        '--action-mode', conditions['action_mode'],
        '--template', conditions['template'],
        '--seed', str(conditions['seed']),
    ]
    if conditions['close_gate_radius'] is not None:
        common += ['--close-gate-radius', str(conditions['close_gate_radius'])]
    # --gate-discard-chunk は真偽フラグなので真のときだけ付ける。画像サイズと
    # デバイスは CLI 既定値に頼らず、計画の値を常に明示して渡す。
    if conditions['gate_discard_chunk']:
        common += ['--gate-discard-chunk']
    common += [
        '--image-size', str(conditions['image_size']),
        '--device', conditions['device'],
    ]
    common += [
        '--dataset-root', str(command_path(dataset['root'])),
        '--dataset-repo-id', dataset['repo_id'],
    ]

    task_args = [
        '--language', conditions['language'],
        '--purpose', 'formal' if formal else 'fixed_diagnostic',
    ]
    if formal:
        task_args += [
            '--formal-registration', str(command_path(_input_path(plan, 'formal_registration'))),
        ]
    if 'task_set' in stage:
        set_id = stage['task_set']
        task_args += [
            '--tasks', str(command_path(_task_path(registry, set_id))),
            '--registry', str(command_path(plan['registry'])),
            '--registry-set', set_id,
        ]
    else:
        task_args += ['--tasks', str(command_path(derived_tasks_path(plan, stage['tasks_from'])))]

    python = plan['runtime']['python']
    if not absolute_paths or '/' in python or python.startswith('~'):
        python = str(command_path(python))
    targets = zip(_stage_outputs(plan, stage), steps)
    if stage['kind'] == 'repro':
        targets = ((name, plan['checkpoints']['final']) for name in REPRO_RUNS)
    return [
        (name, [
            python, '-m', 'so101_rl_env.eval_vla',
            '--checkpoint', str(checkpoints_dir / step / 'pretrained_model'),
            *common, '--out', str(output_dir / name / 'result.json'), *task_args,
        ])
        for name, step in targets
    ]


def _stage_target(plan, stage):
    kind = stage['kind']
    if kind == 'train_complete':
        return str(Path(plan['training']['run_dir']).expanduser())
    if kind == 'derive_tasks':
        return f"{stage['source_set']} -> {derived_tasks_path(plan, stage['id'])}"
    if kind == 'analysis':
        return ', '.join(f'{layer}={set_id}' for layer, set_id in stage.get('layers', {}).items())
    return stage.get('task_set', stage.get('target', ''))


@contextmanager
def _pipeline_lock(output_dir):
    with (output_dir / LOCK_FILE).open('a') as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise ValueError(f'pipeline already running: {output_dir}') from exc
        yield


def append_status(output_dir, message):
    """段の開始・終了を JST でログに追記する。"""
    now = datetime.now(ZoneInfo('Asia/Tokyo'))
    with (Path(output_dir) / STATUS_LOG).open('a', encoding='utf-8') as log:
        log.write(f'{now:%Y-%m-%d %H:%M:%S JST} {message}\n')


def _utc_now():
    return datetime.now(timezone.utc).isoformat()


def _exact_equal(actual, expected):
    if type(actual) is not type(expected):
        return False
    if isinstance(expected, dict):
        if actual.keys() != expected.keys():
            return False
        return all(_exact_equal(actual[key], expected[key]) for key in expected)
    if isinstance(expected, list):
        if len(actual) != len(expected):
            return False
        return all(_exact_equal(left, right) for left, right in zip(actual, expected))
    return actual == expected


def _extract_object_provenance(provenance, label):
    if not isinstance(provenance, dict):
        raise ValueError(f'{label} must be an object')
    obj_def = provenance.get('object_definition')
    if not isinstance(obj_def, dict) or not obj_def:
        raise ValueError(f'{label}.object_definition is missing or invalid')
    commit = provenance.get('object_definition_repo_commit')
    if not isinstance(commit, str) or not commit.strip():
        raise ValueError(f'{label}.object_definition_repo_commit is missing or invalid')
    return {
        'object_definition': deepcopy(obj_def),
        'object_definition_repo_commit': commit,
    }


def _verify_object_provenance(provenance, expected, label):
    if not isinstance(provenance, dict):
        raise ValueError(f'{label} must be an object')
    for key in ('object_definition', 'object_definition_repo_commit'):
        if key not in provenance or provenance[key] is None:
            raise ValueError(f'{label}.{key} is missing')
        if not _exact_equal(provenance[key], expected[key]):
            raise ValueError(f'{label}.{key} mismatch')


def _planned_task_set_ids(plan):
    set_ids = []
    seen = set()
    for stage in plan['stages']:
        for key in ('task_set', 'source_set'):
            if key in stage:
                set_id = stage[key]
                if set_id not in seen:
                    seen.add(set_id)
                    set_ids.append(set_id)
        if 'layers' in stage:
            for set_id in stage['layers'].values():
                if set_id not in seen:
                    seen.add(set_id)
                    set_ids.append(set_id)
    return set_ids


def _validate_registry_inputs(plan, registry):
    ctx = load_generation_context()
    execution_conditions = _extract_object_provenance(
        ctx.provenance, 'generation_context.provenance')
    task_sets = registry['task_sets']
    for set_id in _planned_task_set_ids(plan):
        entry = task_sets[set_id]
        label = f'registry.task_sets[{set_id!r}]'
        expected_count = _field(entry, 'count', int, label)
        resolved_tasks, provenance = load_resolved_tasks(
            task_path=_task_path(registry, set_id), registry_entry=entry)
        if len(resolved_tasks) != expected_count:
            raise ValueError(
                f'task_set {set_id!r}: resolved task count mismatch '
                f'(expected={expected_count}, got={len(resolved_tasks)})')
        _verify_object_provenance(
            provenance, execution_conditions, f'task_set {set_id!r} provenance')
    return ctx, execution_conditions


def _expanded_stages(plan, registry, *, absolute_paths=False):
    groups = {stage['id']: _stage_outputs(plan, stage) for stage in plan['stages']}
    for stage in ordered_stages(plan):
        stage_id = stage['id']
        commands = dict(build_eval_commands(plan, stage, registry, absolute_paths=absolute_paths))
        needs = [name for dependency in stage.get('needs', []) for name in groups[dependency]]
        output_dir = Path(plan['output_dir']).expanduser()
        for name in groups[stage_id]:
            info = {'id': name, 'command': commands.get(name, []), 'needs': needs,
                    'output_dir': output_dir / name}
            if stage['kind'] == 'repro':
                info['command'] = list(commands.values())
            if stage['kind'] in ROOT_ARTIFACTS or stage['kind'] == 'repro':
                info['artifacts'] = [output_dir / artifact
                                     for artifact in _stage_artifact_names(plan, stage)]
            yield stage, info


def _new_stage(command):
    return dict(state='pending', started_utc=None, ended_utc=None, exit_code=None,
                command=command, outputs={}, attempts=0, reason=None)


def _load_state(path, plan_sha256, expanded, execution_conditions):
    records = {info['id']: _new_stage(info['command']) for _, info in expanded}
    if not path.exists():
        return dict(
            schema_version=1,
            plan_sha256=plan_sha256,
            execution_conditions=deepcopy(execution_conditions),
            stages=records,
        )
    state = run_manifest.load_manifest(path)
    _fields(state, {'schema_version': int, 'plan_sha256': str, 'stages': dict}, 'state')
    if state['plan_sha256'] != plan_sha256:
        raise ValueError('state plan_sha256 mismatch')
    if state['schema_version'] != 1 or state['stages'].keys() != records.keys():
        raise ValueError('state schema_version or stage ids mismatch')
    if 'execution_conditions' not in state:
        raise ValueError('state.execution_conditions is required')
    recorded_conditions = state['execution_conditions']
    _extract_object_provenance(recorded_conditions, 'state.execution_conditions')
    _verify_object_provenance(
        recorded_conditions, execution_conditions, 'state.execution_conditions')
    if set(recorded_conditions.keys()) != set(execution_conditions.keys()):
        raise ValueError('state.execution_conditions mismatch')
    for name, record in state['stages'].items():
        _fields(record, {'state': str, 'outputs': dict, 'attempts': int}, name)
        if record['state'] not in {'pending', 'running', 'done', 'failed'}:
            raise ValueError(f'{name}: unknown state {record["state"]!r}')
    return state


def _artifact_files(output_dir, artifacts):
    """生成物（ファイルまたはディレクトリ）にある通常ファイルの、出力先からの相対パスを返す。"""
    files = []
    for artifact in artifacts:
        found = [artifact] if artifact.is_file() else sorted(artifact.rglob('*'))
        files += [path.relative_to(output_dir).as_posix() for path in found if path.is_file()]
    return files


def _output_hashes(output_dir, artifacts):
    return {name: file_sha256(output_dir / name)
            for name in _artifact_files(output_dir, artifacts)}


def _verify_result_role(summary, provenance, purpose):
    """結果が段の役割どおりか確かめる。参考結果に正式の欄があれば受け付けない。

    期待する欄の形は評価 CLI が実際に書くもの（参考は登録なし・公式結果なし・
    資格は not_formal）で、新しい値や判定基準はここで作らない。
    """
    if summary.get('purpose') != purpose or provenance.get('purpose') != purpose:
        raise ValueError(f'result purpose mismatch: expected {purpose!r}')
    if purpose != 'formal' and (
            'formal_registration' in summary
            or summary.get('official_outcome', 'missing') is not None
            or not _exact_equal(summary.get('formal_qualification'),
                                {'qualified': False, 'reasons': ['not_formal']})):
        raise ValueError('reference result carries formal fields')


def _verify_eval_result(plan, stage, info, registry, registration, execution_conditions):
    result = run_manifest.load_manifest(info['output_dir'] / 'result.json')
    _fields(result, {'summary': dict, 'results': list}, 'result')
    summary = result['summary']
    provenance = _field(summary, 'provenance', dict, 'summary')
    fingerprints = _field(provenance, 'code_fingerprints', dict, 'provenance')
    hashes_by_name = {Path(path).name: digest for path, digest in fingerprints.items()}
    command = info['command']
    tasks = command[command.index('--tasks') + 1]
    task_hash = file_sha256(tasks)
    if 'task_set' in stage:
        entry = registry['task_sets'][stage['task_set']]
        if task_hash != _field(entry, 'sha256', str, 'registry entry'):
            raise ValueError('tasks differ from registry')
        count = _field(entry, 'count', int, 'registry entry')
    else:
        source = next(item for item in plan['stages'] if item['id'] == stage['tasks_from'])
        count = source['expected_count']
    expected = {
        'checkpoint': command[command.index('--checkpoint') + 1],
        'tasks_sha256': task_hash,
        'n_results': count,
    }
    for key, value in expected.items():
        if type(provenance.get(key)) is not type(value) or provenance[key] != value:
            raise ValueError(f'provenance.{key} mismatch')
    _verify_object_provenance(provenance, execution_conditions, 'provenance')
    if len(result['results']) != count:
        raise ValueError('result count mismatch')
    registered_hashes = _field(registration, 'code_sha256', dict, 'registration')
    if (not registered_hashes or len(hashes_by_name) != len(fingerprints)
            or hashes_by_name != registered_hashes):
        raise ValueError('provenance.code_fingerprints mismatch')
    _verify_result_role(
        summary, provenance,
        'formal' if stage['kind'] == 'formal_eval' else 'fixed_diagnostic')
    if stage['kind'] == 'formal_eval':
        qualification = _field(summary, 'formal_qualification', dict, 'summary')
        if summary.get('formal_registration') != registration:
            raise ValueError('summary.formal_registration mismatch')
        if qualification.get('qualified') is not True:
            raise ValueError('formal result is not qualified')
        if not isinstance(summary.get('official_outcome'), dict):
            raise ValueError('formal result has no official_outcome')


def _verify_derived_tasks(plan, stage, execution_conditions):
    path = derived_tasks_path(plan, stage['id'])
    if not path.is_file():
        raise ValueError('derived tasks output is missing')
    resolved_tasks, provenance = load_resolved_tasks(task_path=path)
    expected = stage['expected_count']
    if len(resolved_tasks) != expected:
        raise ValueError(
            f'derived tasks count mismatch: expected {expected}, got {len(resolved_tasks)}')
    _verify_object_provenance(provenance, execution_conditions, 'derived tasks provenance')


def _verify_repro_results(info, execution_conditions):
    output_dir = info['output_dir'].parent
    for name in REPRO_RUNS:
        result = run_manifest.load_manifest(output_dir / name / 'result.json')
        _fields(result, {'summary': dict}, f'{name} result')
        provenance = _field(result['summary'], 'provenance', dict, f'{name} summary')
        _verify_object_provenance(
            provenance, execution_conditions, f'{name} provenance')
        _verify_result_role(result['summary'], provenance, 'fixed_diagnostic')


def _verify_stage_outputs(plan, stage, info, registry, registration, execution_conditions):
    if stage['kind'] in EVAL_KINDS:
        _verify_eval_result(
            plan, stage, info, registry, registration, execution_conditions)
    elif stage['kind'] == 'derive_tasks':
        _verify_derived_tasks(plan, stage, execution_conditions)
    elif stage['kind'] == 'repro':
        _verify_repro_results(info, execution_conditions)
    elif stage['kind'] in ROOT_ARTIFACTS:
        for name in ROOT_ARTIFACTS[stage['kind']]:
            if name != 'ANOMALY.txt' and not (info['output_dir'].parent / name).is_file():
                raise ValueError(f'{name} output is missing')


def _has_readable_result(stage_dir):
    try:
        run_manifest.load_manifest(stage_dir / 'result.json')
    except (FileNotFoundError, NotADirectoryError, ValueError):
        return False
    return True


def _path_entries(path):
    """Yield entries in lookup order, including intermediate symlinks."""
    pending = list(reversed(path.absolute().parts[1:]))
    parent = Path('/')
    links = 0
    while pending:
        name = pending.pop()
        if name == '..':
            parent = parent.parent
            continue
        entry = parent / name
        yield entry
        if entry.is_symlink():
            links += 1
            if links > 40:  # Linux rejects lookups beyond 40 symlink hops.
                return
            target = entry.readlink()
            parts = target.parts
            if target.is_absolute():
                parent = Path('/')
                parts = parts[1:]
            pending.extend(reversed(parts))
        else:
            if pending and not entry.is_dir():
                return
            parent = entry


def _reject_archiving_inputs(artifacts, inputs):
    # rename moves the directory entry, not the target of a final symlink.
    entries = {Path(os.path.realpath(path.parent)) / path.name for path in artifacts}
    for key, path in inputs.items():
        if not entries.isdisjoint(_path_entries(path)):
            raise ValueError(f'retry would archive the {key} input: {path}')


def _archive_outputs(stage_dir):
    if stage_dir.exists() or stage_dir.is_symlink():
        stamp = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S%fZ')
        archived = stage_dir.with_name(f'{stage_dir.name}.failed-{stamp}')
        if archived.exists() or archived.is_symlink():
            raise ValueError(f'retry archive target already exists: {archived}')
        stage_dir.rename(archived)


def _record_blocked_stages(state, expanded):
    records = state['stages']
    blocked = {name for name, record in records.items() if record['state'] == 'failed'}
    for _, info in expanded:
        name = info['id']
        record = records[name]
        failed_needs = [dep for dep in info['needs'] if dep in blocked]
        if record['state'] == 'pending' and failed_needs:
            record['reason'] = f'needs did not succeed: {", ".join(failed_needs)}'
            blocked.add(name)


class _ExecutorError(ValueError):
    """段の状態にそのまま残す実行失敗の理由。"""


def _check_code_hashes(registration):
    from . import eval_vla

    expected = _field(registration, 'code_sha256', dict, 'registration')
    actual = eval_vla.code_hashes_by_name(eval_vla._code_paths())
    if not expected or expected != actual:
        raise _ExecutorError('code_sha256_mismatch')


def _run_eval(plan, info, registration, *, combined_log=False):
    runtime = plan['runtime']
    src_dir = Path(runtime['src_dir']).expanduser().resolve()
    driver_path = src_dir / 'so101_rl_env' / Path(__file__).name
    if driver_path.parent.resolve() != Path(__file__).resolve().parent:
        raise _ExecutorError(f'driver_source_mismatch: {driver_path}')
    _check_code_hashes(registration)

    env = {**os.environ, **runtime['env'], 'PYTHONPATH': str(src_dir)}
    stage_dir = info['output_dir']
    stage_dir.mkdir()
    output_dir = stage_dir.parent
    if combined_log:
        with (stage_dir / 'run.log').open('wb') as log:
            return subprocess.run(info['command'], cwd=output_dir, env=env,
                                  stdout=log, stderr=subprocess.STDOUT).returncode
    name = info['id']
    with ((output_dir / f'{name}.stdout.log').open('wb') as stdout,
          (output_dir / f'{name}.stderr.log').open('wb') as stderr):
        return subprocess.run(info['command'], cwd=output_dir, env=env,
                              stdout=stdout, stderr=stderr).returncode


def _check_training_complete(plan):
    training = plan['training']
    run_dir = Path(training['run_dir']).expanduser().absolute()
    active_launch = Path(f'{run_dir}.launch')
    if active_launch.exists():
        raise _ExecutorError(f'training incomplete: launch is at {active_launch}')
    launch = run_dir / 'launch'
    exit_path = launch / 'exit_code.txt'
    if not exit_path.is_file():
        raise _ExecutorError(f'training incomplete: missing {exit_path}')
    exit_code = exit_path.read_text(encoding='utf-8').strip()
    if exit_code != '0':
        raise _ExecutorError(f'training incomplete: {exit_path} contains {exit_code!r}')

    log_path = launch / 'train.log'
    if not log_path.is_file():
        raise _ExecutorError(f'training incomplete: missing {log_path}')
    with log_path.open(encoding='utf-8', errors='replace') as log:
        if not any('End of training' in line for line in log):
            raise _ExecutorError(f'training incomplete: End of training missing from {log_path}')

    checkpoints = plan['checkpoints']
    checkpoint_dir = run_dir / 'checkpoints'
    for step in [checkpoints['final'], *checkpoints['intermediate']]:
        model = checkpoint_dir / step / 'pretrained_model'
        if not model.is_dir():
            raise _ExecutorError(f'training incomplete: missing {model}')
    step_path = checkpoint_dir / checkpoints['final'] / 'training_state/training_step.json'
    try:
        step = _field(run_manifest.load_manifest(step_path), 'step', int, str(step_path))
    except (OSError, ValueError) as exc:
        raise _ExecutorError(f'training incomplete: {exc}') from exc
    expected = training['expected_steps']
    if step != expected:
        raise _ExecutorError(f'training incomplete: {step_path} step {step} != expected {expected}')
    return 0


def _run_repro(plan, info, registration):
    output_dir = info['output_dir'].parent
    for name, command in zip(REPRO_RUNS, info['command']):
        run = {'id': name, 'command': command, 'output_dir': output_dir / name}
        code = _run_eval(plan, run, registration, combined_log=True)
        if code:
            raise _ExecutorError(f'{name} exited with code {code}')

    paths = [str(output_dir / name / 'result.json') for name in REPRO_RUNS]
    comparison = {}
    for mode, report, flags in zip(('standard', 'strict'), REPRO_REPORTS, ([], ['--strict'])):
        with (output_dir / report).open('w', encoding='utf-8') as log:
            with redirect_stdout(log), redirect_stderr(log):
                comparison[mode] = repro_check.main([*paths, *flags])
    info['repro_comparison'] = comparison
    append_status(output_dir,
                  f"REPRO {info['id']} standard={comparison['standard']} strict={comparison['strict']}")
    return comparison['standard']


def _derive_tasks(plan, stage, registry, ctx):
    source = _task_path(registry, stage['source_set'])
    raw = source.read_bytes()
    rows = _field(json.loads(raw), 'tasks', list, str(source))
    conditions = stage['filter']
    selected = []
    for row in rows:
        if not isinstance(row, dict):
            raise _ExecutorError(f'invalid task row: {source}')
        if all(key in row and row[key] == value for key, value in conditions.items()):
            selected.append(row)
    expected = stage['expected_count']
    if len(selected) != expected:
        raise _ExecutorError(f'derived task count mismatch: expected {expected}, got {len(selected)}')
    try:
        resolved = resolve_generated_tasks(selected, ctx)
    except ObjectDefinitionError as exc:
        raise _ExecutorError(f'derived tasks validation failed: {exc}') from exc
    if len(resolved) != expected:
        raise _ExecutorError(
            f'derived resolved task count mismatch: expected {expected}, got {len(resolved)}')

    path = derived_tasks_path(plan, stage['id'])
    path.parent.mkdir()
    run_manifest.write_manifest(path, {
        'source': str(source), 'source_sha256': hashlib.sha256(raw).hexdigest(),
        'filter': conditions, 'count': len(selected), 'tasks': selected,
    })
    return 0


def _run_safety_check(plan, stage, output_dir, registry):
    from .pickplace import PickPlaceEnv

    target = next(item for item in plan['stages'] if item['id'] == stage['target'])
    entry = registry['task_sets'][target['task_set']]
    count = _field(entry, 'count', int, 'registry entry')
    result = run_manifest.load_manifest(output_dir / target['id'] / 'result.json')
    env = PickPlaceEnv()
    record, problems = safety_check.check_results(
        result['results'], result['summary'], count, env.lower, env.upper)
    run_manifest.write_manifest(output_dir / 'safety_record.json', record)
    if problems:
        (output_dir / 'ANOMALY.txt').write_text('\n'.join(problems) + '\n', encoding='utf-8')
    return int(bool(problems))


def _verify_analysis_inputs(output_dir):
    """分析が固定名で読む結果の役割を、段の成否や残置物によらず確かめる。

    分析は after の参考段が失敗しても実行でき、計画にない固定名の結果も
    読むため、段ごとの検証だけでは役割違いの結果の取り込みを止められない。
    """
    targets = [(output_dir / 'formal/result.json', 'formal')]
    targets += [(output_dir / name / 'result.json', 'fixed_diagnostic')
                for name in ('contrast', 'english_ref')]
    targets += [(path, 'fixed_diagnostic')
                for path in output_dir.glob('intermediate_*/result.json')
                if path.parent.name.removeprefix('intermediate_').isdecimal()]
    for path, purpose in targets:
        if not path.is_file():
            continue
        summary = _field(run_manifest.load_manifest(path), 'summary', dict, str(path))
        try:
            _verify_result_role(summary, _field(summary, 'provenance', dict, 'summary'),
                                purpose)
        except ValueError as exc:
            raise ValueError(f'{path}: {exc}') from exc


def _run_analysis(plan, stage, output_dir):
    task_sets = {item['id']: item.get('task_set') for item in plan['stages']}
    floor = _input_path(plan, 'floor_criteria') if 'floor_criteria' in plan else None
    _verify_analysis_inputs(output_dir)
    analysis = failure_analysis.build_analysis(
        output_dir, plan['registry'], task_sets['formal'], stage['layers'],
        contrast_set=task_sets.get('contrast'), floor_criteria=floor)
    run_manifest.write_manifest(output_dir / 'analysis.json', analysis)
    (output_dir / 'failure_analysis_draft.md').write_text(
        failure_analysis.render_markdown(analysis), encoding='utf-8')
    return 0


def _execute_stage(plan, stage, info, registry, registration, ctx):
    if stage['kind'] in EVAL_KINDS:
        return _run_eval(plan, info, registration)
    if stage['kind'] == 'train_complete':
        return _check_training_complete(plan)
    if stage['kind'] == 'repro':
        return _run_repro(plan, info, registration)
    if stage['kind'] == 'derive_tasks':
        return _derive_tasks(plan, stage, registry, ctx)
    if stage['kind'] == 'safety_check':
        return _run_safety_check(plan, stage, info['output_dir'].parent, registry)
    if stage['kind'] == 'analysis':
        return _run_analysis(plan, stage, info['output_dir'].parent)
    raise _ExecutorError(f"unknown executor: {stage['kind']}")


def _git_state(src_dir):
    command = ['git', '-C', str(Path(src_dir).expanduser())]
    state = {'commit': None, 'dirty': None}
    try:
        head = subprocess.run([*command, 'rev-parse', 'HEAD'],
                              capture_output=True, text=True, check=True)
        state['commit'] = head.stdout.strip()
        status = subprocess.run([*command, 'status', '--porcelain', '--untracked-files=normal'],
                                capture_output=True, text=True, check=True)
        state['dirty'] = bool(status.stdout)
    except subprocess.CalledProcessError as exc:
        state['error'] = exc.stderr.strip() or str(exc)
    except OSError as exc:
        state['error'] = str(exc)
    return state


def _run_locked(plan, plan_sha256, output_dir, runner, retry_ids, *, plan_path):
    registry = validate_plan(plan, plan_path=plan_path)
    registration = run_manifest.load_manifest(_input_path(plan, 'formal_registration'))
    ctx, execution_conditions = _validate_registry_inputs(plan, registry)
    # The default evaluator changes cwd. Injected runners keep the B3 argv.
    expanded = list(_expanded_stages(plan, registry, absolute_paths=runner is None))
    state_path = output_dir / STATE_FILE
    state = _load_state(state_path, plan_sha256, expanded, execution_conditions)
    records = state['stages']
    interrupted = [name for name, record in records.items() if record['state'] == 'running']
    if interrupted:
        state['git'] = _git_state(plan['runtime']['src_dir'])
        for name in interrupted:
            records[name].update(state='failed', ended_utc=_utc_now(), reason='interrupted')
        _record_blocked_stages(state, expanded)
        run_manifest.write_manifest(state_path, state)
        return f'{", ".join(interrupted)}: interrupted'

    unknown = retry_ids - records.keys()
    if unknown:
        return f'unknown retry stages: {", ".join(sorted(unknown))}'

    # Check existing artifacts before starting any new stage.
    for stage, info in expanded:
        name, stage_dir = info['id'], info['output_dir']
        record = records[name]
        artifacts = info.get('artifacts', [stage_dir])
        try:
            if record['state'] == 'done':
                if _output_hashes(output_dir, artifacts) != record['outputs']:
                    raise ValueError('output missing or sha256 mismatch')
                verification_info = info
                if stage['kind'] in EVAL_KINDS and record.get('command') != info['command']:
                    # A completed stage may have run with the other path format.
                    command = dict(build_eval_commands(
                        plan, stage, registry, absolute_paths=runner is not None))[name]
                    if record.get('command') == command:
                        verification_info = {**info, 'command': command}
                _verify_stage_outputs(
                    plan, stage, verification_info, registry, registration,
                    state['execution_conditions'])
            elif record['state'] == 'pending' and any(
                    path.exists() or path.is_symlink() for path in artifacts):
                raise ValueError('pending stage already has output')
            elif record['state'] == 'failed' and name in retry_ids:
                if stage['kind'] == 'formal_eval' and _has_readable_result(stage_dir):
                    raise ValueError('formal result already exists; retry refused')
                _reject_archiving_inputs(
                    artifacts, _referenced_inputs(plan, registry, plan_path))
        except (OSError, ValueError, ObjectDefinitionError) as exc:
            return f'{name}: {exc}'
    _reject_logs_over_stage_outputs(output_dir, expanded, records, retry_ids)

    state['git'] = _git_state(plan['runtime']['src_dir'])
    run_manifest.write_manifest(state_path, state)
    append_status(output_dir, 'PIPELINE start')
    failures = []
    for stage, info in expanded:
        name, stage_dir = info['id'], info['output_dir']
        record = records[name]
        artifacts = info.get('artifacts', [stage_dir])
        if record['state'] == 'done':
            continue
        unfinished = [dep for dep in info['needs'] if records[dep]['state'] != 'done']
        if unfinished:
            reason = f'needs did not succeed: {", ".join(unfinished)}'
            if record['state'] == 'pending':
                record['reason'] = reason
                run_manifest.write_manifest(state_path, state)
            failures.append(f'{name}: {reason}')
            continue
        if record['state'] == 'failed':
            if name not in retry_ids:
                failures.append(f'{name}: failed; specify --retry {name}')
                continue
            for artifact in artifacts:
                _archive_outputs(artifact)

        record.pop('repro_comparison', None)
        record.update(state='running', started_utc=_utc_now(), ended_utc=None,
                      exit_code=None, command=info['command'], outputs={},
                      attempts=record['attempts'] + 1, reason=None)
        run_manifest.write_manifest(state_path, state)
        append_status(output_dir, f'START {name}')
        exit_code, reason = 1, None
        try:
            if runner is None:
                code = _execute_stage(plan, stage, info, registry, registration, ctx)
            else:
                code = runner(stage, info)
            if type(code) is not int:
                raise ValueError('runner must return an integer exit code')
            exit_code = code
            if 'repro_comparison' in info:
                record['repro_comparison'] = info['repro_comparison']
            if exit_code:
                reason = f'runner exited with code {exit_code}'
                if 'repro_comparison' in record:
                    reason = 'standard repro comparison failed'
                elif stage['kind'] == 'safety_check' and (output_dir / 'ANOMALY.txt').is_file():
                    reason = 'safety check failed; see ANOMALY.txt'
            record['outputs'] = _output_hashes(output_dir, artifacts)
            if reason is None:
                _verify_stage_outputs(
                    plan, stage, info, registry, registration, state['execution_conditions'])
        except _ExecutorError as exc:
            reason = str(exc)
        except Exception as exc:
            if reason is None:
                reason = f'{type(exc).__name__}: {exc}'
        record.update(state='done' if reason is None else 'failed', ended_utc=_utc_now(),
                      exit_code=exit_code, reason=reason)
        run_manifest.write_manifest(state_path, state)
        append_status(output_dir, f"END {name} exit={record['exit_code']}")
        if reason is not None:
            failures.append(f'{name}: {reason}')
    append_status(output_dir, 'PIPELINE done failed=1' if failures else 'PIPELINE done')
    return '\n'.join(failures) if failures else None


def run_pipeline(plan_path, runner=None, retry_ids=(), expected_sha256=None):
    """計画ファイルを実行し、成功時は None、中止時は理由を返す。

    runner を省略すると既定の実行器を使う。差し替える場合は元の段と、
    展開後の id、command、needs、output_dir を受け取る。
    評価・派生段の生成物は段の output_dir に書く。安全確認と分析の
    生成物は計画の output_dir に書く。
    needs は成功を要求し、after は実行順だけを指定する。
    失敗後も実行可能な段は続け、失敗・未実行の理由をまとめて返す。
    """
    try:
        raw = Path(plan_path).expanduser().read_bytes()
        if expected_sha256 is not None and hashlib.sha256(raw).hexdigest() != expected_sha256:
            raise ValueError('plan changed since it was launched')
        plan = json.loads(raw)
        output_dir = Path(_field(plan, 'output_dir', str, 'plan')).expanduser()
        output_dir.mkdir(parents=True, exist_ok=True)
        with _pipeline_lock(output_dir):
            return _run_locked(plan, hashlib.sha256(raw).hexdigest(), output_dir,
                               runner, set(retry_ids), plan_path=plan_path)
    except (OSError, ValueError, ObjectDefinitionError) as exc:
        return str(exc)


def run_pipeline_detached(plan_path, retry_ids=()):
    """同じ計画の `run` をデタッチ起動し、実行記録を返す。

    段の実行は起動された `run` が既存のロックと状態記録でそのまま行い、
    失敗も記録とログに残る。計画は出力先へ何か書く前にここで検証し、
    読んだ内容のハッシュを起動先へ渡すため、起動の途中で計画ファイルが
    置き換わっても別の出力先や条件では実行されない。条件や出力先の
    既定値は補わない。
    """
    plan_path = Path(plan_path).expanduser().absolute()
    raw = plan_path.read_bytes()
    plan = json.loads(raw)
    registry = validate_plan(plan, plan_path=plan_path, detached=True)
    _reject_detached_log_over_stage_outputs(plan, registry)
    output_dir = Path(plan['output_dir']).expanduser()
    command = [sys.executable, '-m', 'so101_rl_env.eval_pipeline',
               'run', '--plan', str(plan_path),
               '--plan-sha256', hashlib.sha256(raw).hexdigest()]
    for stage_id in retry_ids:
        command += ['--retry', stage_id]
    return detached_run.launch(command, output_dir,
                               guard_lock=output_dir / LOCK_FILE)


def _print_status(plan_path):
    plan = run_manifest.load_manifest(Path(plan_path).expanduser())
    output_dir = Path(_field(plan, 'output_dir', str, 'plan')).expanduser()
    record = detached_run.status(output_dir)
    if record is not None:
        detail = f" exit_code={record['exit_code']}" if record.get('exit_code') is not None else ''
        detail += f" ({record['error']})" if record.get('error') else ''
        print(f"detached: {record['observed']} pid={record.get('pid')} "
              f"supervisor_pid={record.get('supervisor_pid')}{detail} "
              f"log={output_dir / detached_run.RUN_LOG}")
    path = output_dir / STATE_FILE
    try:
        state = run_manifest.load_manifest(path)
    except FileNotFoundError:
        print(f'No pipeline state file: {path}')
        return
    stages = _field(state, 'stages', dict, 'state')
    for name, record in stages.items():
        stage_state = _field(record, 'state', str, name)
        reason = record.get('reason')
        detail = f' ({reason})' if reason else ''
        print(f'{name}: {stage_state}{detail}')


def main(argv=None):
    """CLI のサブコマンドを実行する。"""
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True)
    check = commands.add_parser('check')
    check.add_argument('--plan', required=True)
    commands.add_parser('status').add_argument('--plan', required=True)
    run = commands.add_parser('run')
    run.add_argument('--plan', required=True)
    run.add_argument('--retry', action='append', default=[])
    run.add_argument('--plan-sha256', help=argparse.SUPPRESS)
    run.add_argument('--detach', action='store_true',
                     help='接続が切れても続くようデタッチ起動してすぐ戻る')
    args = parser.parse_args(argv)
    if args.command == 'run' and args.detach:
        try:
            record = run_pipeline_detached(args.plan, retry_ids=args.retry)
        except (OSError, ValueError) as exc:
            print(f'eval_pipeline: {exc}', file=sys.stderr)
            return 1
        output_dir = Path(record['output_dir'])
        print(f"detached: pid={record['pid']} "
              f"record={output_dir / detached_run.RUN_RECORD} "
              f"log={output_dir / detached_run.RUN_LOG}")
        return 0
    if args.command == 'run':
        reason = run_pipeline(args.plan, retry_ids=args.retry,
                              expected_sha256=args.plan_sha256)
        if reason is not None:
            print(f'eval_pipeline: {reason}', file=sys.stderr)
            return 1
        return 0

    try:
        if args.command == 'status':
            _print_status(args.plan)
            return 0
        plan, registry = load_plan(args.plan)
        for stage in ordered_stages(plan):
            name, kind = stage['id'], stage['kind']
            if kind in EVAL_KINDS | {'repro'}:
                commands = build_eval_commands(plan, stage, registry)
                if not commands:
                    print(f'{name} ({kind}): no intermediate checkpoints')
                for output_name, command in commands:
                    label = f'{name} ({kind}, {output_name})' if kind == 'repro' else (
                        f'{output_name} ({kind})')
                    print(f'{label}: {shlex.join(command)}')
            else:
                target = _stage_target(plan, stage)
                print(f'{name} ({kind}) {target}'.rstrip())
    except (OSError, ValueError, RuntimeError) as exc:
        parser.exit(1, f'eval_pipeline: {exc}\n')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
