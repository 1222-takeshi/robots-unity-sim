"""外部の対象定義を compat CLI 経由で解決し、実行用タスク列へ添付する。"""

from copy import deepcopy
from dataclasses import dataclass
import json
import math
import os
from pathlib import Path
import re
import subprocess
import sys
from tempfile import NamedTemporaryFile

from .pickplace import COLORS, tasks_from_jsonable
from .task_registry import _verify_task_bytes


REPO_ENV_VAR = 'SO101_OBJECT_DEFINITION_REPO'
CLI_TIMEOUT_SEC = 120
RESOLVED_OBJECT_KEY = '_resolved_object'
DEFAULT_SURFACE_ID = 'reference_desk'
IDENTITY_KEYS = ('type_id', 'schema_version', 'definition_version')
DEFINITIONS_REL_DIR = Path('object_definitions')
INDEX_REL_PATH = DEFINITIONS_REL_DIR / 'index.yaml'
COMPAT_CLI_REL_PATH = Path('tools/sim2real/object_definition_compat.py')
_REPO_CLEAN_PATHS = (
    'object_definitions',
    'tools/sim2real/object_definition_compat.py',
    'tools/sim2real/object_definitions.py',
    'tools/sim2real/normalize_object_definition.py',
)
_HEX64_RE = re.compile(r'[0-9a-fA-F]{64}')
_COMMIT_RE = re.compile(r'[0-9a-fA-F]{40,64}')
_HEIGHT_TOL_M = 1e-9


class ObjectDefinitionError(Exception):
    """対象定義の解決、検証、またはタスク行との整合確認に失敗した。"""


@dataclass(frozen=True)
class GenerationContext:
    """生成セッション内で再利用する対象定義の解決文脈。"""

    repo_root: Path
    start_rest_center_height_m: float
    rest_center_height_m: dict[str, float]
    legacy_reference: dict
    provenance: dict


@dataclass(frozen=True)
class RenderContext:
    """描画セッション内で再利用する対象定義の解決文脈。"""

    repo_root: Path
    colors: dict[str, tuple[float, float, float]]
    render_box_half_extents_m: tuple[float, float, float]
    center_to_render_origin: dict
    rest_center_height_m: dict[str, float]
    legacy_reference: dict
    provenance: dict


def _is_finite_number(value) -> bool:
    if type(value) not in (int, float):
        return False
    try:
        return math.isfinite(value)
    except OverflowError:
        return False


def _is_hex64(value) -> bool:
    return isinstance(value, str) and _HEX64_RE.fullmatch(value) is not None


def _reject_json_constant(token: str):
    raise ValueError(f'不正な JSON 数値定数です: {token}')


def _same_value(actual, expected) -> bool:
    return type(actual) is type(expected) and actual == expected


def _require(condition: bool, message: str) -> None:
    if not condition:
        raise ObjectDefinitionError(message)


def _source_label(task_path, registry_entry) -> str:
    entry_id = None
    if isinstance(registry_entry, dict):
        entry_id = next(
            (registry_entry[k] for k in ('set_id', 'id', 'registration_ref', 'sha256', 'source_path')
             if isinstance(registry_entry.get(k), str) and registry_entry[k]),
            'registry_entry',
        )
    if task_path is not None and entry_id is not None:
        return f'{task_path} (registry:{entry_id})'
    return str(task_path) if task_path is not None else f'registry:{entry_id or "registry_entry"}'


def _discover_repo_root(source: str) -> Path:
    if REPO_ENV_VAR in os.environ:
        raw = os.environ[REPO_ENV_VAR]
        _require(bool(raw.strip()), f'{source}: 環境変数 {REPO_ENV_VAR} が空です')
        root = Path(raw).expanduser().resolve()
        _require(root.is_dir(), f'{source}: 複製ルートが存在しません: {root}')
        _require((root / '.git').exists(), f'{source}: 複製ルートに .git がありません: {root}')
        _require((root / INDEX_REL_PATH).is_file(), f'{source}: 索引ファイルがありません: {root / INDEX_REL_PATH}')
        _require((root / COMPAT_CLI_REL_PATH).is_file(), f'{source}: compat CLI がありません: {root / COMPAT_CLI_REL_PATH}')
        return root

    for parent in Path(__file__).resolve().parents:
        if ((parent / '.git').exists()
                and (parent / INDEX_REL_PATH).is_file()
                and (parent / COMPAT_CLI_REL_PATH).is_file()):
            return parent
    raise ObjectDefinitionError(f'{source}: 対象定義リポジトリを探索できません（{REPO_ENV_VAR} 未指定）')


def _run_subprocess(cmd: list[str], label: str, source: str) -> subprocess.CompletedProcess:
    try:
        proc = subprocess.run(
            cmd, capture_output=True, text=True, timeout=CLI_TIMEOUT_SEC, check=False)
    except subprocess.TimeoutExpired as exc:
        raise ObjectDefinitionError(f'{source}: {label} がタイムアウトしました ({CLI_TIMEOUT_SEC}s)') from exc
    except OSError as exc:
        raise ObjectDefinitionError(f'{source}: {label} を起動できません: {exc}') from exc
    if proc.returncode != 0:
        detail = (proc.stderr or proc.stdout or '').strip()
        raise ObjectDefinitionError(
            f'{source}: {label} が失敗しました (exit_code={proc.returncode}): {detail}')
    return proc


def _read_repo_commit(repo_root: Path, source: str) -> str:
    git_base = ['git', '-c', f'safe.directory={repo_root}', '-C', str(repo_root)]
    commit = _run_subprocess(
        [*git_base, 'rev-parse', '--verify', 'HEAD'], 'git rev-parse', source
    ).stdout.strip()
    _require(_COMMIT_RE.fullmatch(commit) is not None, f'{source}: 複製コミット ID が不正です: {commit!r}')
    dirty = _run_subprocess(
        [*git_base, 'status', '--porcelain', '--', *_REPO_CLEAN_PATHS],
        'git status', source,
    ).stdout.strip()
    _require(not dirty, f'{source}: 対象定義の関連ファイルに未コミット差分があります: {dirty}')
    return commit


def _run_compat_cli(repo_root: Path, source: str, tasks_json_path: Path | None = None) -> dict:
    cmd = [sys.executable, str(repo_root / COMPAT_CLI_REL_PATH), str(repo_root / DEFINITIONS_REL_DIR)]
    if tasks_json_path is not None:
        cmd.extend(['--tasks', str(tasks_json_path)])
    proc = _run_subprocess(cmd, 'compat CLI', source)
    try:
        data = json.loads(proc.stdout, parse_constant=_reject_json_constant)
    except (json.JSONDecodeError, ValueError) as exc:
        raise ObjectDefinitionError(
            f'{source}: compat CLI の標準出力が不正な JSON です (exit_code={proc.returncode}): {exc}') from exc
    _require(isinstance(data, dict),
             f'{source}: compat CLI の出力は JSON オブジェクトで指定してください (exit_code={proc.returncode})')
    return data


def _validate_tasks_via_cli(repo_root: Path, rows, source: str) -> None:
    _require(isinstance(rows, list), f'{source}: タスク行は配列で指定してください')
    for index, row in enumerate(rows):
        _require(isinstance(row, dict), f'{source}: 行 {index}: タスク行は辞書で指定してください')

    tmp_path = None
    try:
        with NamedTemporaryFile(mode='w', encoding='utf-8', suffix='.json', delete=False) as tmp:
            tmp_path = Path(tmp.name)
            json.dump({'tasks': rows}, tmp, ensure_ascii=False, allow_nan=False)
        resp = _run_compat_cli(repo_root, source, tasks_json_path=tmp_path)
    except (OSError, TypeError, ValueError) as exc:
        raise ObjectDefinitionError(f'{source}: 一時タスク JSON を作成できません: {exc}') from exc
    finally:
        if tmp_path is not None:
            tmp_path.unlink(missing_ok=True)

    counts = resp.get('task_rows')
    _require(
        isinstance(counts, dict) and all(type(counts.get(k)) is int for k in ('total', 'legacy', 'explicit')),
        f'{source}: compat CLI 応答の task_rows 形式が不正です',
    )
    explicit = sum(1 for row in rows if 'type_id' in row)
    expected = {'total': len(rows), 'legacy': len(rows) - explicit, 'explicit': explicit}
    actual = {k: counts[k] for k in ('total', 'legacy', 'explicit')}
    _require(actual == expected, f'{source}: task_rows 件数が不一致です (expected={expected}, got={actual})')


def _parse_reference(ref, label: str, source: str, *, require_repo_fields: bool = False) -> dict:
    _require(isinstance(ref, dict), f'{source}: {label} は辞書で指定してください')
    _require(isinstance(ref.get('type_id'), str) and bool(ref['type_id']), f'{source}: {label}.type_id が不正です')
    _require(type(ref.get('schema_version')) is int, f'{source}: {label}.schema_version が不正です')
    version = ref.get('definition_version')
    _require(type(version) is int or (isinstance(version, str) and bool(version)),
             f'{source}: {label}.definition_version が不正です')
    _require(_is_hex64(ref.get('normalized_text_sha256')), f'{source}: {label}.normalized_text_sha256 が不正です')
    if require_repo_fields:
        for key in ('repository', 'index_path'):
            _require(isinstance(ref.get(key), str) and bool(ref[key]), f'{source}: {label}.{key} が不正です')
    return deepcopy(ref)


def _same_object_definition(actual, expected: dict) -> bool:
    if not isinstance(actual, dict) or set(actual.keys()) != set(expected.keys()):
        return False
    for key, expected_val in expected.items():
        actual_val = actual[key]
        if key == 'normalized_text_sha256':
            if not isinstance(actual_val, str) or actual_val.lower() != expected_val.lower():
                return False
        elif not _same_value(actual_val, expected_val):
            return False
    return True


def _parse_number_sequence(value, length: int, label: str, source: str) -> list[float]:
    _require(isinstance(value, (list, tuple)) and len(value) == length
             and all(_is_finite_number(v) for v in value),
             f'{source}: {label} は有限数{length}要素の配列で指定してください')
    return [float(v) for v in value]


def _parse_render_values(cpv: dict, source: str) -> dict:
    colors_raw = cpv.get('colors')
    _require(isinstance(colors_raw, dict) and all(isinstance(k, str) for k in colors_raw),
             f'{source}: current_path_values.colors が不正です')
    _require(set(colors_raw.keys()) == set(COLORS),
             f'{source}: 定義の色名集合が COLORS と一致しません '
             f'(got={sorted(colors_raw.keys())}, expected={sorted(COLORS)})')
    colors = {}
    for color in COLORS:
        rgb = _parse_number_sequence(
            colors_raw[color], 3, f'current_path_values.colors.{color}', source)
        _require(all(0.0 <= v <= 1.0 for v in rgb),
                 f'{source}: current_path_values.colors.{color} は 0〜1 で指定してください')
        colors[color] = tuple(rgb)

    half_extents = _parse_number_sequence(
        cpv.get('render_box_half_extents_m'), 3,
        'current_path_values.render_box_half_extents_m', source)
    _require(all(v > 0.0 for v in half_extents),
             f'{source}: render_box_half_extents_m は正値で指定してください')

    transform_raw = cpv.get('center_to_render_origin')
    _require(isinstance(transform_raw, dict),
             f'{source}: center_to_render_origin が辞書ではありません')
    translation = _parse_number_sequence(
        transform_raw.get('translation_m'), 3,
        'center_to_render_origin.translation_m', source)
    rotation = _parse_number_sequence(
        transform_raw.get('rotation_xyzw'), 4,
        'center_to_render_origin.rotation_xyzw', source)
    _require(math.isclose(math.sqrt(sum(v * v for v in rotation)), 1.0,
                          rel_tol=0.0, abs_tol=1e-6),
             f'{source}: center_to_render_origin.rotation_xyzw は正規化してください')
    scale = transform_raw.get('render_scale')
    _require(_is_finite_number(scale) and float(scale) > 0.0,
             f'{source}: center_to_render_origin.render_scale は正の有限数で指定してください')
    return {
        'colors': colors,
        'render_box_half_extents_m': tuple(half_extents),
        'center_to_render_origin': {
            'translation_m': translation,
            'rotation_xyzw': rotation,
            'render_scale': float(scale),
        },
    }


def _fetch_values_via_cli(repo_root: Path, commit: str, source: str):
    resp = _run_compat_cli(repo_root, source)
    legacy_ref = _parse_reference(resp.get('legacy_reference'), 'legacy_reference', source)
    prov_raw = resp.get('provenance')
    _require(isinstance(prov_raw, dict), f'{source}: provenance が辞書ではありません')
    obj_def = _parse_reference(
        prov_raw.get('object_definition'), 'provenance.object_definition', source, require_repo_fields=True)
    for key in IDENTITY_KEYS:
        _require(_same_value(obj_def[key], legacy_ref[key]),
                 f'{source}: provenance.object_definition.{key} が legacy_reference と一致しません')
    _require(obj_def['normalized_text_sha256'].lower() == legacy_ref['normalized_text_sha256'].lower(),
             f'{source}: provenance.object_definition.normalized_text_sha256 が legacy_reference と一致しません')

    cpv = resp.get('current_path_values')
    _require(isinstance(cpv, dict), f'{source}: current_path_values が辞書ではありません')
    heights_raw = cpv.get('rest_center_height_m')
    _require(isinstance(heights_raw, dict) and bool(heights_raw), f'{source}: rest_center_height_m が不正です')
    heights: dict[str, float] = {}
    for surface_id, height in heights_raw.items():
        _require(isinstance(surface_id, str) and bool(surface_id) and _is_finite_number(height),
                 f'{source}: rest_center_height_m[{surface_id!r}] の形式が不正です')
        heights[surface_id] = float(height)
    _require(DEFAULT_SURFACE_ID in heights, f'{source}: rest_center_height_m に {DEFAULT_SURFACE_ID!r} がありません')

    render_values = _parse_render_values(cpv, source)
    provenance = {'object_definition': obj_def, 'object_definition_repo_commit': commit}
    return legacy_ref, heights, provenance, render_values


def _check_row_reference(row: dict, legacy_ref: dict, source: str, index: int) -> None:
    if not any(key in row for key in (*IDENTITY_KEYS, 'normalized_text_sha256')):
        return
    for key in IDENTITY_KEYS:
        _require(key in row, f'{source}: 行 {index}: 定義参照の必須キー {key} がありません')
        _require(_same_value(row[key], legacy_ref[key]),
                 f'{source}: 行 {index}: 互換参照と異なる明示定義です '
                 f'({key}={row[key]!r}, expected={legacy_ref[key]!r})')
    if 'normalized_text_sha256' in row:
        digest = row['normalized_text_sha256']
        _require(_is_hex64(digest) and digest.lower() == legacy_ref['normalized_text_sha256'].lower(),
                 f'{source}: 行 {index}: normalized_text_sha256 が互換参照と一致しません')


def _parse_vec3(value, field_name: str, source: str, index: int, side: str) -> list[float]:
    _require(isinstance(value, (list, tuple)) and len(value) == 3 and all(_is_finite_number(v) for v in value),
             f'{source}: 行 {index} ({side}): {field_name} は有限数3要素の配列で指定してください')
    return [float(v) for v in value]


def _check_height_close(actual: float, expected: float, label: str, source: str, index: int, side: str) -> None:
    _require(math.isclose(actual, expected, rel_tol=0.0, abs_tol=_HEIGHT_TOL_M),
             f'{source}: 行 {index} ({side}): {label}={actual} が解決済み高さ {expected} と一致しません')


def _resolve_side(row: dict, side: str, heights: dict[str, float], source: str, index: int) -> tuple[str, float]:
    surface_key, height_key = f'{side}_surface_id', f'{side}_rest_center_height_m'
    if surface_key in row:
        surface_id = row[surface_key]
        _require(isinstance(surface_id, str) and bool(surface_id),
                 f'{source}: 行 {index} ({side}): {surface_key} は空でない文字列で指定してください')
    else:
        surface_id = DEFAULT_SURFACE_ID
    _require(surface_id in heights, f'{source}: 行 {index} ({side}): 未知の支持面 ID です: {surface_id!r}')
    expected_height = heights[surface_id]
    if height_key in row:
        fixed = row[height_key]
        _require(_is_finite_number(fixed), f'{source}: 行 {index} ({side}): {height_key} は有限数で指定してください')
        _check_height_close(float(fixed), expected_height, height_key, source, index, side)
    return surface_id, expected_height


def _attach_resolved_objects(rows: list[dict], legacy_ref: dict,
                             heights: dict[str, float], source: str) -> list[dict]:
    resolved_list = []
    for index, row in enumerate(rows):
        _check_row_reference(row, legacy_ref, source, index)
        _require(isinstance(row.get('color'), str) and row['color'] in COLORS,
                 f'{source}: 行 {index}: color が不正です: {row.get("color")!r}')
        if 'zone_color' in row:
            _require(isinstance(row['zone_color'], str) and row['zone_color'] in COLORS,
                     f'{source}: 行 {index}: zone_color が不正です: {row["zone_color"]!r}')
        if 'template_id' in row:
            _require(isinstance(row['template_id'], str), f'{source}: 行 {index}: template_id は文字列で指定してください')

        start_center = _parse_vec3(row.get('block_pos'), 'block_pos', source, index, 'start')
        start_surface_id, start_height = _resolve_side(row, 'start', heights, source, index)
        release_surface_id, release_height = _resolve_side(row, 'release', heights, source, index)
        _check_height_close(start_center[2], start_height, 'block_pos[2]', source, index, 'start')

        zone_center = None
        if 'zone_center_m' in row:
            zone_center = _parse_vec3(row['zone_center_m'], 'zone_center_m', source, index, 'release')
            _check_height_close(zone_center[2], release_height, 'zone_center_m[2]', source, index, 'release')

        resolved_list.append({
            'start_center_m': start_center,
            'start_rest_center_height_m': start_height,
            'release_rest_center_height_m': release_height,
            'zone_center_m': zone_center,
            'start_surface_id': start_surface_id,
            'release_surface_id': release_surface_id,
        })

    tasks = tasks_from_jsonable(rows)
    for task, resolved in zip(tasks, resolved_list):
        task[RESOLVED_OBJECT_KEY] = resolved
    return tasks


def _load_raw_rows(task_path, registry_entry, source: str) -> list:
    _require(task_path is not None or registry_entry is not None,
             'task_path または registry_entry のいずれかを指定してください')
    if registry_entry is not None:
        _require(isinstance(registry_entry, dict), f'{source}: registry_entry は辞書で指定してください')

    if task_path is not None:
        if registry_entry is not None:
            try:
                # 照合と生行の同一性を保つため、同じ読み取りのバイト列を使う。
                raw = Path(task_path).expanduser().read_bytes()
                verification = _verify_task_bytes(raw, registry_entry)
            except (OSError, KeyError, TypeError, ValueError) as exc:
                raise ObjectDefinitionError(f'{source}: 台帳照合に失敗しました: {exc}') from exc
            _require(bool(verification.get('ok')), f'{source}: 台帳照合が不一致です: {verification.get("reasons")}')
        try:
            text = (raw.decode('utf-8') if registry_entry is not None
                    else Path(task_path).expanduser().read_text(encoding='utf-8'))
            data = json.loads(text, parse_constant=_reject_json_constant)
        except (OSError, UnicodeDecodeError, json.JSONDecodeError, ValueError) as exc:
            raise ObjectDefinitionError(f'{source}: タスク JSON を読み込めません: {exc}') from exc
        _require(isinstance(data, dict) and isinstance(data.get('tasks'), list),
                 f'{source}: タスク JSON の tasks は配列で指定してください')
        return data['tasks']

    rows = registry_entry.get('rows')
    _require(isinstance(rows, list), f'{source}: registry_entry.rows は配列で指定してください')
    if 'count' in registry_entry:
        count = registry_entry['count']
        _require(type(count) is int and count == len(rows),
                 f'{source}: registry_entry.count ({count!r}) と rows 件数 ({len(rows)}) が一致しません')
    return rows


def load_resolved_tasks(*, task_path=None, registry_entry=None) -> tuple[list[dict], dict]:
    """タスクファイルまたは台帳エントリから外部定義を解決したタスク列と来歴を返す。"""
    source = _source_label(task_path, registry_entry)
    rows = _load_raw_rows(task_path, registry_entry, source)
    repo_root = _discover_repo_root(source)
    commit = _read_repo_commit(repo_root, source)
    _validate_tasks_via_cli(repo_root, rows, source)
    legacy_ref, heights, provenance, _ = _fetch_values_via_cli(repo_root, commit, source)
    if registry_entry is not None and 'object_definition' in registry_entry:
        _require(_same_object_definition(registry_entry['object_definition'], provenance['object_definition']),
                 f'{source}: 台帳エントリの object_definition が解決済み来歴と一致しません')
    return _attach_resolved_objects(rows, legacy_ref, heights, source), provenance


def load_generation_context() -> GenerationContext:
    """値取得モードを一度だけ呼び、生成セッション内の解決文脈を返す。"""
    source = 'generation_context'
    repo_root = _discover_repo_root(source)
    commit = _read_repo_commit(repo_root, source)
    legacy_ref, heights, provenance, _ = _fetch_values_via_cli(repo_root, commit, source)
    return GenerationContext(
        repo_root=repo_root,
        start_rest_center_height_m=heights[DEFAULT_SURFACE_ID],
        rest_center_height_m=dict(heights),
        legacy_reference=deepcopy(legacy_ref),
        provenance=deepcopy(provenance),
    )


def resolve_generated_tasks(rows, context: GenerationContext) -> list[dict]:
    """確定した生の生成行を一括検証し、文脈の解決値を各行へ添付する。"""
    source = 'generated_tasks'
    _require(isinstance(context, GenerationContext),
             f'{source}: context には load_generation_context() の戻り値を指定してください')
    _validate_tasks_via_cli(context.repo_root, rows, source)
    return _attach_resolved_objects(
        rows, context.legacy_reference, context.rest_center_height_m, source)


def load_render_context() -> RenderContext:
    """値取得モードを一度だけ呼び、描画セッション内の解決文脈を返す。"""
    source = 'render_context'
    repo_root = _discover_repo_root(source)
    commit = _read_repo_commit(repo_root, source)
    legacy_ref, heights, provenance, render_values = _fetch_values_via_cli(
        repo_root, commit, source)
    return RenderContext(
        repo_root=repo_root,
        colors=dict(render_values['colors']),
        render_box_half_extents_m=render_values['render_box_half_extents_m'],
        center_to_render_origin=deepcopy(render_values['center_to_render_origin']),
        rest_center_height_m=dict(heights),
        legacy_reference=deepcopy(legacy_ref),
        provenance=deepcopy(provenance),
    )
