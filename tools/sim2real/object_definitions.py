#!/usr/bin/env python3
"""スキーマ版1の対象定義を読み込み、水平支持面での静置中心高さを解決する。"""
import argparse
from copy import deepcopy
import json
import math
from pathlib import Path
import re
import sys

import yaml


UNIT_TOLERANCE = 1e-6
IDENTITY_KEYS = ('type_id', 'schema_version', 'definition_version')


class DefinitionError(ValueError):
    """対象定義、索引、または解決の入力が不正である。"""


def _mapping(value, path):
    if not isinstance(value, dict):
        raise DefinitionError(f'{path} は対応表で指定してください')


def _keys(value, path, required, optional=()):
    _mapping(value, path)
    for key in required:
        if key not in value:
            raise DefinitionError(f'{path}.{key} がありません')
    for key in value:
        if key not in required and key not in optional:
            raise DefinitionError(f'{path}.{key} は未知のキーです')


def _reject_null(value, path, ancestors=None):
    if value is None:
        raise DefinitionError(f'{path} に null は指定できません')
    if not isinstance(value, (dict, list, tuple, set)):
        return
    if ancestors is None:
        ancestors = set()
    if id(value) in ancestors:
        raise DefinitionError(f'{path} に循環参照があります')
    ancestors.add(id(value))
    if isinstance(value, dict):
        for key, child in value.items():
            child_path = f'{path}.{key}'
            _reject_null(key, child_path, ancestors)
            _reject_null(child, child_path, ancestors)
    else:
        for index, child in enumerate(value):
            _reject_null(child, f'{path}[{index}]', ancestors)
    ancestors.remove(id(value))


def _string(value, path):
    if not isinstance(value, str) or not value:
        raise DefinitionError(f'{path} は空でない文字列で指定してください')


def _version(value, path, allow_empty=False):
    if type(value) is int:
        return
    if isinstance(value, str) and (value or allow_empty):
        return
    raise DefinitionError(f'{path} は整数または文字列で指定してください')


def _schema_version(value, path):
    if type(value) is not int:
        raise DefinitionError(f'{path} は整数で指定してください')


def _number(value, path):
    if type(value) not in (int, float):
        raise DefinitionError(f'{path} は有限数で指定してください')
    try:
        if math.isfinite(value):
            return
    except OverflowError:
        pass
    raise DefinitionError(f'{path} は有限数で指定してください')


def _sequence(value, path):
    if not isinstance(value, (list, tuple)):
        raise DefinitionError(f'{path} は配列で指定してください')


def _vector(value, path, size, unit=False):
    _sequence(value, path)
    if len(value) != size:
        raise DefinitionError(f'{path} は {size} 要素で指定してください')
    for index, component in enumerate(value):
        _number(component, f'{path}[{index}]')
    if unit and abs(math.hypot(*value) - 1) > UNIT_TOLERANCE:
        raise DefinitionError(f'{path} のノルムは 1 でなければなりません')


def _sha256(value, path):
    if not isinstance(value, str) or re.fullmatch(r'[0-9a-fA-F]{64}', value) is None:
        raise DefinitionError(f'{path} は64桁の16進文字列で指定してください')


def _validate_render_asset(asset):
    path = 'render_asset'
    fields = ('asset_id', 'version', 'sha256')
    _keys(asset, path, ('kind',), fields)
    if asset['kind'] not in ('primitive', 'mesh'):
        raise DefinitionError('render_asset.kind は primitive または mesh を指定してください')
    if asset['kind'] == 'mesh':
        _keys(asset, path, ('kind', *fields))
    if 'asset_id' in asset:
        _string(asset['asset_id'], 'render_asset.asset_id')
    if 'version' in asset:
        _version(asset['version'], 'render_asset.version', allow_empty=True)
    if 'sha256' in asset:
        _sha256(asset['sha256'], 'render_asset.sha256')


def _surface_values(value, path):
    _mapping(value, path)
    for surface_id, height in value.items():
        if not isinstance(surface_id, str):
            raise DefinitionError(f'{path} の支持面 ID {surface_id!r} は文字列で指定してください')
        _number(height, f'{path}.{surface_id}')


def validate_definition(data):
    """対象定義を検証し、不正な項目があれば DefinitionError を送出する。"""
    # 仕様 §3.10 では physical_properties のキー候補と数値範囲が未確定のため、
    # 内部のキーや値の型は検証せず、定義全体に適用する明示的な null の検証のみ行う。
    _reject_null(data, '定義')
    _keys(
        data, '定義',
        (*IDENTITY_KEYS, 'shape', 'center_to_render_origin', 'rest_posture',
         'rest_center_height', 'render_asset', 'colors'),
        ('grasp_candidates', 'approach_directions', 'physical_properties', 'resolved'),
    )
    _string(data['type_id'], 'type_id')
    _schema_version(data['schema_version'], 'schema_version')
    if data['schema_version'] != 1:
        raise DefinitionError('schema_version は版1のみ対応しています')
    _version(data['definition_version'], 'definition_version')

    shape = data['shape']
    _keys(shape, 'shape', ('kind', 'dimensions_m'))
    if shape['kind'] != 'box':
        raise DefinitionError('shape.kind は box を指定してください')
    dimensions = shape['dimensions_m']
    _vector(dimensions, 'shape.dimensions_m', 3)
    for index, dimension in enumerate(dimensions):
        if dimension <= 0:
            raise DefinitionError(f'shape.dimensions_m[{index}] は正値で指定してください')

    transform = data['center_to_render_origin']
    _keys(transform, 'center_to_render_origin', ('translation_m', 'rotation_xyzw', 'render_scale'))
    _vector(transform['translation_m'], 'center_to_render_origin.translation_m', 3)
    _vector(transform['rotation_xyzw'], 'center_to_render_origin.rotation_xyzw', 4, unit=True)
    _number(transform['render_scale'], 'center_to_render_origin.render_scale')

    posture = data['rest_posture']
    _keys(posture, 'rest_posture', ('rotation_xyzw',))
    _vector(posture['rotation_xyzw'], 'rest_posture.rotation_xyzw', 4, unit=True)
    height = data['rest_center_height']
    _keys(height, 'rest_center_height', ('rule',))
    if height['rule'] != 'support_surface_normal_distance':
        raise DefinitionError('rest_center_height.rule は support_surface_normal_distance を指定してください')

    _validate_render_asset(data['render_asset'])
    colors = data['colors']
    _mapping(colors, 'colors')
    if not colors:
        raise DefinitionError('colors には色を1つ以上指定してください')
    for name, rgb in colors.items():
        if not isinstance(name, str):
            raise DefinitionError(f'colors の色名 {name!r} は文字列で指定してください')
        _vector(rgb, f'colors.{name}', 3)
        for index, component in enumerate(rgb):
            if not 0 <= component <= 1:
                raise DefinitionError(f'colors.{name}[{index}] は 0〜1 で指定してください')

    for key in ('grasp_candidates', 'approach_directions'):
        if key in data:
            _sequence(data[key], key)
            for index, vector in enumerate(data[key]):
                _vector(vector, f'{key}[{index}]', 3, unit=(key == 'approach_directions'))

    if 'resolved' in data:
        resolved = data['resolved']
        _keys(resolved, 'resolved', ('rest_center_height_m',))
        _surface_values(resolved['rest_center_height_m'], 'resolved.rest_center_height_m')


def _load_yaml(path):
    try:
        with Path(path).open(encoding='utf-8') as stream:
            return yaml.safe_load(stream)
    except (OSError, UnicodeError, yaml.YAMLError, ValueError) as exc:
        raise DefinitionError(f'YAML を読み込めません: {path}') from exc


def load_definition(path):
    """YAML ファイルから対象定義を読み込み、検証して返す。"""
    data = _load_yaml(path)
    validate_definition(data)
    return data


def _relative_path(value, path):
    _string(value, path)
    if Path(value).is_absolute() or '..' in Path(value).parts or '\x00' in value:
        raise DefinitionError(f'{path} はリポジトリ内の相対パスで指定してください')


def load_index(path):
    """索引 YAML を読み込み、項目と登録の重複を検証して返す。"""
    index = _load_yaml(path)
    _reject_null(index, '索引')
    _keys(index, '索引', ('schema_documents', 'definitions'))

    _sequence(index['schema_documents'], 'schema_documents')
    schemas = set()
    for position, entry in enumerate(index['schema_documents']):
        field = f'schema_documents[{position}]'
        _keys(entry, field, ('schema_version', 'path'))
        version = entry['schema_version']
        _schema_version(version, f'{field}.schema_version')
        _relative_path(entry['path'], f'{field}.path')
        if version in schemas:
            raise DefinitionError(f'{field}.schema_version の登録が重複しています')
        schemas.add(version)

    _sequence(index['definitions'], 'definitions')
    identities = set()
    for position, entry in enumerate(index['definitions']):
        field = f'definitions[{position}]'
        _keys(entry, field, (*IDENTITY_KEYS, 'normalized_text_sha256', 'path'))
        _string(entry['type_id'], f'{field}.type_id')
        _schema_version(entry['schema_version'], f'{field}.schema_version')
        _version(entry['definition_version'], f'{field}.definition_version')
        _sha256(entry['normalized_text_sha256'], f'{field}.normalized_text_sha256')
        _relative_path(entry['path'], f'{field}.path')
        if entry['schema_version'] not in schemas:
            raise DefinitionError(f'{field}.schema_version に対応する仕様文書の登録がありません')
        identity = tuple(entry[key] for key in IDENTITY_KEYS)
        if identity in identities:
            raise DefinitionError(f'{field} の型式 ID と版の組が重複しています')
        identities.add(identity)

    return index


def load_registered_definition(definitions_dir, type_id, schema_version=None, definition_version=None):
    """索引から型式と版に一致する定義を読み込む。複数候補には版の指定が必要。"""
    _string(type_id, 'type_id')
    if schema_version is not None:
        _schema_version(schema_version, 'schema_version')
    if definition_version is not None:
        _version(definition_version, 'definition_version')

    directory = Path(definitions_dir)
    index = load_index(directory / 'index.yaml')
    matches = [
        entry for entry in index['definitions']
        if entry['type_id'] == type_id
        and (schema_version is None or entry['schema_version'] == schema_version)
        and (definition_version is None or entry['definition_version'] == definition_version)
    ]
    if not matches:
        raise DefinitionError(
            f'索引に一致する登録がありません: type_id={type_id!r}, '
            f'schema_version={schema_version!r}, definition_version={definition_version!r}'
        )
    if len(matches) != 1:
        raise DefinitionError(f'type_id={type_id!r} の登録が複数あります。版を指定してください')

    entry = matches[0]
    # 索引のパスは object_definitions/ を含むリポジトリ相対パス。
    path = directory.parent / entry['path']
    definition = load_definition(path)
    for key in IDENTITY_KEYS:
        if definition[key] != entry[key]:
            raise DefinitionError(f'{path} の {key} が索引と一致しません')
    return definition


def _merge(base, overrides):
    result = deepcopy(base)
    for key, value in overrides.items():
        if isinstance(result.get(key), dict) and isinstance(value, dict):
            result[key] = _merge(result[key], value)
        else:
            result[key] = deepcopy(value)
    return result


def apply_overrides(definition, overrides):
    """対応表を再帰的に差し替え、検証済みのコピーを返す。"""
    _mapping(definition, '定義')
    _mapping(overrides, '差し替え')
    _reject_null(overrides, '差し替え')
    result = _merge(definition, overrides)
    validate_definition(result)
    return result


def _box_half_height(definition):
    quaternion = definition['rest_posture']['rotation_xyzw']
    norm = math.hypot(*quaternion)
    x, y, z, w = (component / norm for component in quaternion)
    # 回転行列の z 行で、箱の各軸を支持面法線に射影する。
    normal = (2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y))
    return sum(abs(projection) * (dimension / 2)
               for projection, dimension in zip(normal, definition['shape']['dimensions_m']))


def rest_center_height_m(definition, surface_z_m):
    """水平支持面の原点 z に、静置姿勢での箱の z 半幅を加える。"""
    validate_definition(definition)
    _number(surface_z_m, 'surface_z_m')
    height = surface_z_m + _box_half_height(definition)
    _number(height, 'rest_center_height_m')
    return height


def resolve_definition(definition, support_surfaces):
    """支持面別の静置中心高さを更新した対象定義のコピーを返す。"""
    validate_definition(definition)
    _surface_values(support_surfaces, 'support_surfaces')
    result = deepcopy(definition)
    resolved = result.setdefault('resolved', {}).copy()
    heights = resolved.get('rest_center_height_m', {}).copy()
    half_height = _box_half_height(definition)
    for surface_id, z in support_surfaces.items():
        height = z + half_height
        _number(height, f'resolved.rest_center_height_m.{surface_id}')
        heights[surface_id] = height
    resolved['rest_center_height_m'] = heights
    result['resolved'] = resolved
    return result


def main(argv=None):
    """登録済みの対象定義を解決し、JSON として標準出力へ書く。"""
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('definitions_dir', type=Path, help='索引のあるディレクトリ')
    parser.add_argument('type_id', help='対象の型式 ID')
    parser.add_argument('--surface', metavar='ID=Z', action='append', default=[],
                        help='支持面 ID と面原点 z [m]。複数指定可')
    args = parser.parse_args(argv)
    surfaces = {}
    for raw in args.surface:
        surface_id, separator, z = raw.partition('=')
        if not surface_id or not separator:
            parser.error(f'--surface は ID=Z で指定してください: {raw!r}')
        try:
            surfaces[surface_id] = float(z)
        except ValueError:
            parser.error(f'--surface の Z は数値で指定してください: {raw!r}')

    try:
        definition = load_registered_definition(args.definitions_dir, args.type_id)
        result = resolve_definition(definition, surfaces)
        output = json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False)
    except DefinitionError as exc:
        parser.error(str(exc))
    except (TypeError, ValueError) as exc:
        parser.error(f'解決済み定義を JSON に変換できません: {exc}')
    print(output)
    return 0


if __name__ == '__main__':
    sys.exit(main())
