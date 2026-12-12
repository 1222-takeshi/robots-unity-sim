"""基準型式の外部定義化と旧タスクの互換解決の受け口。

docs/sim2real/object_definition_schema.md の §6・§7・§9 を正本とする。
定義参照のない旧タスクを解決し、台帳に記録する来歴の形と、
解決値をタスク行に埋め込むときの丸めを提供する。
"""

import argparse
from copy import deepcopy
from decimal import ROUND_HALF_UP, Decimal, DecimalException, localcontext
import json
import math
from pathlib import Path
import re
import sys

from normalize_object_definition import content_hash
from object_definitions import DefinitionError, load_registered_definition


LEGACY_OBJECT_REFERENCE = {
    'type_id': 'block_cube_40',
    'schema_version': 1,
    'definition_version': 1,
    'normalized_text_sha256': '576b66a6df9caa1fdbb7ce7cda04ece97cab59c9069383ff0e30a46863c9a7c4',
    'repository': '1222-takeshi/robots-unity-sim-public',
    'index_path': 'object_definitions/index.yaml',
}
DEFINITION_IDENTITY_KEYS = ('type_id', 'schema_version', 'definition_version')


def legacy_object_reference():
    """旧タスクの互換先となる固定参照のコピーを返す。"""
    return deepcopy(LEGACY_OBJECT_REFERENCE)


def task_row_reference(row):
    """タスク行の定義参照を検証し、参照キーがない旧タスク行では None を返す。"""
    if not isinstance(row, dict):
        raise DefinitionError('タスク行は辞書で指定してください')
    reference = {key: row[key] for key in DEFINITION_IDENTITY_KEYS if key in row}
    has_digest = 'normalized_text_sha256' in row
    if not reference and not has_digest:
        return None
    if len(reference) != len(DEFINITION_IDENTITY_KEYS):
        raise DefinitionError('定義参照には type_id、schema_version、definition_version が必要です')

    if not isinstance(reference['type_id'], str) or not reference['type_id']:
        raise DefinitionError('type_id は空でない文字列で指定してください')
    if type(reference['schema_version']) is not int:
        raise DefinitionError('schema_version は整数で指定してください')
    version = reference['definition_version']
    if type(version) is not int and not (isinstance(version, str) and version):
        raise DefinitionError('definition_version は整数または空でない文字列で指定してください')
    if has_digest:
        digest = row['normalized_text_sha256']
        if not isinstance(digest, str) or re.fullmatch(r'[0-9a-fA-F]{64}', digest) is None:
            raise DefinitionError('normalized_text_sha256 は64桁の16進文字列で指定してください')
        reference['normalized_text_sha256'] = digest
    return reference


def resolve_task_reference(row, definitions_dir):
    """タスク行の参照から登録済み定義を読み込み、内容ハッシュを照合する。"""
    reference = task_row_reference(row)
    if reference is None:
        reference = legacy_object_reference()
    identity = {key: reference[key] for key in DEFINITION_IDENTITY_KEYS}
    definition = load_registered_definition(definitions_dir, **identity)
    digest = content_hash(definition)
    expected_digest = reference.setdefault('normalized_text_sha256', digest)
    if expected_digest.lower() != digest:
        raise DefinitionError('normalized_text_sha256 が登録済み定義の内容ハッシュと一致しません')
    return {'reference': reference, 'definition': definition}


def load_legacy_definition(definitions_dir):
    """互換先の固定参照のハッシュを照合し、定義を返す。"""
    return resolve_task_reference({}, definitions_dir)['definition']


def current_path_values(definition):
    """解決済み定義から現行経路で使う寸法、静置中心、色、描画原点を取り出す。"""
    if 'resolved' not in definition:
        raise DefinitionError('現行経路の値には解決済み定義の resolved が必要です')
    dimensions = definition['shape']['dimensions_m']
    return {
        'dimensions_m': dimensions,
        'render_box_half_extents_m': [dimension / 2 for dimension in dimensions],
        'rest_center_height_m': definition['resolved']['rest_center_height_m'],
        'colors': definition['colors'],
        'center_to_render_origin': definition['center_to_render_origin'],
    }


def round_for_task_row(value):
    """静置中心 z などをタスク行の JSON に埋め込むため、正規化と同じ丸めを適用する（§4.2）。"""
    try:
        number = Decimal(str(value))
        if not number.is_finite():
            raise DefinitionError(f'有限の数値を指定してください: {value!r}')
        with localcontext() as context:
            # 最大の有限 float も小数第6位まで丸められる精度を確保する。
            context.prec = 400
            rounded = number.quantize(Decimal('0.000001'), rounding=ROUND_HALF_UP)
    except DecimalException as exc:
        raise DefinitionError(f'小数第6位に丸められません: {value!r}') from exc
    result = float(rounded.copy_abs() if rounded.is_zero() else rounded)
    if not math.isfinite(result):
        raise DefinitionError(f'有限の float に変換できません: {value!r}')
    return result


def provenance_record(reference):
    """台帳に保存する定義の版、内容ハッシュ、索引の参照先を返す（§9）。"""
    definition_reference = task_row_reference(reference)
    if definition_reference is None or 'normalized_text_sha256' not in definition_reference:
        raise DefinitionError('来歴には定義参照と全64桁の normalized_text_sha256 が必要です')
    for key in ('repository', 'index_path'):
        definition_reference[key] = LEGACY_OBJECT_REFERENCE[key]
    return {'object_definition': definition_reference}


def main(argv=None):
    """互換先の定義と、指定された場合はタスク行の参照解決件数を出力する。"""
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('definitions_dir', type=Path, help='索引のあるディレクトリ')
    parser.add_argument('--tasks', type=Path, help='タスク JSON のパス')
    args = parser.parse_args(argv)

    try:
        legacy = resolve_task_reference({}, args.definitions_dir)
        result = {
            'legacy_reference': legacy['reference'],
            'provenance': provenance_record(legacy['reference']),
            'current_path_values': current_path_values(legacy['definition']),
        }
        if args.tasks is not None:
            tasks = json.loads(args.tasks.read_text(encoding='utf-8'))
            if not isinstance(tasks, dict) or not isinstance(tasks.get('tasks'), list):
                raise DefinitionError('タスク JSON の tasks は配列で指定してください')
            counts = {'total': len(tasks['tasks']), 'legacy': 0, 'explicit': 0}
            for row in tasks['tasks']:
                resolve_task_reference(row, args.definitions_dir)
                kind = 'explicit' if 'type_id' in row else 'legacy'
                counts[kind] += 1
            result['task_rows'] = counts
        output = json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False)
    except (OSError, TypeError, ValueError) as exc:
        parser.error(str(exc))
    print(output)
    return 0


if __name__ == '__main__':
    sys.exit(main())
