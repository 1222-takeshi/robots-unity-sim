#!/usr/bin/env python3
"""解決済みプロファイルの JSON ダンプをキー単位で比較する。

使い方:
    diff_profile_dumps.py <旧ダンプ.json> <新ダンプ.json>

両ダンプのハッシュと差分を標準出力に表示する。
終了コードは差分なしが 0、差分ありが 1、入力エラーが 2。
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import sys


def _format(value):
    """profile.py の _format と同じ規則で値を整形する。"""
    if isinstance(value, str):
        return value
    if type(value) is int:
        return str(value)
    if isinstance(value, float) and math.isfinite(value):
        if value.is_integer() and abs(value) < 1e15:
            return str(int(value))
        return repr(value)
    raise ValueError('値には文字列・整数・有限の浮動小数のみ指定できます')


def _unique_object(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise ValueError(f'JSON オブジェクト内でキーが重複しています: {key!r}')
        result[key] = value
    return result


def _invalid_constant(token):
    raise ValueError(f'JSON で無効な数値です: {token}')


def load_dump(path):
    """JSON を読み込み、パスから整形済みの値への辞書を出現順で返す。"""
    with path.open(encoding='utf-8') as stream:
        dump = json.load(stream, object_pairs_hook=_unique_object,
                         parse_constant=_invalid_constant)
    if not isinstance(dump, dict):
        raise ValueError('ダンプの最上位は JSON オブジェクトである必要があります')

    flattened = {}

    def flatten(obj, prefix):
        for key, value in obj.items():
            path = prefix + key
            if isinstance(value, dict) and value:
                flatten(value, path + '.')
                continue
            if path in flattened:
                raise ValueError(f'平坦化後のパスが重複しています: {path!r}')
            try:
                flattened[path] = _format(value)
            except ValueError as error:
                raise ValueError(f'{path!r}: {error}') from error

    flatten(dump, '')
    return flattened


def profile_hash(dump):
    """出現順を用い、profile.py の profile_hash と同じ方式で算出する。
    ハッシュは入力のキー出現順で計算するため、正本の profile_hash と一致するのは、正規化順（DEFAULTS 順）で生成されたダンプに対してである。
    """
    canonical = '\n'.join(f'{key}={value}' for key, value in dump.items())
    return hashlib.sha256(canonical.encode('utf-8')).hexdigest()[:12]


def compare_dumps(old, new):
    """整形済みダンプの追加・削除パスと変更前後の値を返す。"""
    added = [key for key in new if key not in old]
    removed = [key for key in old if key not in new]
    changed = [(key, old[key], value) for key, value in new.items()
               if key in old and old[key] != value]
    return added, removed, changed


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('old', type=Path, help='旧ダンプの JSON ファイル')
    parser.add_argument('new', type=Path, help='新ダンプの JSON ファイル')
    args = parser.parse_args(argv)

    dumps = []
    hashes = []
    for path in (args.old, args.new):
        try:
            dump = load_dump(path)
            hashes.append(profile_hash(dump))
            dumps.append(dump)
        except (OSError, ValueError, RecursionError) as error:
            print(f'{path}: {error}', file=sys.stderr)
            return 2

    added, removed, changed = compare_dumps(*dumps)
    print(f'旧ダンプのハッシュ: {hashes[0]}')
    print(f'新ダンプのハッシュ: {hashes[1]}')
    print('追加:')
    for key in added:
        print(f'  {key}')
    print('削除:')
    for key in removed:
        print(f'  {key}')
    print('変更:')
    for key, old_value, new_value in changed:
        print(f'  {key}: {old_value} → {new_value}')
    if added or removed or changed:
        return 1
    print('差分なし')
    return 0


if __name__ == '__main__':
    sys.exit(main())
