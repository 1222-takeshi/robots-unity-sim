"""全状態記録に結びつく画像参照の実体の保存と読み戻し照合。

推論観測時と行動直後の参照（``observation_image_ref`` /
``post_action_image_ref``）について、呼び出し側が明示した不透明な
バイト列だけを保存し、記録の指紋と参照ごとの指紋・バイト数で
読み戻しを照合する。採番方式（連番・接頭辞・桁数）と画像形式
（拡張子を含む）は決めず、参照文字列とバイト列は呼び出し側の
明示のまま扱う。参照の一意性も課さないため、ステップ間の共有や
観測と行動直後の共有は可能で、保証するのは1参照=1実体だけである。
バイト列がその状態の描画であることは検証しない。ゲート
プロファイルは記録側の既存検証に任せ、ここでは解釈しない。
"""

from collections.abc import Mapping
import hashlib
import os
from pathlib import Path
import re
import shutil
import stat
import unicodedata

from .exclusion_manifest import _require, _strict_json_loads
from .rollout_record import validate_record
from .run_manifest import canonical_json_bytes

SCHEMA_VERSION = 1
MANIFEST_NAME = 'rollout_image_manifest.json'
_MANIFEST_KEYS = {'schema_version', 'task_id', 'record_sha256', 'images'}
_ENTRY_KEYS = {'sha256', 'size_bytes'}


def _fold(ref):
    # 大文字小文字や正規化の違いを区別しないファイルシステムでも
    # 衝突しないよう、衝突検査だけは畳んだ形で比べる。
    return unicodedata.normalize('NFC', ref).casefold()


def _safe_reference(ref):
    _require(isinstance(ref, str) and ref, '画像参照は非空文字列が必要です')
    _require(not ref.startswith('/') and '\\' not in ref
             and not any(ord(c) < 32 or ord(c) == 127 for c in ref),
             f'画像参照が安全な相対パスではありません: {ref!r}')
    _require(all(part not in ('', '.', '..') for part in ref.split('/')),
             f'画像参照に空・.・.. の要素があります: {ref!r}')
    _require(_fold(ref) != _fold(MANIFEST_NAME),
             f'画像参照がマニフェスト名と衝突します: {ref!r}')


def _references(record):
    refs = set()
    for step in record['steps']:
        refs.add(step['observation_image_ref'])
        if step['post_action_image_ref'] is not None:
            refs.add(step['post_action_image_ref'])
    for ref in refs:
        _safe_reference(ref)
    folded = [_fold(ref) for ref in refs]
    dirs = set()
    for ref in refs:
        parts = ref.split('/')
        dirs.update('/'.join(parts[:i]) for i in range(1, len(parts)))
    folded_dirs = [_fold(d) for d in dirs]
    _require(len(set(folded)) == len(folded)
             and len(set(folded_dirs)) == len(folded_dirs)
             and not set(folded_dirs) & (set(folded) | {_fold(MANIFEST_NAME)}),
             '画像参照や親ディレクトリがファイルシステム上で衝突します')
    return refs


def _record_sha256(record):
    return hashlib.sha256(canonical_json_bytes(record)).hexdigest()


def _digest(value):
    _require(isinstance(value, str) and re.fullmatch(r'[0-9a-f]{64}', value),
             'SHA-256 は64桁の小文字16進が必要です')
    return value


def save_rollout_images(directory, record, images):
    """記録の全参照に対応するバイト列を新規ディレクトリへ保存する。

    ``images`` は呼び出し側が明示する「参照→バイト列」対応で、
    キーは記録中の参照集合（None を除き、共有参照は1つに畳む）と
    過不足なく一致し、各値は空でないバイト列が必要である。全検証を
    ディレクトリ作成前に済ませるため、検証失敗では何も残らない。
    既存のディレクトリ・ファイルは上書きせず FileExistsError とし、
    親ディレクトリは作らない（残骸の範囲を保存先だけに限るため）。
    版つきマニフェスト（記録の正規化JSONの SHA-256、task_id、
    参照ごとの SHA-256 とバイト数）は実体の後に最後に書く。
    """
    record = validate_record(record)
    refs = _references(record)
    _require(isinstance(images, Mapping), 'images は参照とバイト列の対応が必要です')
    _require(set(images) == refs, '画像参照の対応に過不足があります')
    payloads = {}
    for ref in refs:
        value = images[ref]
        _require(isinstance(value, (bytes, bytearray)) and value,
                 f'画像実体は空でないバイト列が必要です: {ref!r}')
        payloads[ref] = bytes(value)
    manifest = canonical_json_bytes({
        'schema_version': SCHEMA_VERSION,
        'task_id': record['task_id'],
        'record_sha256': _record_sha256(record),
        'images': {ref: {'sha256': hashlib.sha256(payloads[ref]).hexdigest(),
                         'size_bytes': len(payloads[ref])} for ref in sorted(refs)},
    })
    directory = Path(directory)
    directory.mkdir()
    try:
        for ref in sorted(refs):
            target = directory / ref
            target.parent.mkdir(parents=True, exist_ok=True)
            with target.open('xb') as stream:
                stream.write(payloads[ref])
        with (directory / MANIFEST_NAME).open('xb') as stream:
            stream.write(manifest)
    except BaseException:
        # 自分が作ったディレクトリだけを片付け、再試行を詰まらせない。
        shutil.rmtree(directory, ignore_errors=True)
        raise


def _inventory(directory, refs):
    files, dirs = set(), set()
    for current, dirnames, filenames in os.walk(directory):
        for names, check in ((dirnames, stat.S_ISDIR), (filenames, stat.S_ISREG)):
            for name in names:
                _require(check(os.lstat(Path(current) / name).st_mode),
                         '通常のファイル・ディレクトリ以外は受け付けません')
        relative = Path(current).relative_to(directory)
        dirs.update((relative / name).as_posix() for name in dirnames)
        files.update((relative / name).as_posix() for name in filenames)
    expected_dirs = set()
    for ref in refs:
        parts = ref.split('/')
        expected_dirs.update('/'.join(parts[:i]) for i in range(1, len(parts)))
    _require(files == refs | {MANIFEST_NAME} and dirs == expected_dirs,
             '保存先のファイル・ディレクトリに過不足があります')


def _validated_manifest(directory, record, refs):
    data = _strict_json_loads((directory / MANIFEST_NAME).read_bytes())
    _require(isinstance(data, dict) and data.keys() == _MANIFEST_KEYS,
             'マニフェストのキーに過不足があります')
    _require(type(data['schema_version']) is int
             and data['schema_version'] == SCHEMA_VERSION,
             '未対応のマニフェストの版です')
    _require(data['task_id'] == record['task_id'], 'task_id が記録と不一致です')
    _require(_digest(data['record_sha256']) == _record_sha256(record),
             '記録の指紋がマニフェストと不一致です')
    entries = data['images']
    _require(isinstance(entries, dict) and set(entries) == refs,
             'マニフェストの画像参照に過不足があります')
    for ref, entry in entries.items():
        _require(isinstance(entry, dict) and entry.keys() == _ENTRY_KEYS,
                 f'マニフェスト項目のキーに過不足があります: {ref!r}')
        _digest(entry['sha256'])
        _require(type(entry['size_bytes']) is int and entry['size_bytes'] > 0,
                 f'バイト数は正の整数が必要です: {ref!r}')
    return entries


def load_rollout_images(directory, record):
    """保存済みの実体を記録とマニフェストへ照合して返す。

    記録は再検証し、参照の安全検査をファイル読み取り前に行う。
    マニフェストは厳密JSON（重複キー・非有限値の拒否）で読み、
    版・task_id・記録指紋・参照集合の過不足なし、全ファイルの
    SHA-256 とバイト数の再計算、余分なファイル・ディレクトリ・
    シンボリックリンクの不在を検査して「参照→バイト列」を返す。
    """
    record = validate_record(record)
    refs = _references(record)
    directory = Path(directory)
    _require(directory.is_dir() and not directory.is_symlink(),
             '保存先ディレクトリがありません')
    _inventory(directory, refs)
    entries = _validated_manifest(directory, record, refs)
    payloads = {}
    for ref in sorted(refs):
        value = (directory / ref).read_bytes()
        _require(len(value) == entries[ref]['size_bytes']
                 and hashlib.sha256(value).hexdigest() == entries[ref]['sha256'],
                 f'画像実体がマニフェストと不一致です: {ref!r}')
        payloads[ref] = value
    return payloads
