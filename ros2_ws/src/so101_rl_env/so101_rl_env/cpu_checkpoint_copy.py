"""チェックポイントの CPU コピーを作る変換部品（readiness の認定ではない）。

学習の完走、必須構成、登録済み原本との対応、観測・統計の確認は
呼び出し側の責務であり、ここでは行わない。生成記録も書かないため、
出力は既存の ``verify_readiness`` が受理する目録そのものになる。
"""

from decimal import Decimal
import json
import os
from pathlib import Path
import re
import shutil
import stat
import tempfile

from .run_manifest import verify_readiness


_CONFIG = "config.json"
_RECEIVED = "config.json.as_received"
_SPACE = re.compile(r"[ \t\r\n]*")


class CpuCopyError(ValueError):
    """CPU コピーを作れない入力や照合結果を表す。"""


def _reject_constant(value):
    raise CpuCopyError(f"有限でない JSON の値です: {value}")


def _unique_object(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise CpuCopyError(f"JSON のキーが重複しています: {key!r}")
        result[key] = value
    return result


_DECODER = json.JSONDecoder(
    parse_constant=_reject_constant, parse_float=Decimal,
    object_pairs_hook=_unique_object,
)


def _cpu_config(original):
    """トップレベルの device の値トークンだけを cpu に置き換えたバイト列を返す。"""
    try:
        content = original.decode("utf-8")
        config = _DECODER.decode(content)
    except (UnicodeDecodeError, json.JSONDecodeError) as error:
        raise CpuCopyError(f"config.json を JSON として読めません: {error}") from error
    if not isinstance(config, dict):
        raise CpuCopyError("config.json はオブジェクトである必要があります")
    device = config.get("device")
    if not isinstance(device, str) or not re.fullmatch(r"cuda(?::[0-9]+)?", device):
        raise CpuCopyError(f"対象外の device です: {device!r}")

    cursor = _SPACE.match(content).end() + 1
    while True:
        key, key_end = _DECODER.raw_decode(content, _SPACE.match(content, cursor).end())
        start = _SPACE.match(content, _SPACE.match(content, key_end).end() + 1).end()
        _, end = _DECODER.raw_decode(content, start)
        if key == "device":
            updated = content[:start] + '"cpu"' + content[end:]
            if _DECODER.decode(updated) != {**config, "device": "cpu"}:
                raise CpuCopyError("device 以外の設定が変わっています")
            return updated.encode("utf-8")
        cursor = _SPACE.match(content, end).end() + 1


def _inventory(root):
    """通常ファイルとディレクトリの相対パスを列挙し、それ以外を拒否する。"""
    files, directories = [], []

    def scan(directory):
        for path in sorted(directory.iterdir()):
            relative = path.relative_to(root).as_posix()
            mode = path.lstat().st_mode
            if stat.S_ISDIR(mode):
                directories.append(relative)
                scan(path)
            elif stat.S_ISREG(mode):
                files.append(relative)
            else:
                raise CpuCopyError(f"シンボリックリンクまたは非通常ファイルです: {path}")

    if not stat.S_ISDIR(root.lstat().st_mode):
        raise CpuCopyError(f"ディレクトリではありません: {root}")
    scan(root)
    return sorted(files), sorted(directories)


def _resolved(path):
    """親まで解決し、末尾の名前は lstat で見るためそのまま残す。

    末尾 ``..`` だけは畳む。親を解決した後なら親の親がその実体であり、
    残すと ``src/sub/..`` が ``src`` と字面で一致せず包含判定を回避する。
    名前そのものは残すため、ルートのシンボリックリンク拒否は変わらない。
    """
    path = Path(path)
    parent = path.parent.resolve(strict=True)
    return parent.parent if path.name == ".." else parent / path.name


def _destination_inside_source(source, destination):
    """出力先の既存祖先のどれかが原本そのものかを同一性で見る。

    大文字小文字を区別しない環境の ``SRC/inner`` のように、字面が
    原本と異なる別名経由の配置は字面の包含判定では拾えない。
    出力先の親までは解決済みで実在するため、祖先は全て既存である。
    原本が無い場合は同一性を確認できず、後段の列挙でそのまま失敗する。
    """
    for ancestor in destination.parents:
        try:
            if os.path.samefile(source, ancestor):
                return True
        except OSError:
            continue
    return False


def copy_checkpoint_with_cpu_device(source, destination):
    """原本の全通常ファイルを複製し、device だけを cpu にしたコピーを公開する。

    原設定は ``config.json.as_received`` にバイト単位で保存し、それ以外の
    ファイルは足さない。staging で既存の ``verify_readiness`` の照合が
    通った場合のみ rename で公開し、失敗時は出力先を残さない。学習の
    完走・必須構成・登録済み原本との対応・観測と統計は呼び出し側の責務で、
    本関数の成功は readiness の認定を意味しない。
    """
    source, destination = _resolved(source), _resolved(destination)
    if os.path.lexists(destination):
        raise CpuCopyError(f"出力先が既にあります: {destination}")
    if (source == destination or source in destination.parents
            or _destination_inside_source(source, destination)):
        raise CpuCopyError("出力先は原本の外である必要があります")
    files, directories = _inventory(source)
    if _CONFIG not in files:
        raise CpuCopyError("config.json がありません")
    if _RECEIVED in files or _RECEIVED in directories:
        raise CpuCopyError(f"予約名が原本にあります: {_RECEIVED}")
    original = (source / _CONFIG).read_bytes()
    updated = _cpu_config(original)

    # 出力名を含めると長い出力名で名前長制限を超えるため、固定の短い名にする。
    staging = Path(tempfile.mkdtemp(
        prefix=".cpu-copy.", suffix=".staging", dir=destination.parent))
    try:
        for name in directories:
            (staging / name).mkdir()
        for name in files:
            if name != _CONFIG:
                shutil.copyfile(source / name, staging / name)
        (staging / _RECEIVED).write_bytes(original)
        (staging / _CONFIG).write_bytes(updated)
        verification = verify_readiness(source, staging)
        if not verification["ok"]:
            raise CpuCopyError("readiness 照合: " + ", ".join(verification["reasons"]))
        if os.path.lexists(destination):
            raise CpuCopyError(f"出力先が既にあります: {destination}")
        os.rename(staging, destination)
    except BaseException:
        shutil.rmtree(staging, ignore_errors=True)
        raise
    return destination
