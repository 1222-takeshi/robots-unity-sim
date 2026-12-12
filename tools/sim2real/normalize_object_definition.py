#!/usr/bin/env python3
"""解決済み対象定義の正規化テキスト生成と内容ハッシュ（SHA-256）算出。

仕様の正本は docs/sim2real/object_definition_schema.md（スキーマ版1）の §4。
入力は解決済みの定義であることを前提とする。既定値の適用・解決とスキーマ検証は
本モジュールでは行わない（正規化テキストに書き表せない値だけを ValueError にする）。

使い方:
    python3 normalize_object_definition.py <定義.yaml>          # SHA-256 を出力
    python3 normalize_object_definition.py <定義.yaml> --text   # 正規化テキストを出力
"""

import argparse
import hashlib
import json
import re
import sys
from decimal import ROUND_HALF_UP, Decimal, localcontext

import yaml

# 引用符なしで書ける識別子状の文字列（§4.1）
_BARE_STRING = re.compile(r"[a-z0-9_.\-]+")

# 整数を整数のまま書くトップレベルのキー（§4.1）。他の数値はすべて実数型。
_INTEGER_KEYS = ("schema_version", "definition_version")

_REAL_QUANTUM = Decimal("0.000001")
# float の最大値（約 1.8e308）でも小数第6位まで quantize できる桁数
_DECIMAL_PRECISION = 400


def _format_string(value):
    if _BARE_STRING.fullmatch(value):
        return value
    return json.dumps(value, ensure_ascii=False)


def _format_real(value):
    """小数第6位の固定小数表記にする（§4.2）。"""
    # float は str() を経由して、2進誤差ではなく入力の十進値を基準に丸める
    number = Decimal(str(value)) if isinstance(value, float) else Decimal(value)
    if not number.is_finite():
        raise ValueError(f"有限でない数値は正規化できない: {value!r}")
    with localcontext() as context:
        context.prec = _DECIMAL_PRECISION
        rounded = number.quantize(_REAL_QUANTUM, rounding=ROUND_HALF_UP)
    if rounded.is_zero():
        rounded = rounded.copy_abs()
    return format(rounded, "f")


def _format_value(value):
    """スカラーまたは列を1行の表記にする。"""
    if isinstance(value, str):
        return _format_string(value)
    # bool は int の派生型なので、数値より先に除外する
    if isinstance(value, bool):
        raise ValueError(f"真偽値はスキーマ版1に無い: {value!r}")
    if isinstance(value, (int, float, Decimal)):
        return _format_real(value)
    if isinstance(value, (list, tuple)):
        return "[" + ", ".join(_format_value(item) for item in value) + "]"
    if isinstance(value, dict):
        raise ValueError("列の中の対応表はスキーマ版1に無い")
    # None（明示的な null、§4.3）もここに来る
    raise ValueError(f"正規化できない値: {value!r}")


def _mapping_lines(mapping, depth):
    # 空の対応表の表記は仕様に無い（未設定はキー省略で表す）
    if not mapping:
        raise ValueError("空の対応表は正規化できない")
    for key in mapping:
        if not isinstance(key, str):
            raise ValueError(f"キーは文字列でなければならない: {key!r}")

    indent = "  " * depth
    lines = []
    for key in sorted(mapping):
        value = mapping[key]
        label = f"{indent}{_format_string(key)}:"
        if isinstance(value, dict):
            lines.append(label)
            lines.extend(_mapping_lines(value, depth + 1))
            continue

        is_top_integer = (
            depth == 0
            and key in _INTEGER_KEYS
            and isinstance(value, int)
            and not isinstance(value, bool)
        )
        if is_top_integer:
            text = str(value)
        elif depth == 0 and key == "definition_version" and isinstance(value, str):
            # 整数の版と区別するため、識別子状でも必ず引用符を付ける
            text = json.dumps(value, ensure_ascii=False)
        else:
            text = _format_value(value)
        lines.append(f"{label} {text}")
    return lines


def normalize_definition(definition) -> str:
    """解決済み定義から正規化テキスト（末尾の改行1つを含む）を返す。"""
    if not isinstance(definition, dict):
        raise ValueError("定義のトップレベルは対応表でなければならない")
    return "\n".join(_mapping_lines(definition, 0)) + "\n"


def normalized_bytes(definition) -> bytes:
    """正規化テキストの UTF-8 バイト列（BOM なし）を返す。"""
    return normalize_definition(definition).encode("utf-8")


def content_hash(definition) -> str:
    """正規化バイト列の SHA-256（全64桁の16進）を返す。"""
    return hashlib.sha256(normalized_bytes(definition)).hexdigest()


def main(argv=None):
    parser = argparse.ArgumentParser(
        description="解決済み対象定義を正規化し、内容ハッシュ（SHA-256）を出力する"
    )
    parser.add_argument("definition", help="定義 YAML ファイルのパス")
    parser.add_argument(
        "--text", action="store_true", help="ハッシュの代わりに正規化テキストを出力する"
    )
    args = parser.parse_args(argv)

    with open(args.definition, encoding="utf-8") as f:
        definition = yaml.safe_load(f)

    if args.text:
        # ロケールや改行変換に左右されないよう、バイト列のまま書き出す
        sys.stdout.buffer.write(normalized_bytes(definition))
    else:
        print(content_hash(definition))
    return 0


if __name__ == "__main__":
    sys.exit(main())
