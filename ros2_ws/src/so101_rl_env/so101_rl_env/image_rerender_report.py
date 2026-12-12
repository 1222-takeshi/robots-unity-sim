"""採取時画像と復元 frame0 の再レンダリング画像を比べる観測用モジュール。

範囲: 呼び出し側が渡した生の画素列どうしについて、shape・色順・
コンテキスト識別子・SHA-256・画素差分を記録する。レンダリング、環境の
操作、推論、ファイル入出力は行わない。状態復元の比較や画像バイト列の
保存は扱わない。

限界: 次の事項はいずれも検証しない。

- 入力画像と識別子の真正性
- 実際にレンダリングや状態復元が行われたか
- 二つの画像が同じ状態に対応するか
- サンプルが代表性を持つか
- 受入可否 (閾値、許容差、サンプル数、合否は定めない)
"""

import hashlib

_SAMPLE_KEYS = {"sample_id", "captured", "restored_frame0"}
_IMAGE_KEYS = {"shape", "color_order", "pixels", "context"}
_SIDES = ("captured", "restored_frame0")


def _is_name(value):
    return isinstance(value, str) and bool(value.strip())


def _name_list(value, label):
    """空でなく重複のない非空白文字列の list を検査してコピーする。"""
    if not isinstance(value, list) or not value:
        raise ValueError(f"{label} must be a nonempty list")
    if not all(_is_name(item) for item in value):
        raise ValueError(f"{label} must contain nonblank strings")
    if len(set(value)) != len(value):
        raise ValueError(f"{label} must be unique")
    return list(value)


def _copy_image(image, context_keys, label):
    """画像 dict を検査し、呼び出し側から独立したコピーを返す。"""
    if not isinstance(image, dict) or set(image) != _IMAGE_KEYS:
        raise ValueError(
            f"{label} must be a dict with keys {sorted(_IMAGE_KEYS)}"
        )
    shape = image["shape"]
    if (
        not isinstance(shape, list)
        or len(shape) != 3
        or not all(type(n) is int and n > 0 for n in shape)
    ):
        raise ValueError(f"{label}.shape must be a list of 3 positive ints")
    height, width, channels = shape
    color_order = _name_list(image["color_order"], f"{label}.color_order")
    if len(color_order) != channels:
        raise ValueError(f"{label}.color_order length must equal channels")
    pixels = image["pixels"]
    if not isinstance(pixels, (bytes, bytearray)):
        raise ValueError(f"{label}.pixels must be bytes or bytearray")
    if len(pixels) != height * width * channels:
        raise ValueError(f"{label}.pixels length must equal h*w*c")
    context = image["context"]
    if not isinstance(context, dict) or set(context) != set(context_keys):
        raise ValueError(f"{label}.context keys must match context_keys")
    if not all(_is_name(value) for value in context.values()):
        raise ValueError(f"{label}.context values must be nonblank strings")
    return {
        "shape": list(shape),
        "color_order": color_order,
        "pixels": bytes(pixels),
        "context": {key: context[key] for key in context_keys},
    }


def _metadata(image):
    """画素列を含まない画像の記録を作る。"""
    return {
        "shape": image["shape"],
        "color_order": image["color_order"],
        "context": image["context"],
        "sha256": hashlib.sha256(image["pixels"]).hexdigest(),
        "size_bytes": len(image["pixels"]),
    }


def _pixel_diff(first, second, color_order):
    """同じ shape と色順を持つ二つの画素列の差分を数える。"""
    channels = len(color_order)
    counts = [[0, 0, 0] for _ in color_order]
    differing_pixels = 0
    for start in range(0, len(first), channels):
        differing = False
        for index in range(channels):
            diff = abs(first[start + index] - second[start + index])
            if diff:
                differing = True
                counts[index][0] += 1
                counts[index][1] = max(counts[index][1], diff)
                counts[index][2] += diff
        differing_pixels += differing
    by_channel = [{
        "channel": name, "differing_elements": count[0],
        "max_abs_diff": count[1], "sum_abs_diff": count[2],
    } for name, count in zip(color_order, counts)]
    return {
        "total_pixels": len(first) // channels,
        "total_elements": len(first),
        "differing_pixels": differing_pixels,
        "differing_elements": sum(c[0] for c in counts),
        "max_abs_diff": max(c[1] for c in counts),
        "sum_abs_diff": sum(c[2] for c in counts),
        "by_channel": by_channel,
    }


def _compare(sample_id, captured, restored, context_keys):
    """検査済みの一組の画像を比較して行を作る。"""
    first = _metadata(captured)
    second = _metadata(restored)
    shape_equal = captured["shape"] == restored["shape"]
    color_order_equal = captured["color_order"] == restored["color_order"]
    differing_keys = [
        key for key in context_keys
        if captured["context"][key] != restored["context"][key]
    ]
    pixel_diff = None
    if shape_equal and color_order_equal:
        pixel_diff = _pixel_diff(
            captured["pixels"], restored["pixels"], captured["color_order"]
        )
    return {
        "sample_id": sample_id,
        "captured": first,
        "restored_frame0": second,
        "shape_equal": shape_equal,
        "color_order_equal": color_order_equal,
        "context_equal": not differing_keys,
        "differing_context_keys": differing_keys,
        "hash_equal": first["sha256"] == second["sha256"],
        "pixel_diff": pixel_diff,
    }


def report_image_rerender(samples, *, expected_sample_ids, context_keys):
    """採取時画像と復元 frame0 画像の違いを観測値として報告する。

    引数:
        samples: ``sample_id``、``captured``、``restored_frame0`` だけを
            持つ dict の list。件数と順序は expected_sample_ids と一致
            させる。画像は ``shape`` ([高さ, 幅, チャンネル数])、
            ``color_order``、``pixels`` (1 要素 1 バイトの bytes または
            bytearray)、``context`` だけを持つ dict。
        expected_sample_ids: 期待するサンプル ID の list。
        context_keys: context が持つべきキーの list。呼び出し側が選ぶ。

    戻り値は集計と行ごとの記録を持つ dict で、画素列は含まない。
    shape、色順、context、ハッシュの不一致はエラーではなく観測値として
    記録する。shape か色順が異なる行の ``pixel_diff`` は None。
    構造が不正な場合は ValueError を送出し、部分的な結果は返さない。

    限界: 入力の真正性、実際のレンダリングや状態復元、状態の対応、
    サンプルの代表性は検証せず、受入判定もしない。
    """
    expected = _name_list(expected_sample_ids, "expected_sample_ids")
    keys = _name_list(context_keys, "context_keys")
    if not isinstance(samples, list) or len(samples) != len(expected):
        raise ValueError("samples must be a list matching expected count")

    checked = []
    for sample, sample_id in zip(samples, expected):
        if not isinstance(sample, dict) or set(sample) != _SAMPLE_KEYS:
            raise ValueError(
                f"sample must be a dict with keys {sorted(_SAMPLE_KEYS)}"
            )
        if not _is_name(sample["sample_id"]):
            raise ValueError("sample_id must be a nonblank string")
        if sample["sample_id"] != sample_id:
            raise ValueError(f"expected sample_id {sample_id!r} in order")
        images = [
            _copy_image(sample[side], keys, f"{sample_id}.{side}")
            for side in _SIDES
        ]
        checked.append((sample_id, *images))

    rows = [_compare(*item, keys) for item in checked]
    diffs = [r["pixel_diff"] for r in rows if r["pixel_diff"] is not None]
    return {
        "context_keys": keys,
        "samples": len(rows),
        "comparable_samples": len(diffs),
        "shape_mismatch_samples": sum(not r["shape_equal"] for r in rows),
        "color_order_mismatch_samples": sum(
            not r["color_order_equal"] for r in rows
        ),
        "context_mismatch_samples": sum(
            not r["context_equal"] for r in rows
        ),
        "hash_mismatch_samples": sum(not r["hash_equal"] for r in rows),
        "samples_with_differing_pixels": sum(
            d["differing_pixels"] > 0 for d in diffs
        ),
        "rows": rows,
    }
