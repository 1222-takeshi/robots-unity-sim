import hashlib

import pytest

from so101_rl_env.image_rerender_report import report_image_rerender

KEYS = ["renderer", "camera"]
PIXELS = bytes([10, 20, 30, 40, 50, 60])


def image(pixels=PIXELS, shape=None, color_order=None, context=None):
    return {
        "shape": [1, 2, 3] if shape is None else shape,
        "color_order": list("RGB") if color_order is None else color_order,
        "pixels": pixels,
        "context": (
            {"camera": "cam-a", "renderer": "r-a"}
            if context is None else context
        ),
    }


def sample(sample_id="s1", captured=None, restored=None):
    return {
        "sample_id": sample_id,
        "captured": image() if captured is None else captured,
        "restored_frame0": image() if restored is None else restored,
    }


def run(samples, ids=None, keys=KEYS):
    if ids is None:
        ids = [s["sample_id"] for s in samples]
    return report_image_rerender(
        samples, expected_sample_ids=ids, context_keys=keys
    )


def test_identical_images():
    result = run([sample()])
    row = result["rows"][0]
    assert row["shape_equal"] and row["color_order_equal"]
    assert row["context_equal"] and row["hash_equal"]
    assert row["differing_context_keys"] == []
    assert row["captured"] == {
        "shape": [1, 2, 3],
        "color_order": ["R", "G", "B"],
        "context": {"camera": "cam-a", "renderer": "r-a"},
        "sha256": hashlib.sha256(PIXELS).hexdigest(),
        "size_bytes": 6,
    }
    assert row["pixel_diff"]["differing_pixels"] == 0
    assert row["pixel_diff"]["differing_elements"] == 0
    assert row["pixel_diff"]["max_abs_diff"] == 0
    assert row["pixel_diff"]["sum_abs_diff"] == 0
    assert result["samples_with_differing_pixels"] == 0


def test_pixel_diff_exact_counts_per_channel():
    restored = image(bytes([13, 20, 30, 33, 50, 255]))
    row = run([sample(restored=restored)])["rows"][0]
    assert not row["hash_equal"]
    assert row["restored_frame0"]["sha256"] == hashlib.sha256(
        restored["pixels"]
    ).hexdigest()
    assert row["pixel_diff"] == {
        "total_pixels": 2,
        "total_elements": 6,
        "differing_pixels": 2,
        "differing_elements": 3,
        "max_abs_diff": 195,
        "sum_abs_diff": 205,
        "by_channel": [
            {"channel": "R", "differing_elements": 2,
             "max_abs_diff": 7, "sum_abs_diff": 10},
            {"channel": "G", "differing_elements": 0,
             "max_abs_diff": 0, "sum_abs_diff": 0},
            {"channel": "B", "differing_elements": 1,
             "max_abs_diff": 195, "sum_abs_diff": 195},
        ],
    }


def test_context_difference_is_still_compared():
    restored = image(context={"renderer": "r-b", "camera": "cam-b"})
    result = run([sample(restored=restored)])
    row = result["rows"][0]
    assert not row["context_equal"]
    assert row["differing_context_keys"] == ["renderer", "camera"]
    assert row["pixel_diff"]["differing_elements"] == 0
    assert result["comparable_samples"] == 1
    assert result["context_mismatch_samples"] == 1


def test_shape_difference_with_same_bytes():
    row = run([sample(restored=image(shape=[2, 1, 3]))])["rows"][0]
    assert not row["shape_equal"]
    assert row["hash_equal"]
    assert row["pixel_diff"] is None


def test_color_order_difference():
    restored = image(color_order=list("BGR"))
    row = run([sample(restored=restored)])["rows"][0]
    assert row["shape_equal"]
    assert not row["color_order_equal"]
    assert row["pixel_diff"] is None


def test_caller_defined_channel_count_and_names():
    base = image(bytes([1, 2, 3, 4]), shape=[1, 2, 2],
                 color_order=["luma", "alpha"])
    other = image(bytes([1, 9, 3, 4]), shape=[1, 2, 2],
                  color_order=["luma", "alpha"])
    diff = run([sample(captured=base, restored=other)])
    diff = diff["rows"][0]["pixel_diff"]
    assert diff["total_pixels"] == 2 and diff["differing_pixels"] == 1
    assert diff["by_channel"][1] == {
        "channel": "alpha", "differing_elements": 1,
        "max_abs_diff": 7, "sum_abs_diff": 7}


def test_summary_counts():
    result = run([
        sample("same"),
        sample("pixels", restored=image(bytes(6))),
        sample("shape", restored=image(bytes(3), shape=[1, 1, 3])),
        sample("order", restored=image(color_order=list("BGR"))),
        sample("context", restored=image(
            context={"camera": "cam-a", "renderer": "r-b"}
        )),
    ])
    rows = result.pop("rows")
    assert [r["sample_id"] for r in rows] == [
        "same", "pixels", "shape", "order", "context"
    ]
    assert result == {
        "context_keys": KEYS,
        "samples": 5,
        "comparable_samples": 3,
        "shape_mismatch_samples": 1,
        "color_order_mismatch_samples": 1,
        "context_mismatch_samples": 1,
        "hash_mismatch_samples": 2,
        "samples_with_differing_pixels": 1,
    }


def test_caller_mutation_does_not_affect_result():
    pixels = bytearray(PIXELS)
    captured = image(pixels)
    keys = list(KEYS)
    result = run([sample(captured=captured)], keys=keys)
    pixels[0] = 99
    captured["shape"][0] = 99
    captured["color_order"][0] = "X"
    captured["context"]["camera"] = "changed"
    keys.append("extra")
    assert result == run([sample()])
    assert "pixels" not in result["rows"][0]["captured"]


def broken_image(field, value):
    bad = image()
    bad[field] = value
    return bad


@pytest.mark.parametrize("side", ["captured", "restored_frame0"])
@pytest.mark.parametrize("field, value", [
    ("shape", (1, 2, 3)),
    ("shape", [2, 3]),
    ("shape", [1, 2, 3, 1]),
    ("shape", [True, 2, 3]),
    ("shape", [1.0, 2, 3]),
    ("shape", [0, 2, 3]),
    ("shape", [-1, -2, 3]),
    ("pixels", bytes(5)),
    ("pixels", bytes(7)),
    ("pixels", list(PIXELS)),
    ("pixels", "abcdef"),
    ("pixels", memoryview(PIXELS)),
    ("color_order", ["R", "G"]),
    ("color_order", ["R", "G", "B", "A"]),
    ("color_order", ["R", "R", "B"]),
    ("color_order", ["R", " ", "B"]),
    ("color_order", ["R", 1, "B"]),
    ("color_order", "RGB"),
    ("context", {"camera": "cam-a"}),
    ("context", {"camera": "a", "renderer": "b", "extra": "c"}),
    ("context", {"camera": "a", "renderer": ""}),
    ("context", {"camera": "a", "renderer": 1}),
    ("context", None),
])
def test_rejects_bad_image_field(side, field, value):
    bad = sample("s2")
    bad[side] = broken_image(field, value)
    with pytest.raises(ValueError):
        run([sample("s1"), bad])


@pytest.mark.parametrize("bad", [
    None,
    {**sample(), "extra": 1},
    {"sample_id": "s1", "captured": image()},
    {**sample(), "captured": None},
    {**sample(), "captured": {**image(), "extra": 1}},
    {**sample(), "captured": {"shape": [1, 2, 3]}},
])
def test_rejects_bad_sample_structure(bad):
    with pytest.raises(ValueError):
        run([bad], ids=["s1"])


@pytest.mark.parametrize("sample_ids, expected", [
    (["b", "a"], ["a", "b"]),
    (["a"], ["a", "b"]),
    (["a", "b"], ["a"]),
    (["a", "a"], ["a", "b"]),
    (["a", "a"], ["a", "a"]),
    ([], []),
    (["a"], ("a",)),
    ([" "], [" "]),
    ([1], [1]),
])
def test_rejects_bad_sample_ids(sample_ids, expected):
    with pytest.raises(ValueError):
        run([sample(i) for i in sample_ids], ids=expected)


@pytest.mark.parametrize("keys", [
    [], ["camera", "camera"], ["camera", " "], ["camera", 1],
    ("camera", "renderer"), None,
])
def test_rejects_bad_context_keys(keys):
    with pytest.raises(ValueError):
        run([sample()], keys=keys)


def test_rejects_non_list_samples():
    with pytest.raises(ValueError):
        run((sample(),), ids=["s1"])
