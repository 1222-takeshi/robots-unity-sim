"""合成データで学習ラン記録と評価用コピーの検証を確認する。"""

import hashlib
import json

import pytest

from so101_rl_env.run_manifest import (
    MANIFEST_SCHEMA_VERSION,
    build_run_manifest,
    canonical_json_bytes,
    compare_stats,
    config_hash,
    dataset_content_sha256,
    finalize_run_manifest,
    iter_dataset_files,
    load_dataset_ledger,
    load_manifest,
    register_dataset,
    save_dataset_ledger,
    semantic_config_diff,
    verify_readiness,
    write_manifest,
)


def test_dataset_content_sha256(tmp_path):
    (tmp_path / "sub").mkdir()
    (tmp_path / "sub/記録").write_bytes(b"")
    (tmp_path / "a").write_bytes(b"x")
    assert list(iter_dataset_files(tmp_path)) == ["a", "sub/記録"]
    stream = b"".join(
        len(path).to_bytes(8, "big") + path + len(data).to_bytes(8, "big") + data
        for path, data in [(b"a", b"x"), ("sub/記録".encode(), b"")]
    )
    initial = hashlib.sha256(stream).hexdigest()
    assert dataset_content_sha256(tmp_path) == initial
    (tmp_path / "a").write_bytes(b"x")
    assert dataset_content_sha256(tmp_path) == initial
    (tmp_path / "a").write_bytes(b"y")
    assert dataset_content_sha256(tmp_path) != initial
    (tmp_path / "a").write_bytes(b"x")
    (tmp_path / "a").rename(tmp_path / "b")
    assert dataset_content_sha256(tmp_path) != initial


def test_config_hash():
    assert canonical_json_bytes({"z": 0, "a": "記録"}) == '{"a":"記録","z":0}'.encode()
    assert config_hash({"z": 0, "a": 1}) == config_hash({"a": 1, "z": 0})


@pytest.mark.parametrize("value", [float("nan"), float("inf"), float("-inf")])
def test_config_hash_rejects_nonfinite_values(value):
    with pytest.raises(ValueError):
        config_hash({"nested": [value]})


@pytest.fixture
def manifest_args():
    return {
        "run_id": "r1",
        "round_name": "round1",
        "stage": "1a",
        "run_kind": "train",
        "registration_ref": None,
        "train_seed": None,
        "train_state": "running",
        "started_utc": "2026-12-02T00:00:00Z",
        "dataset": {"content_sha256": "digest", "version_label": None},
        "effective_args": {"steps": 20, "seed": None, "device": "cpu"},
        "train_config": {"steps": 20},
        "loss_config": None,
        "representation": "absolute",
        "close_head": None,
        "runtime": None,
        "source": None,
    }


def test_build_and_write_run_manifest(tmp_path, manifest_args):
    manifest = build_run_manifest(**manifest_args)
    assert manifest == {
        "schema_version": MANIFEST_SCHEMA_VERSION,
        "run_id": "r1",
        "round": "round1",
        "stage": "1a",
        "run_kind": "train",
        "registration_ref": None,
        "train_seed": None,
        "train_state": "running",
        "timestamps": {
            "started_utc": manifest_args["started_utc"],
            "ended_utc": None,
            "imported_utc": None,
        },
        "dataset": manifest_args["dataset"],
        "effective_args": manifest_args["effective_args"],
        "args_keys_present": ["device", "seed", "steps"],
        "loss_config": None,
        "representation": "absolute",
        "close_head": None,
        "runtime": None,
        "source": None,
        "config_hash": config_hash({
            "dataset_content_sha256": "digest",
            "train_config": {"steps": 20},
            "loss_config": None,
            "representation": "absolute",
            "close_head": None,
        }),
        "train_log_ref": None,
        "checkpoint_refs": [],
        "relation_refs": [],
        "provenance": {},
        "unknown_fields": [],
    }
    assert manifest["dataset"] is manifest_args["dataset"]
    with_different_device = build_run_manifest(
        **(manifest_args | {"effective_args": manifest_args["effective_args"] | {"device": "cuda"}})
    )
    assert with_different_device["config_hash"] == manifest["config_hash"]

    path = tmp_path / "manifest.json"
    write_manifest(path, manifest)
    with pytest.raises(ValueError):
        write_manifest(path, {"bad": float("nan")})
    assert load_manifest(path) == manifest
    assert list(tmp_path.iterdir()) == [path]


@pytest.mark.parametrize("steps, differing_keys", [(20, []), (21, ["steps"])])
def test_finalize_run_manifest(manifest_args, steps, differing_keys):
    manifest = build_run_manifest(**manifest_args)
    result = finalize_run_manifest(
        manifest,
        ended_utc="2026-12-02T01:00:00Z",
        train_state="completed",
        train_log={"args": {"steps": steps, "device": "cpu", "log_only": True}},
        train_log_ref="train_log.json",
    )
    assert result["completion_check"] == {
        "args_match": not differing_keys,
        "differing_keys": differing_keys,
    }
    assert result["unknown_fields"] == ["seed"]
    assert result["timestamps"]["ended_utc"] == "2026-12-02T01:00:00Z"
    assert result["train_state"] == "completed"
    assert result["train_log_ref"] == "train_log.json"


def test_semantic_config_diff():
    assert semantic_config_diff({"b": [1, 2], "a": {}}, {"a": {}, "b": [1.0, 2]}) == []
    assert semantic_config_diff(
        {"b": [1, {"enabled": True}], "removed": 0},
        {"b": [1, {"enabled": 1}, 3], "added": 0},
    ) == ["added", "b.1.enabled", "b.2", "removed"]


@pytest.fixture
def checkpoint_dirs(tmp_path):
    original, readiness = tmp_path / "original", tmp_path / "readiness"
    config = {"device": "cuda", "model": {"width": [32]}}
    for directory in (original, readiness):
        (directory / "weights").mkdir(parents=True)
        (directory / "weights/model.bin").write_bytes(b"weights")

    (original / "config.json").write_text(json.dumps(config), encoding="utf-8")
    (readiness / "config.json.as_received").write_text(
        json.dumps(config, sort_keys=True, indent=2), encoding="utf-8"
    )
    write_manifest(readiness / "config.json", config | {"device": "cpu"})
    return original, readiness


def test_verify_readiness(checkpoint_dirs):
    result = verify_readiness(*checkpoint_dirs)
    assert result["ok"]
    assert result["reasons"] == []
    assert result["details"]["config_diff"] == ["device"]


@pytest.mark.parametrize(
    "relative_path, content, reason",
    [
        ("config.json.as_received", None, "as_received_missing"),
        ("config.json.as_received", b'{"device":"cuda:1","model":{"width":[32]}}',
         "as_received_mismatch"),
        ("config.json", b'{"device":"cpu","model":{"width":[64]}}', "config_diff:model.width.0"),
        ("config.json", b'{"device":"cpu","model":{"width":[32]},"device.extra":1}',
         "config_diff:device.extra"),
        ("weights/model.bin", b"changed", "file_mismatch:weights/model.bin"),
        ("weights/model.bin", None, "file_missing:weights/model.bin"),
        ("weights/extra.bin", b"extra", "extra_file:weights/extra.bin"),
        ("config.json", b'{"device":"cuda","model":{"width":[32]}}', "device_not_cpu"),
    ],
)
def test_verify_readiness_rejects_changes(checkpoint_dirs, relative_path, content, reason):
    original, readiness = checkpoint_dirs
    path = readiness / relative_path
    if content is None:
        path.unlink()
    else:
        path.write_bytes(content)
    result = verify_readiness(original, readiness)
    assert not result["ok"]
    assert result["reasons"] == [reason]


def test_compare_stats():
    saved = {"match": [0.0, 1.0], "mismatch": [0.0], "shape": [1.0], "removed": [3.0]}
    rebuilt = {"match": [0.25, 1.0], "mismatch": [0.5], "shape": [], "added": [4.0]}
    assert compare_stats(saved, rebuilt, tol=0.25) == {
        "match": {"status": "match", "max_abs_diff": 0.25, "reason": None},
        "mismatch": {"status": "mismatch", "max_abs_diff": 0.5, "reason": None},
        "shape": {"status": "uncomparable", "max_abs_diff": None, "reason": "shape_mismatch"},
        "removed": {"status": "uncomparable", "max_abs_diff": None, "reason": "missing_in_rebuilt"},
        "added": {"status": "uncomparable", "max_abs_diff": None, "reason": "missing_in_saved"},
    }


def test_register_dataset(tmp_path):
    root = tmp_path / "dataset"
    (root / "meta").mkdir(parents=True)
    info_path = root / "meta/info.json"
    ledger_path = tmp_path / "ledger.json"
    ledger = load_dataset_ledger(ledger_path)
    assert ledger == {"schema_version": 1, "datasets": {}}

    missing_info = register_dataset(ledger, "no-info", root, None, None)
    assert missing_info["total_episodes"] is None
    assert missing_info["total_frames"] is None
    write_manifest(info_path, {"total_episodes": 3, "total_frames": 42})
    record = register_dataset(ledger, "dataset", root, "v1", "generation")
    assert record == {
        "root": str(root.resolve()),
        "content_sha256": dataset_content_sha256(root),
        "version_label": "v1",
        "generation_ref": "generation",
        "total_episodes": 3,
        "total_frames": 42,
    }
    assert register_dataset(ledger, "dataset", root, "v2", "other") is record
    save_dataset_ledger(ledger_path, ledger)
    assert load_dataset_ledger(ledger_path) == ledger

    write_manifest(info_path, {"total_episodes": 4, "total_frames": 42})
    with pytest.raises(ValueError):
        register_dataset(ledger, "dataset", root, "v2", "other")
    assert ledger["datasets"]["dataset"] is record
