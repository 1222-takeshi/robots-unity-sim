"""合成した旧成果物で取り込みと索引の再生成を検証する。"""

import csv
import json
import os

import pytest

from so101_rl_env import import_legacy, run_manifest
from so101_rl_env.task_registry import file_sha256


def _write_json(path, value):
    path.write_text(json.dumps(value), encoding="utf-8")
    return path


@pytest.fixture
def legacy_run(tmp_path):
    dataset = tmp_path / "dataset-v10"
    dataset.mkdir()
    (dataset / "data").write_bytes(b"dataset")
    run_dir = tmp_path / "round17-train"
    checkpoint = run_dir / "checkpoints" / "step-000010"
    checkpoint.mkdir(parents=True)
    (checkpoint / "weights").write_bytes(b"weights")
    args = {
        "dataset_root": str(dataset),
        "dataset_repo_id": "legacy/another-dataset",
        "steps": 10,
        "seed": 17,
        "batch_size": 2,
        "chunk_size": 4,
        "n_action_steps": 2,
        "lr": 0.001,
        "weight_decay": 0.01,
        "kl_weight": 10,
        "warmup_steps": 0,
        "grad_clip_norm": 1,
        "gripper_weight": 1,
        "approach_weight": 1,
        "postgrasp_weight": 1,
        "approach_frames": 0,
        "postgrasp_tail": 0,
        "close_head_weight": 0,
    }
    log = {
        "args": args,
        "total_steps": 10,
        "wall_time_s": 0.5,
        "final_checkpoint": str(checkpoint),
        "history": [],
    }
    _write_json(run_dir / "train_log.json", log)
    entry = {
        "run_dir": str(run_dir),
        "round": 17,
        "stage": "B",
        "run_kind": "formal",
        "registration_ref": "reg-1",
        "checkpoint_steps": [10, 20],
    }
    return entry, log, run_dir, checkpoint


def test_import_run_preserves_unknowns_and_detects_checkpoint_changes(legacy_run):
    entry, log, run_dir, checkpoint = legacy_run
    path = run_dir / "run_manifest.json"
    fingerprint = run_manifest.dataset_content_sha256(checkpoint)

    result = import_legacy.import_run(entry, {})
    assert result == {
        "run_id": run_dir.name, "manifest_path": str(path), "status": "written",
    }
    manifest = run_manifest.load_manifest(path)
    assert manifest["dataset"]["root"] == log["args"]["dataset_root"]
    assert manifest["dataset"]["repo_id"] == "legacy/another-dataset"
    assert manifest["dataset"]["content_sha256"] == run_manifest.dataset_content_sha256(
        log["args"]["dataset_root"]
    )
    assert manifest["dataset"]["total_episodes"] is None
    assert manifest["effective_args"] == log["args"]
    assert manifest["args_keys_present"] == sorted(log["args"])
    assert manifest["config_hash"] is None
    assert manifest["representation"]["absolute_actions"] is None
    assert manifest["close_head"]["enabled"] is False
    assert manifest["train_state"] == "legacy_completed"
    assert manifest["train_log_ref"] == "train_log.json"
    assert manifest["timestamps"]["started_utc"] is None
    assert manifest["timestamps"]["ended_utc"] is None
    assert {
        "absolute_actions: key absent in legacy train_log args",
        "task_state_features: key absent in legacy train_log args",
        "checkpoints/step-000020: checkpoint directory missing",
        "started_utc: not recorded in legacy log",
        "ended_utc: not recorded in legacy log",
    } <= set(manifest["unknown_fields"])
    assert manifest["checkpoint_refs"] == [
        {"step": 10, "path": str(checkpoint), "content_sha256": fingerprint}
    ]
    assert manifest["provenance"]["source_fingerprints"] == {
        "train_log.json": file_sha256(run_dir / "train_log.json"),
        "checkpoints": {"10": fingerprint},
    }

    os.utime(path, (1, 1))
    mtime = path.stat().st_mtime_ns
    assert import_legacy.import_run(entry, {})["status"] == "unchanged"
    assert path.stat().st_mtime_ns == mtime

    (checkpoint / "weights").write_bytes(b"changed")
    assert import_legacy.import_run(entry, {})["status"] == "written"
    updated_manifest = run_manifest.load_manifest(path)
    assert updated_manifest["checkpoint_refs"][0]["content_sha256"] != fingerprint


def test_import_run_uses_ledger_and_hashes_complete_config(legacy_run):
    entry, log, run_dir, _ = legacy_run
    root = log["args"]["dataset_root"]
    log["args"].update(absolute_actions=True, task_state_features=False)
    log["total_steps"] = 9
    _write_json(run_dir / "train_log.json", log)
    ledger = {"datasets": {"v10": {
        "root": root, "content_sha256": "a" * 64,
        "total_episodes": 2, "total_frames": 11,
    }}}

    import_legacy.import_run(entry, ledger)
    manifest = run_manifest.load_manifest(run_dir / "run_manifest.json")
    assert manifest["dataset"]["content_sha256"] == "a" * 64
    assert manifest["dataset"]["total_episodes"] == 2
    assert manifest["dataset"]["total_frames"] == 11
    assert len(manifest["config_hash"]) == 64
    assert manifest["train_state"] == "legacy_unknown"


@pytest.mark.parametrize(
    ("summary", "strength", "reason"),
    [
        ({"successes": 1, "episodes": 1}, "task_level_verified", None),
        ({"successes": 1, "episodes": 2}, "count_verified", "episode count"),
        ({"successes": 0, "episodes": 1}, "count_verified", "success count"),
        ({}, "value_only", "counts missing"),
    ],
)
def test_classify_eval_act(tmp_path, summary, strength, reason):
    path = _write_json(tmp_path / "eval.json", {
        "summary": summary,
        "results": [{"index": 0, "color": "red", "block_pos": [0, 0], "success": True}],
    })
    result = import_legacy.classify_eval_evidence(path)
    assert result["evidence_strength"] == strength
    assert result["successes"] == summary.get("successes")
    assert result["episodes"] == summary.get("episodes")
    assert "eval_stats_source: not recorded in legacy artifact" in result["missing_reasons"]
    if reason is not None:
        assert any(reason in item for item in result["missing_reasons"])


def test_classify_diagnostic_trace(tmp_path):
    path = _write_json(tmp_path / "diagnostic.json", {
        "trace": "trace.json", "summary": {"task_success": 1, "episodes": 1},
    })
    result = import_legacy.classify_eval_evidence(path)
    assert result["evidence_strength"] == "count_verified"
    assert any(reason.startswith("trace:") for reason in result["missing_reasons"])

    _write_json(tmp_path / "trace.json", {"results": [{"success": True}]})
    result = import_legacy.classify_eval_evidence(path)
    assert result["evidence_strength"] == "task_level_verified"
    assert result["missing_reasons"] == [
        "eval_stats_source: not recorded in legacy artifact"
    ]


def test_regenerate_indexes(tmp_path):
    runs = [
        {"run_id": run_id, "dataset": {
            "root": "/data", "repo_id": "test/data", "content_sha256": "data-hash",
        }, "manifest_path": f"/{run_id}/run_manifest.json", "config_hash": None}
        for run_id in ("b", "a")
    ]
    evals = [
        {"run_id": "a", "source_path": f"/evals/{filename}"}
        for filename in ("z.json", "a.json")
    ]
    paths = [tmp_path / "runs_index.csv", tmp_path / "evals_index.csv"]
    import_legacy.regenerate_indexes(tmp_path, runs, evals)
    before = [path.read_bytes() for path in paths]
    import_legacy.regenerate_indexes(tmp_path, reversed(runs), reversed(evals))
    assert [path.read_bytes() for path in paths] == before
    with paths[0].open(newline="", encoding="utf-8") as stream:
        rows = list(csv.DictReader(stream))
    assert [row["run_id"] for row in rows] == ["a", "b"]
    assert rows[0]["config_hash"] == ""
    assert rows[0]["manifest_path"] == "/a/run_manifest.json"
    with paths[1].open(newline="", encoding="utf-8") as stream:
        assert [row["eval_id"] for row in csv.DictReader(stream)] == ["a:a.json", "a:z.json"]


def test_cli_reuses_saved_evals_and_manifests(tmp_path, legacy_run, capsys):
    entry, _, run_dir, _ = legacy_run
    artifact = _write_json(tmp_path / "eval.json", {
        "summary": {"episodes": 1, "successes": 0, "dataset_root": "/data"},
    })
    eval_entry = {
        "run_id": run_dir.name, "artifact_path": str(artifact),
        "purpose": "formal", "task_set_id": "fixed", "step": 10,
    }
    registry = tmp_path / "registry"
    spec = _write_json(tmp_path / "spec.json", {"runs": [entry], "evals": [eval_entry]})
    argv = ["--spec", str(spec), "--registry-dir", str(registry)]
    import_legacy.main(argv)
    assert json.loads(capsys.readouterr().out) == {
        "runs_written": 1, "runs_unchanged": 0, "evals": 1,
    }
    path = registry / "legacy_evals.json"
    record, = run_manifest.load_manifest(path)
    assert all(record[key] == value for key, value in eval_entry.items())
    assert record["source_path"] == str(artifact)
    assert record["source_sha256"] == file_sha256(artifact)
    assert "eval_stats_source: not recorded in legacy artifact" not in record["missing_reasons"]

    os.utime(path, (1, 1))
    mtime = path.stat().st_mtime_ns
    import_legacy.main(argv)
    assert json.loads(capsys.readouterr().out) == {
        "runs_written": 0, "runs_unchanged": 1, "evals": 1,
    }
    assert path.stat().st_mtime_ns == mtime
