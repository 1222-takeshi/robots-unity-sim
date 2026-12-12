"""旧学習ランと評価成果物を評価台帳に取り込む。"""

import argparse
import csv
from datetime import datetime, timezone
import json
from pathlib import Path

from . import run_manifest
from .task_registry import file_sha256


_LOSS_KEYS = (
    "gripper_weight", "approach_weight", "postgrasp_weight", "approach_frames",
    "postgrasp_tail", "kl_weight", "close_head_weight",
)
_TRAIN_KEYS = (
    "steps", "batch_size", "chunk_size", "n_action_steps", "lr", "weight_decay",
    "warmup_steps", "grad_clip_norm", "absolute_actions", "task_state_features",
    *_LOSS_KEYS,
)
_RUN_COLUMNS = (
    "run_id", "round", "stage", "run_kind", "train_seed", "train_state",
    "dataset_root", "dataset_repo_id", "dataset_content_sha256", "config_hash",
    "manifest_path",
)
_EVAL_COLUMNS = (
    "eval_id", "run_id", "step", "purpose", "task_set_id", "successes",
    "episodes", "evidence_strength", "source_path",
)


def _dataset_record(args, dataset_ledger):
    """データの実体を指すルートで台帳を照合する。"""
    root = Path(args["dataset_root"]).expanduser().resolve()
    registered = next(
        (record for record in dataset_ledger.get("datasets", {}).values()
         if Path(record["root"]).expanduser().resolve() == root),
        None,
    )
    return {
        "root": str(root),
        "repo_id": args["dataset_repo_id"],
        "content_sha256": (
            registered["content_sha256"] if registered is not None
            else run_manifest.dataset_content_sha256(root)
        ),
        "version_label": (registered or {}).get("version_label", root.name),
        "total_episodes": (registered or {}).get("total_episodes"),
        "total_frames": (registered or {}).get("total_frames"),
    }


def _checkpoint_refs(run_dir, steps, unknown_fields):
    """指定されたチェックポイントの指紋と欠測理由を集める。"""
    refs = []
    for step in steps:
        relative_path = Path("checkpoints") / f"step-{step:06d}"
        path = run_dir / relative_path
        if path.is_dir():
            refs.append({
                "step": step,
                "path": str(path),
                "content_sha256": run_manifest.dataset_content_sha256(path),
            })
        else:
            unknown_fields.append(f"{relative_path}: checkpoint directory missing")
    return refs


def import_run(entry, dataset_ledger):
    """旧学習ログからマニフェストを作り、入力の指紋が同じなら再利用する。"""
    run_dir = Path(entry["run_dir"]).expanduser().resolve()
    manifest_path = run_dir / "run_manifest.json"
    train_log_path = run_dir / "train_log.json"
    unknown_fields = [
        "started_utc: not recorded in legacy log",
        "ended_utc: not recorded in legacy log",
    ]
    refs = _checkpoint_refs(run_dir, entry["checkpoint_steps"], unknown_fields)
    fingerprints = {
        "train_log.json": file_sha256(train_log_path),
        "checkpoints": {str(ref["step"]): ref["content_sha256"] for ref in refs},
    }
    result = {"run_id": run_dir.name, "manifest_path": str(manifest_path)}
    if manifest_path.is_file():
        existing = run_manifest.load_manifest(manifest_path)
        if (existing.get("provenance") or {}).get("source_fingerprints") == fingerprints:
            return {**result, "run_id": existing["run_id"], "status": "unchanged"}

    train_log = run_manifest.load_manifest(train_log_path)
    args = train_log["args"]
    dataset = _dataset_record(args, dataset_ledger)
    missing_config_keys = [key for key in _TRAIN_KEYS if key not in args]

    def logged_value(key):
        """欠けた引数を記録して、記録済みの値を返す。"""
        if key not in args:
            reason = f"{key}: key absent in legacy train_log args"
            if reason not in unknown_fields:
                unknown_fields.append(reason)
        elif args[key] is None:
            reason = f"{key}: null in legacy train_log args"
            if reason not in unknown_fields:
                unknown_fields.append(reason)
        return args.get(key)

    train_config = {key: logged_value(key) for key in _TRAIN_KEYS}
    train_config["dataset_content_sha256"] = dataset["content_sha256"]
    representation = {
        key: logged_value(key) for key in (
            "object_dim", "include_relative", "task_state_features",
            "absolute_actions", "action_dim",
        )
    }
    weight = train_config["close_head_weight"]
    close_head = {
        "enabled": weight > 0 if weight is not None else None,
        "weight": weight,
        "hidden_dim": logged_value("close_head_hidden_dim"),
        "theta_on": logged_value("close_head_theta_on"),
        "theta_off": logged_value("close_head_theta_off"),
    }
    steps = train_config["steps"]
    completed = steps is not None and train_log["total_steps"] >= steps
    manifest = run_manifest.build_run_manifest(
        run_id=run_dir.name,
        round_name=entry["round"],
        stage=entry["stage"],
        run_kind=entry["run_kind"],
        registration_ref=entry["registration_ref"],
        train_seed=logged_value("seed"),
        train_state="legacy_completed" if completed else "legacy_unknown",
        started_utc=None,
        dataset=dataset,
        effective_args=args,
        train_config=train_config,
        loss_config={key: train_config[key] for key in _LOSS_KEYS},
        representation=representation,
        close_head=close_head,
        runtime={"device": args.get("device")},
        source={},
    )
    imported_utc = datetime.now(timezone.utc).isoformat()
    manifest["timestamps"]["imported_utc"] = imported_utc
    manifest.update(
        manifest_path=str(manifest_path),
        train_log_ref="train_log.json",
        checkpoint_refs=refs,
        unknown_fields=unknown_fields,
        provenance={
            "imported": True,
            "imported_utc": imported_utc,
            "source_fingerprints": fingerprints,
        },
    )
    if missing_config_keys:
        manifest["config_hash"] = None
    run_manifest.write_manifest(manifest_path, manifest)
    return {**result, "status": "written"}


def _result_mismatches(results, successes, episodes, require_task_fields):
    """集計と明細を照合し、検証できない理由を返す。"""
    if not isinstance(results, list):
        return ["results: episode records missing"]
    reasons = []
    if len(results) != episodes:
        reasons.append("results: episode count does not match summary")
    if not all(
        isinstance(row, dict) and type(row.get("success")) in (bool, int)
        and row["success"] in (0, 1)
        for row in results
    ):
        reasons.append("results: missing or invalid success value")
    elif sum(row["success"] for row in results) != successes:
        reasons.append("results: success count does not match summary")
    if require_task_fields and not all(
        isinstance(row, dict) and {"index", "color", "block_pos"} <= row.keys()
        for row in results
    ):
        reasons.append("results: index, color or block_pos missing")
    return reasons


def _trace_results(artifact_path, trace_name):
    """成果物と同じディレクトリから診断トレースを読む。"""
    if not isinstance(trace_name, str) or not trace_name:
        return None, ["trace: missing file reference"]
    trace_path = artifact_path.parent / trace_name
    if trace_path.resolve().parent != artifact_path.parent.resolve():
        return None, ["trace: file is outside artifact directory"]
    try:
        trace = run_manifest.load_manifest(trace_path)
    except (OSError, ValueError):
        return None, ["trace: file missing or unreadable"]
    return trace.get("results") if isinstance(trace, dict) else None, []


def classify_eval_evidence(artifact_path):
    """集計値とエピソード明細から旧評価の根拠の強さを判定する。"""
    path = Path(artifact_path).expanduser()
    artifact = run_manifest.load_manifest(path)
    artifact = artifact if isinstance(artifact, dict) else {}
    summary = artifact.get("summary")
    summary = summary if isinstance(summary, dict) else {}
    diagnostic = "task_success" in summary and "trace" in artifact
    success_key = "task_success" if diagnostic else "successes"
    successes = summary.get(success_key, summary.get("task_success"))
    episodes = summary.get("episodes")
    successes = successes if type(successes) is int and successes >= 0 else None
    episodes = episodes if type(episodes) is int and episodes >= 0 else None
    reasons = []
    strength = "value_only"
    if successes is not None and episodes is not None:
        strength = "count_verified"
        if diagnostic:
            results, reasons = _trace_results(path, artifact["trace"])
        elif "successes" in summary:
            results = artifact.get("results")
        else:
            results = None
            reasons = ["trace: missing file reference"]
        if not reasons:
            reasons = _result_mismatches(results, successes, episodes, not diagnostic)
            if not reasons:
                strength = "task_level_verified"
    else:
        reasons.append("summary: episode or success counts missing")
    stats_records = (artifact, summary, artifact.get("provenance"), artifact.get("args"))
    if not any(
        isinstance(record, dict)
        and (record.get("dataset_root") or record.get("eval_dataset_root"))
        for record in stats_records
    ):
        reasons.append("eval_stats_source: not recorded in legacy artifact")
    return {
        "evidence_strength": strength,
        "successes": successes,
        "episodes": episodes,
        "missing_reasons": reasons,
    }


def import_eval(entry):
    """旧評価の分類結果に登録情報と原本の指紋を加える。"""
    path = Path(entry["artifact_path"]).expanduser()
    return {
        **entry,
        "artifact_path": str(entry["artifact_path"]),
        **classify_eval_evidence(path),
        "source_path": str(path),
        "source_sha256": file_sha256(path),
    }


def _write_index(path, columns, rows):
    """列順を固定し、欠測値を空欄として CSV に保存する。"""
    with path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, columns, extrasaction="ignore")
        writer.writeheader()
        writer.writerows(rows)


def regenerate_indexes(registry_dir, run_records, eval_records):
    """取り込んだ記録から安定した順序で索引を再生成する。"""
    registry_dir = Path(registry_dir)
    registry_dir.mkdir(parents=True, exist_ok=True)
    run_rows = []
    for record in sorted(run_records, key=lambda record: record["run_id"]):
        dataset = record["dataset"]
        run_rows.append({
            **record,
            "dataset_root": dataset["root"],
            "dataset_repo_id": dataset["repo_id"],
            "dataset_content_sha256": dataset["content_sha256"],
        })
    eval_rows = []
    for record in eval_records:
        filename = Path(record["source_path"]).name
        eval_rows.append({**record, "eval_id": f"{record['run_id']}:{filename}"})
    eval_rows.sort(key=lambda row: (row["run_id"], Path(row["source_path"]).name))
    _write_index(registry_dir / "runs_index.csv", _RUN_COLUMNS, run_rows)
    _write_index(registry_dir / "evals_index.csv", _EVAL_COLUMNS, eval_rows)


def main(argv=None):
    """仕様ファイルに列挙された学習ランと評価を取り込む。"""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--spec", type=Path, required=True)
    parser.add_argument("--registry-dir", type=Path, required=True)
    args = parser.parse_args(argv)
    spec = run_manifest.load_manifest(args.spec)
    registry_dir = args.registry_dir.expanduser()
    registry_dir.mkdir(parents=True, exist_ok=True)
    ledger = run_manifest.load_dataset_ledger(registry_dir / "datasets.json")
    imports = [import_run(entry, ledger) for entry in spec["runs"]]
    runs = [run_manifest.load_manifest(record["manifest_path"]) for record in imports]
    evals = [import_eval(entry) for entry in spec["evals"]]
    eval_path = registry_dir / "legacy_evals.json"
    if not eval_path.is_file() or run_manifest.load_manifest(eval_path) != evals:
        run_manifest.write_manifest(eval_path, evals)
    regenerate_indexes(registry_dir, runs, evals)
    written = sum(record["status"] == "written" for record in imports)
    print(json.dumps({
        "runs_written": written,
        "runs_unchanged": len(imports) - written,
        "evals": len(evals),
    }))


if __name__ == "__main__":
    main()
