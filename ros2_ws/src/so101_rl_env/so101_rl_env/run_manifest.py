"""学習ランの記録、データの指紋、評価用コピーの検証を扱う。"""

import hashlib
import json
import math
import os
from pathlib import Path
import stat
import tempfile


MANIFEST_SCHEMA_VERSION = 1
_CHUNK_SIZE = 1024 * 1024


def iter_dataset_files(root):
    """配下の通常ファイルを POSIX 形式の相対パスの昇順で列挙する。"""
    root = Path(root)
    if not root.is_dir():
        raise NotADirectoryError(root)

    def raise_walk_error(error):
        raise error

    paths = []
    for directory, _, filenames in os.walk(root, onerror=raise_walk_error):
        for filename in filenames:
            path = Path(directory) / filename
            if stat.S_ISREG(path.lstat().st_mode):
                paths.append(path.relative_to(root).as_posix())
    yield from sorted(paths)


def _hash_file_contents(digest, stream):
    """ファイルの内容を一定サイズずつ指紋に加える。"""
    for chunk in iter(lambda: stream.read(_CHUNK_SIZE), b""):
        digest.update(chunk)


def dataset_content_sha256(root):
    """相対パスとファイル内容を長さ付きで連結したときの SHA-256 を返す。"""
    root = Path(root)
    digest = hashlib.sha256()
    for relative_path in iter_dataset_files(root):
        encoded_path = relative_path.encode("utf-8")
        digest.update(len(encoded_path).to_bytes(8, "big"))
        digest.update(encoded_path)
        with (root / relative_path).open("rb") as stream:
            size = os.fstat(stream.fileno()).st_size
            digest.update(size.to_bytes(8, "big"))
            _hash_file_contents(digest, stream)
    return digest.hexdigest()


def canonical_json_bytes(obj):
    """キー順を固定し、非有限値を拒否する UTF-8 の JSON を返す。"""
    return json.dumps(
        obj, sort_keys=True, ensure_ascii=False, separators=(",", ":"), allow_nan=False
    ).encode("utf-8")


def config_hash(components):
    """学習条件の正規化 JSON から SHA-256 を計算する。"""
    return hashlib.sha256(canonical_json_bytes(components)).hexdigest()


def build_run_manifest(
    *, run_id, round_name, stage, run_kind, registration_ref, train_seed,
    train_state, started_utc, dataset, effective_args, train_config, loss_config,
    representation, close_head, runtime, source,
):
    """学習開始時点の記録を組み立て、欠測値をそのまま保持する。"""
    components = {
        "dataset_content_sha256": dataset.get("content_sha256"),
        "train_config": train_config,
        "loss_config": loss_config,
        "representation": representation,
        "close_head": close_head,
    }
    return {
        "schema_version": MANIFEST_SCHEMA_VERSION,
        "run_id": run_id,
        "round": round_name,
        "stage": stage,
        "run_kind": run_kind,
        "registration_ref": registration_ref,
        "train_seed": train_seed,
        "train_state": train_state,
        "timestamps": {"started_utc": started_utc, "ended_utc": None, "imported_utc": None},
        "dataset": dataset,
        "effective_args": effective_args,
        "args_keys_present": sorted(effective_args or {}),
        "loss_config": loss_config,
        "representation": representation,
        "close_head": close_head,
        "runtime": runtime,
        "source": source,
        "config_hash": config_hash(components),
        "train_log_ref": None,
        "checkpoint_refs": [],
        "relation_refs": [],
        "provenance": {},
        "unknown_fields": [],
    }


def write_manifest(path, manifest):
    """同じディレクトリの一時ファイルを使って JSON を原子的に保存する。"""
    path = Path(path)
    temporary_path = None
    try:
        with tempfile.NamedTemporaryFile(
            mode="w", encoding="utf-8", dir=path.parent, delete=False
        ) as stream:
            temporary_path = Path(stream.name)
            json.dump(manifest, stream, ensure_ascii=False, indent=2, allow_nan=False)
            stream.write("\n")
        os.replace(temporary_path, path)
    finally:
        if temporary_path is not None:
            temporary_path.unlink(missing_ok=True)


def load_manifest(path):
    """UTF-8 の JSON から記録を読み込む。"""
    with Path(path).open(encoding="utf-8") as stream:
        return json.load(stream)


def finalize_run_manifest(manifest, *, ended_utc, train_state, train_log, train_log_ref=None):
    """学習の終了情報と、ログで確認できた引数の照合結果を記録する。"""
    logged_args = train_log.get("args") or {}
    effective_args = manifest["effective_args"] or {}
    unknown_fields = manifest["unknown_fields"]
    differing_keys = []
    for key in sorted(effective_args):
        if key not in logged_args:
            if key not in unknown_fields:
                unknown_fields.append(key)
        elif semantic_config_diff(effective_args[key], logged_args[key]):
            differing_keys.append(key)
    manifest["completion_check"] = {
        "args_match": not differing_keys,
        "differing_keys": differing_keys,
    }
    manifest["timestamps"]["ended_utc"] = ended_utc
    manifest["train_state"] = train_state
    manifest["train_log_ref"] = train_log_ref
    return manifest


def semantic_config_diff(a, b):
    """二つの JSON 値を比較し、異なる箇所のパスを返す。"""
    differences = []

    def compare(left, right, path):
        if isinstance(left, dict) and isinstance(right, dict):
            for key in sorted(left.keys() | right.keys()):
                child = (*path, key)
                if key in left and key in right:
                    compare(left[key], right[key], child)
                else:
                    differences.append(".".join(child))
        elif isinstance(left, list) and isinstance(right, list):
            for index in range(max(len(left), len(right))):
                child = (*path, str(index))
                if index < len(left) and index < len(right):
                    compare(left[index], right[index], child)
                else:
                    differences.append(".".join(child))
        elif left != right or isinstance(left, bool) != isinstance(right, bool):
            differences.append(".".join(path))

    compare(a, b, ())
    return differences


def _file_sha256(path):
    """単一ファイルの内容の SHA-256 を返す。"""
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        _hash_file_contents(digest, stream)
    return digest.hexdigest()


def verify_readiness(original_dir, readiness_dir):
    """原本と評価用コピーの設定と関連ファイルを照合する。"""
    original_dir = Path(original_dir)
    readiness_dir = Path(readiness_dir)
    original_files = set(iter_dataset_files(original_dir))
    readiness_files = set(iter_dataset_files(readiness_dir))
    config_file = "config.json"
    received_file = "config.json.as_received"
    reasons = []
    details = {}

    if received_file not in readiness_files:
        reasons.append("as_received_missing")
    if config_file not in original_files:
        reasons.append("original_config_missing")
    if config_file not in readiness_files:
        reasons.append(f"file_missing:{config_file}")
    else:
        readiness_config = load_manifest(readiness_dir / config_file)
        if not isinstance(readiness_config, dict) or readiness_config.get("device") != "cpu":
            reasons.append("device_not_cpu")

    if received_file in readiness_files:
        received_config = load_manifest(readiness_dir / received_file)
        if config_file in original_files:
            original_config = load_manifest(original_dir / config_file)
            differences = semantic_config_diff(original_config, received_config)
            details["as_received_diff"] = differences
            if differences:
                reasons.append("as_received_mismatch")
        if config_file in readiness_files:
            details["config_diff"] = semantic_config_diff(received_config, readiness_config)
            if isinstance(received_config, dict) and isinstance(readiness_config, dict):
                differences = semantic_config_diff(
                    {key: value for key, value in received_config.items() if key != "device"},
                    {key: value for key, value in readiness_config.items() if key != "device"},
                )
            else:
                differences = details["config_diff"]
            reasons.extend(f"config_diff:{path}" for path in differences)

    for path in sorted(original_files - {config_file}):
        if path not in readiness_files:
            reasons.append(f"file_missing:{path}")
        elif _file_sha256(original_dir / path) != _file_sha256(readiness_dir / path):
            reasons.append(f"file_mismatch:{path}")
    for path in sorted(readiness_files - original_files - {config_file, received_file}):
        reasons.append(f"extra_file:{path}")
    return {"ok": not reasons, "reasons": reasons, "details": details}


def compare_stats(saved, rebuilt, tol):
    """キーごとに統計を照合し、最大絶対差と比較できない理由を返す。"""
    result = {}
    for key in sorted(saved.keys() | rebuilt.keys()):
        if key not in saved:
            reason = "missing_in_saved"
        elif key not in rebuilt:
            reason = "missing_in_rebuilt"
        elif len(saved[key]) != len(rebuilt[key]):
            reason = "shape_mismatch"
        else:
            differences = [abs(a - b) for a, b in zip(saved[key], rebuilt[key])]
            if all(math.isfinite(diff) for diff in differences):
                max_diff = float(max(differences, default=0.0))
                result[key] = {
                    "status": "match" if max_diff <= tol else "mismatch",
                    "max_abs_diff": max_diff,
                    "reason": None,
                }
                continue
            reason = "non_finite_diff"
        result[key] = {"status": "uncomparable", "max_abs_diff": None, "reason": reason}
    return result


def load_dataset_ledger(path):
    """データセット台帳を読み込む。台帳がなければ空の台帳を返す。"""
    try:
        return load_manifest(path)
    except FileNotFoundError:
        return {"schema_version": MANIFEST_SCHEMA_VERSION, "datasets": {}}


def save_dataset_ledger(path, ledger):
    """データセット台帳を原子的に保存する。"""
    write_manifest(path, ledger)


def register_dataset(ledger, dataset_id, root, version_label, generation_ref):
    """データセットを登録し、同じ ID の既存記録は内容が同じ場合に再利用する。"""
    root = Path(root).resolve()
    content_sha256 = dataset_content_sha256(root)
    datasets = ledger["datasets"]
    if dataset_id in datasets:
        existing = datasets[dataset_id]
        if existing["content_sha256"] != content_sha256:
            raise ValueError(f"データセット ID の登録内容が異なります: {dataset_id}")
        return existing

    info_path = root / "meta" / "info.json"
    info = load_manifest(info_path) if info_path.is_file() else {}
    record = {
        "root": str(root),
        "content_sha256": content_sha256,
        "version_label": version_label,
        "generation_ref": generation_ref,
        "total_episodes": info.get("total_episodes"),
        "total_frames": info.get("total_frames"),
    }
    datasets[dataset_id] = record
    return record
