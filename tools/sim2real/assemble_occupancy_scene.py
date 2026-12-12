#!/usr/bin/env python3
"""元画像、COLMAP 姿勢、3DGS、占有グリッドをシーン単位にまとめる。要 numpy。"""

import argparse
from datetime import datetime, timezone
import json
from pathlib import Path
import shutil
import subprocess
import sys
from tempfile import TemporaryDirectory

from check_occupancy_dataset import check_scene, hash_files, load_json, sha256, vertex_count


def write_json(path, data):
    path.write_text(json.dumps(data, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


def copy_colmap_inputs(raw_images, transforms_path, scene):
    transforms = load_json(transforms_path)
    images = sorted(path for path in raw_images.iterdir() if path.is_file())
    # ns-process-data images は入力を名前順に並べ、1 始まりの連番でコピーする。
    original_paths = {
        f"images/frame_{index:05d}{path.suffix}": f"images/{path.name}"
        for index, path in enumerate(images, 1)
    }
    for frame in transforms["frames"]:
        frame["file_path"] = original_paths[frame["file_path"]]
    references = {frame["file_path"] for frame in transforms["frames"]}
    if references != set(original_paths.values()) or len(references) != len(transforms["frames"]):
        raise ValueError(f"画像 {len(images)} 枚と COLMAP の姿勢 {len(transforms['frames'])} 件が対応しない")
    shutil.copytree(raw_images, scene / "images")
    if "ply_file_path" in transforms:
        sparse_ply = transforms_path.parent / transforms["ply_file_path"]
        if sparse_ply.name in {"splat.ply", "transforms.json", "up_axis.json", "meta.json"}:
            raise ValueError(f"疎点群のファイル名がシーンの構成要素と重なる: {sparse_ply.name}")
        shutil.copy2(sparse_ply, scene / sparse_ply.name)
        transforms["ply_file_path"] = sparse_ply.name
    write_json(scene / "transforms.json", transforms)
    return len(images)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path, help="データセットのルートディレクトリ")
    parser.add_argument("scene")
    parser.add_argument("file_id")
    parser.add_argument("images", type=Path, help="取得した画像ディレクトリ")
    parser.add_argument("transforms", type=Path, help="ns-process-data の transforms.json")
    parser.add_argument("ply", type=Path)
    parser.add_argument("--existing-run", type=Path, help="既存の占有 run をコピーする場合に指定")
    parser.add_argument("--up-axis", type=Path, help="既存の上向き推定 JSON")
    parser.add_argument("--dataparser-transforms", type=Path, help="学習時の座標変換をシーンの meta に記録する")
    parser.add_argument("--source-dataset", default="nerfstudio", help="meta に記録する配布元の名前")
    parser.add_argument("--subset-label", default="every 2nd frame (STEP=2)", help="meta に記録する間引き条件")
    args = parser.parse_args()
    if args.scene in {"", ".", ".."} or Path(args.scene).name != args.scene:
        parser.error("scene にはディレクトリ名を指定する")
    if args.existing_run and not args.up_axis:
        parser.error("--existing-run には --up-axis が必要")

    tools = Path(__file__).resolve().parent
    repo = tools.parent.parent
    root = args.root.resolve()
    destination = root / args.scene
    if destination.exists():
        parser.error(f"{destination} は作成済み")
    root.mkdir(parents=True, exist_ok=True)
    # 検証できたシーンだけをデータセットのルートに置く。
    with TemporaryDirectory(prefix=".occupancy-assembly-", dir=root.parent) as temporary:
        scene = Path(temporary) / args.scene
        (scene / "occupancy").mkdir(parents=True)
        image_count = copy_colmap_inputs(args.images, args.transforms, scene)
        ply = scene / "splat.ply"
        up_axis = scene / "up_axis.json"
        shutil.copy2(args.ply, ply)
        if args.up_axis:
            shutil.copy2(args.up_axis, up_axis)
        else:
            subprocess.run([sys.executable, "-B", tools / "recon_up_axis.py", ply, "--out", up_axis],
                           cwd=repo, check=True)
        if args.existing_run:
            run = scene / "occupancy" / args.existing_run.name
            shutil.copytree(args.existing_run, run)
        else:
            output = subprocess.check_output(
                [sys.executable, "-B", tools / "make_occupancy_gt.py", ply, up_axis,
                 "--out-dir", scene / "occupancy" / "{run_id}"],
                cwd=repo, text=True,
            )
            run = Path(output.strip())

        metadata = load_json(run / "meta.json")
        hashes = {key: sha256(path) for key, path in hash_files(scene, run).items()}
        if metadata["hashes"] != {"ply": hashes["splat_ply"], "up_axis_json": hashes["up_axis_json"]}:
            raise ValueError("占有 run の入力ハッシュがシーンの PLY・上向き推定 JSON と一致しない")
        git = {
            "sha": subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=repo, text=True).strip(),
            "dirty": bool(subprocess.check_output(["git", "status", "--porcelain"], cwd=repo)),
        }
        scene_meta = {
            "kind": "occupancy_dataset_scene",
            "scene": args.scene,
            "created_at": datetime.now(timezone.utc).isoformat(timespec="seconds").replace("+00:00", "Z"),
            "source": {
                "dataset": args.source_dataset,
                "capture": args.scene,
                "file_id": args.file_id,
                "subset": args.subset_label,
            },
            "git": git,
            "counts": {"images": image_count, "frames": image_count, "gaussians": vertex_count(ply)},
            "hashes": hashes,
            "occupancy": {
                "run_id": metadata["run_id"],
                "parameters": {key: metadata["parameters"][key] for key in ("voxel_size", "tau", "support_sigma")},
                "grid": {key: metadata["grid"][key] for key in ("dimensions", "voxel_size")},
                "stats": {key: metadata["stats"][key] for key in ("occupied_count", "occupancy_ratio")},
            },
        }
        if args.dataparser_transforms:
            scene_meta["nerfstudio_dataparser"] = load_json(args.dataparser_transforms)
        write_json(scene / "meta.json", scene_meta)
        if not check_scene(scene):
            return 1
        scene.rename(destination)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
