#!/usr/bin/env python3
"""シーンの占有データセットに欠けや不整合がないか確認する。要 numpy。"""

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np


def sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def vertex_count(path):
    with path.open("rb") as stream:
        if stream.readline().strip() != b"ply":
            raise ValueError("PLY の先頭行が不正")
        count = None
        for line in stream:
            columns = line.split()
            if columns == [b"end_header"] and count is not None:
                return count
            if columns[:2] == [b"element", b"vertex"]:
                count = int(columns[2])
                if count < 0:
                    raise ValueError("PLY の頂点数が負")
            if columns == [b"end_header"]:
                break
    raise ValueError("PLY のヘッダに element vertex または end_header がない")


def load_json(path):
    return json.loads(path.read_text(encoding="utf-8"))


def hash_files(scene, run):
    return {
        "splat_ply": scene / "splat.ply",
        "transforms_json": scene / "transforms.json",
        "up_axis_json": scene / "up_axis.json",
        "occupancy_density": run / "density.npy",
        "occupancy_grid": run / "occupancy.npy",
    }


def check_scene(scene):
    print(f"[{scene.name}]")
    results = []

    def check(label, verify):
        try:
            detail = verify()
        except (OSError, ValueError, TypeError, KeyError, IndexError, EOFError) as exc:
            print(f"  NG {label} ({exc})")
            results.append(False)
        else:
            print(f"  OK {label}" + (f" ({detail})" if detail else ""))
            results.append(True)

    def equal(actual, expected):
        if actual != expected:
            raise ValueError(f"実測 {actual!r} / 記録 {expected!r}")
        return actual

    def existing(path, directory=False):
        if not (path.is_dir() if directory else path.is_file()):
            raise ValueError("見つからない")

    check("images/", lambda: existing(scene / "images", directory=True))
    for name in ("transforms.json", "splat.ply", "up_axis.json", "meta.json"):
        check(name, lambda: existing(scene / name))

    runs = sorted(path for path in (scene / "occupancy").glob("*_occupancy_gt") if path.is_dir())
    check("occupancy/ の run 数", lambda: equal(len(runs), 1))

    def scene_meta():
        return load_json(scene / "meta.json")

    def check_images():
        filenames = {f"images/{path.name}" for path in (scene / "images").iterdir() if path.is_file()}
        frames = load_json(scene / "transforms.json")["frames"]
        counts = scene_meta()["counts"]
        equal(len(filenames), counts["images"])
        equal(len(frames), counts["frames"])
        equal(len(filenames), len(frames))
        references = {frame["file_path"] for frame in frames}
        if references != filenames:
            raise ValueError(
                f"画像参照なし {len(filenames - references)} 件 / 画像なし {len(references - filenames)} 件"
            )
        return len(frames)

    check("画像数、フレーム数、画像参照", check_images)
    check("PLY の頂点数", lambda: equal(vertex_count(scene / "splat.ply"), scene_meta()["counts"]["gaussians"]))

    if len(runs) == 1:
        run = runs[0]
        for name in ("density.npy", "occupancy.npy", "meta.json", "up_axis.json", "bev.png", "slices.png"):
            check(f"occupancy/{run.name}/{name}", lambda: existing(run / name))

        def run_meta():
            return load_json(run / "meta.json")

        def load_array(name):
            array = np.load(run / name, mmap_mode="r", allow_pickle=False)
            if isinstance(array, np.lib.npyio.NpzFile):
                array.close()
                raise ValueError("NPY 配列を読み込めない")
            return array

        for name in ("density.npy", "occupancy.npy"):
            check(f"{name} の形状", lambda: equal(list(load_array(name).shape), run_meta()["grid"]["dimensions"]))
        check("占有ボクセル数", lambda: equal(
            int(np.count_nonzero(load_array("occupancy.npy"))), run_meta()["stats"]["occupied_count"]
        ))
        paths = hash_files(scene, run)
    else:
        paths = {key: path for key, path in hash_files(scene, scene).items() if path.suffix != ".npy"}

    for key, path in paths.items():
        def verify_hash():
            equal(sha256(path), scene_meta()["hashes"][key])

        check(f"SHA-256 {key}", verify_hash)

    passed = all(results)
    print(f"  シーン判定 {'OK' if passed else 'NG'}")
    return passed


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path, help="データセットのルートディレクトリ")
    args = parser.parse_args()

    try:
        scenes = sorted(path for path in args.root.iterdir() if path.is_dir())
    except OSError as exc:
        print(f"NG {args.root} ({exc})")
        return 1
    if not scenes:
        print(f"NG {args.root} にシーンがない")
        return 1

    passed = sum(check_scene(scene) for scene in scenes)
    failed = len(scenes) - passed
    print(f"全体 {'NG' if failed else 'OK'}（{len(scenes)} シーン、OK {passed}、NG {failed}）")
    return int(failed > 0)


if __name__ == "__main__":
    raise SystemExit(main())
