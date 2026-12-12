#!/usr/bin/env python3
"""Poly Haven の CC0 アセットを取得し、台帳に貼る Markdown 行を出力する。

使い方:
  python3 tools/fetch_polyhaven_asset.py <asset_id> [--kind model|hdri] [--res 1k] [--dest <配置先ルート>]
"""
import argparse
import datetime
import hashlib
import json
import re
import sys
import urllib.request
from pathlib import Path

API_URL = "https://api.polyhaven.com/files/{}"
PAGE_URL = "https://polyhaven.com/a/{}"
USER_AGENT = "polyhaven-asset-fetch/1.0"  # 既定の User-Agent は拒否されることがある
ASSET_DIR = "unity/Assets/ExternalAssets/PolyHaven"


def http_get(url):
    req = urllib.request.Request(url, headers={"User-Agent": USER_AGENT})
    with urllib.request.urlopen(req, timeout=60) as res:
        return res.read()


def select_files(info, kind, res):
    """取得対象のファイル情報（url, md5 など）の一覧を返す。"""
    if kind == "hdri":
        keys = [("hdri", "hdr")]
    else:
        keys = [("fbx", "fbx"), ("Diffuse", "jpg"), ("nor_gl", "jpg")]
    files = []
    for key, fmt in keys:
        try:
            files.append(info[key][res][fmt])
        except KeyError:
            sys.exit(f"エラー: {key}/{res}/{fmt} がありません")
    return files


def download(entry, out_dir):
    """1ファイルを取得する。md5 が一致した場合のみ保存する。"""
    url = entry["url"]
    name = url.rsplit("/", 1)[-1]
    data = http_get(url)
    expected = entry.get("md5")
    if expected and hashlib.md5(data).hexdigest() != expected:
        sys.exit(f"エラー: md5 不一致 {name}")
    (out_dir / name).write_bytes(data)
    status = "md5 OK" if expected else "md5 情報なし"
    print(f"取得: {name} ({len(data):,} bytes, {status})", file=sys.stderr)
    return name


def main():
    parser = argparse.ArgumentParser(description="Poly Haven の CC0 アセットを取得する")
    parser.add_argument("asset_id")
    parser.add_argument("--kind", choices=["model", "hdri"], help="省略時は自動判定")
    parser.add_argument("--res", default="1k", help="解像度（既定: 1k）")
    parser.add_argument("--dest", type=Path,
                        default=Path(__file__).resolve().parent.parent,
                        help="配置先ルート（既定: リポジトリのルート）")
    args = parser.parse_args()

    # パスや URL に使うため、ID の文字種を制限する
    if not re.fullmatch(r"[A-Za-z0-9_-]+", args.asset_id):
        sys.exit("エラー: asset_id に使えない文字が含まれています")

    try:
        info = json.loads(http_get(API_URL.format(args.asset_id)))
        kind = args.kind or ("hdri" if "hdri" in info else "model")
        files = select_files(info, kind, args.res)
        rel_dir = f"{ASSET_DIR}/{args.asset_id}/"
        out_dir = args.dest / rel_dir
        out_dir.mkdir(parents=True, exist_ok=True)
        names = [download(f, out_dir) for f in files]
    except (OSError, ValueError) as e:  # 通信・HTTP・JSON・書き込みの失敗
        sys.exit(f"エラー: {e}")

    if kind == "hdri":
        kind_label, spec = "HDRI", f"{args.res} / HDR"
    else:
        kind_label, spec = "モデル", f"{args.res} / FBX、JPG（Diffuse、Normal GL）"
    row = [
        args.asset_id, kind_label, PAGE_URL.format(args.asset_id), "CC0",
        datetime.date.today().isoformat(), spec, "なし", f"`{rel_dir}`",
        "、".join(f"`{n}`" for n in names),
    ]
    print("| " + " | ".join(row) + " |")


if __name__ == "__main__":
    main()
