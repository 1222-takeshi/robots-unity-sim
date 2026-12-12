# 3DGS から占有グリッドの正解データを生成する

3DGS の PLY と上向き推定の結果を入力とし、占有グリッドと確認用画像を run 単位で残す。
run 名と入力の来歴は [記録仕様 v1](recording_spec.md) の考え方にそろえる。

## 占有の定義

- 座標系：上向き推定 JSON（tools/sim2real/recon_up_axis.py の出力）が与える枠を使う。原点 = `ground_center`、軸は `axis_u`・`up_axis`・`axis_v`。点 p の座標は u = (p−c)·axis_u、h = (p−c)·up_axis、v = (p−c)·axis_v。
- グリッド範囲：u は JSON の `range_u`、v は JSON の `range_v`（いずれも extent_percentile=1 の範囲）。h はガウシアン中心の h の 1〜99 パーセンタイル（生成スクリプトが計算し meta に記録する）。範囲の外にある中心を持つガウシアンは寄与しない。パーセンタイルで範囲を取るのは、外れ値のガウシアンに引きずられてグリッドが広がりすぎるのを避けるためである。
- ボクセルサイズはパラメータ `--voxel-size`（既定 0.1、PLY の単位系のまま。サンプルの PLY は SfM 由来の任意単位で、実寸との対応は実シーン段階で別途合わせる）。
- ガウシアンの形：中心 μ = (x, y, z)、σ_i = exp(scale_i)、回転は rot_0..3 を (w, x, y, z) として正規化し R を作る。共分散 Σ = R diag(σ²) Rᵀ。不透明度 α = sigmoid(opacity)。
- ボクセル体積での積分の近似として、共分散を広げる：Σ' = Σ + (voxel_size²/12)・I。
- ボクセルの値 V = min(1, Σ_g α_g · exp(−½ (x−μ)ᵀ Σ'⁻¹ (x−μ)))。x はボクセル中心。合計は PLY の出現順に float32 で積算する（再生成でビット一致させるため）。寄与の計算範囲はマハラノビス距離 ≤ `--support-sigma`（既定 3.0）までとする（計算量を抑えるための打ち切り）。
- 占有は V ≥ `--tau`（既定 0.5）で判定する。
- パラメータ（voxel-size、tau、support-sigma）はすべて CLI 引数で与え、meta.json に記録する。既定値は上記の汎用の値だけであり、特定のシーンに合わせた値は持たない。

各軸のボクセル数は範囲の幅をボクセルサイズで割って切り上げる。端数は両端に等分し、
固定サイズのボクセルで範囲全体を覆いつつ、すべてのボクセル中心を範囲内に置く。
`grid.first_voxel_center` から各軸のインデックス × ボクセルサイズを足すと中心座標が得られる。
h のパーセンタイルは全ガウシアン中心から線形補間で求める。幅が 0 以下の軸があれば生成を止める。

## 入力と生成手順

PLY の `vertex` に `x/y/z`・`scale_0..2`・`rot_0..3`・`opacity` が必要。
確認用レンダリングは色の球面調和係数 `f_dc_0..2` と、あれば `f_rest_*` も読む。
上向き推定 JSON は同じ PLY に対する `recon_up_axis.py` の出力を使う。
新たに推定する場合は `--extent-percentile 1` で実行する。

生成には numpy・Pillow・plyfile、確認用レンダリングには加えて CUDA 対応の
torch・gsplat が必要。以下はリポジトリのルートで実行したサンプルの手順である。
`--out-dir` の `{run_id}` は開始時刻（UTC）の `YYYYMMDDTHHMMSSZ_occupancy_gt` に置換される。
出力先は未作成のディレクトリを指定する。

```bash
trial="$HOME/recon-trial-2026-11-28"
sample="$HOME/occupancy-gt/vegetation"
python="$trial/venv/bin/python"
ply="$trial/exports/splat.ply"
run=$("$python" -B tools/sim2real/make_occupancy_gt.py "$ply" "$sample/up_axis.json" \
    --voxel-size 0.1 --tau 0.5 --support-sigma 3.0 --out-dir "$sample/{run_id}")
```

## 出力と確認手順

| ファイル | 内容 |
|---|---|
| `density.npy` | 値 V（float32）。軸順は `[u, h, v]` |
| `occupancy.npy` | 占有（uint8 の 0/1）。軸順は密度と同じ |
| `up_axis.json` | 入力 JSON のコピー |
| `meta.json` | run ID・開始時刻・Git の SHA と dirty 状態・seed（null）・入力の SHA-256・パラメータ・グリッド定義（軸順を含む）・統計・生成に要した秒数 |
| `bev.png` | h 方向の最大値を取り、左に占有、右に密度を並べた図 |
| `slices.png` | h の範囲の 25%・50%・75% に最も近い中心を通る水平スライス（占有） |
| `topdown.png` | 確認用スクリプトで作る PLY の真上からの画像 |
| `compare.png` | 左に占有の BEV、右に `topdown.png` を並べた確認用画像 |

1. `bev.png` と `slices.png` を開き、占有の分布と高さによる違いを見る。
   画像の右が +u、上が +v。白は占有（密度 BEV では値 1）を表す。
2. 真上画像を作る。カメラは `ground_center` の上向き軸上から見下ろし、
   正射影で `range_u × range_v` を収める。画像の向きは BEV と同じ。
   サンプルでは学習試行の venv の Ninja と CUDA 拡張キャッシュを使った。

   ```bash
   time env PATH="$trial/venv/bin:$PATH" \
       TORCH_EXTENSIONS_DIR="$trial/home/.cache/torch_extensions/py310_cu130" \
       "$python" -B tools/sim2real/render_splat_topdown.py "$ply" "$run/up_axis.json" \
       --out "$run/topdown.png"
   ```

3. 占有の BEV を比較用に拡大し、真上画像と並べて地物の位置を確認する。
   真上画像は PLY 全体の色と不透明度による描画で、占有には範囲内の中心と閾値を使う。

   ```bash
   time "$python" -B - "$run" <<'PY'
   from pathlib import Path
   import sys

   import numpy as np
   from PIL import Image

   run = Path(sys.argv[1])
   topdown = Image.open(run / 'topdown.png').convert('RGB')
   occupancy = np.load(run / 'occupancy.npy')
   bev = Image.fromarray(occupancy.max(axis=1).T[::-1] * 255)
   bev = bev.resize(topdown.size, Image.Resampling.NEAREST)
   width, height = topdown.size
   compare = Image.new('RGB', (2 * width + 8, height))
   compare.paste(bev, (0, 0))
   compare.paste(topdown, (width + 8, 0))
   compare.save(run / 'compare.png')
   PY
   ```

4. 同じ入力とパラメータで別のディレクトリに生成し、両方の NPY の SHA-256 を照合する。

   ```bash
   repeated=$("$python" -B tools/sim2real/make_occupancy_gt.py "$ply" "$sample/up_axis.json" \
       --voxel-size 0.1 --tau 0.5 --support-sigma 3.0 --out-dir "$sample/regenerated/{run_id}")
   for file in density.npy occupancy.npy; do
       sha256sum "$run/$file" "$repeated/$file"
       cmp "$run/$file" "$repeated/$file" || break
   done
   ```

## サンプル記録

- 入力は `~/recon-trial-2026-11-28/exports/splat.ply` と
  `~/occupancy-gt/vegetation/up_axis.json`。
- 生成先は `~/occupancy-gt/vegetation/20261128T072223Z_occupancy_gt/`。
  再生成先は `~/occupancy-gt/vegetation/regenerated/20261128T072258Z_occupancy_gt/`。
- ボクセルサイズ 0.1、閾値 0.5、打ち切り 3.0。地面は 5 パーセンタイル、水平範囲は
  1〜99 パーセンタイル。高さの範囲は約 −8.5636〜4.5648（PLY の任意単位）。

| 項目 | 結果 |
|---|---:|
| グリッド寸法（u × h × v） | 214 × 132 × 228 |
| ボクセル数 | 6,440,544 |
| 占有ボクセル数 | 97,776 |
| 占有率 | 1.5181% |
| 最大密度 | 1.0 |
| ガウシアン数（全体／範囲内） | 534,709／509,537 |
| 生成時間（メタデータの書き出し直前まで） | 初回 8.27 秒／再生成 8.18 秒 |
| 真上画像の生成時間（CUDA 拡張の再ビルドを含む） | 93.74 秒 |
| 比較画像の生成時間 | 0.24 秒 |

初回のレンダリングでは Ninja が PATH 上になかった。学習試行の venv の bin と
CUDA 拡張キャッシュを指定し、拡張の再ビルドを経てレンダリングできた。
比較画像では左下から中央にかけての大きな空隙が両方の画像で同じ位置に見える。

両方の NPY で初回と再生成の SHA-256 が一致した。

| ファイル | SHA-256 |
|---|---|
| `density.npy` | `2b15f0a2ae198e0fe3ab31e6d2e4d9a61df590d958da9d2f7df06b0e36fdb0ce` |
| `occupancy.npy` | `9fdb88637f941fb130bcc33cbf4c778285773602b15c48c5fb41a43a02f65813` |
