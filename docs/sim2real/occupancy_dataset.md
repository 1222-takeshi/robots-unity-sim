# 複数シーンの占有データセットを作る

Nerfstudio の公式サンプルから、元画像・COLMAP 姿勢・3DGS・占有グリッドを
シーン単位で揃える。占有の定義と生成時の既定値は [占有グリッドの生成手順](occupancy_gt.md) を参照する。
入力の来歴とハッシュは [記録仕様 v1](recording_spec.md) の考え方にそろえる。

## 配置

GPU ワークステーション上の `~/occupancy-dataset/<scene>/` に次を置く。

| パス | 内容 |
|---|---|
| `images/` | ZIP の `images/` から取得したサブセット。元ファイル名と内容を保つ |
| `transforms.json` | `ns-process-data images` で求めた姿勢。各フレームの `file_path` は元画像を参照する |
| `sparse_pc.ply` | `transforms.json` の `ply_file_path` が参照する COLMAP の疎点群 |
| `splat.ply` | `ns-export gaussian-splat` の出力 |
| `up_axis.json` | 同じ PLY に対する上向き推定 |
| `occupancy/<run_id>/` | `<run_id>` は `YYYYMMDDTHHMMSSZ_occupancy_gt`。密度と占有の NPY、run の `meta.json`、`up_axis.json`、`bev.png`、`slices.png` を含む |
| `meta.json` | シーン名、UTC の作成時刻、取得元と間引き、Git の SHA と dirty 状態、件数、5 ファイルの SHA-256、run の設定と統計 |

## 作成手順

段階0の環境と手順は GPU ワークステーションの `~/recon-trial-2026-11-28/trial_log.md` と
`scripts/env.sh`・`scripts/stage.sh` に記録してある。以降はこのリポジトリのルートで実行する。
段階0の環境スクリプトは `HOME` とキャッシュの場所を変更するため、作業パスは読み込み前に絶対パスで変数に入れる。

公開リポジトリに含まれないもの: 上の `trial_log.md`、試行側 `$trial/scripts/` の `env.sh`・`stage.sh`・
`colmap_compat.sh`、作業側 `$work/scripts/` の `fetch_subset.py`・`remotezip.py`・`recover_colmap_model.sh`、
venv 内の `sitecustomize.py`、`logs/` の実行ログ。
公開側からは確認できず、これらを使わない再現は確認していない。`remotezip.py` の由来とライセンスは未確認。
後述の表の Google Drive ファイル ID は Nerfstudio の `download_data.py`（Apache-2.0）に載っている ID と同じ。
サンプルデータ自体の利用条件は、この文書では確認していない。再配布や公開の前に配布元で確認する。

```bash
trial="$HOME/recon-trial-2026-11-28"
work="$HOME/recon-2b-2026-11-28"
dataset="$HOME/occupancy-dataset"
vegetation="$HOME/occupancy-gt/vegetation"
repo="$PWD"
python="$trial/venv/bin/python"
```

### 新規シーン

| シーン | Google Drive ファイル ID |
|---|---|
| library | `1Hjbh_-BuaWETQExn2x2qGD74UwrFugHx` |
| redwoods2 | `1rg-4NoXT8p6vkmbWxMOY6PSG4j3rfcJ8` |

候補だった storefront と poster は、配布元へのアクセスが 404 で取得できなかったため対象外とした。
このため対象シーンは、取得できた vegetation・library・redwoods2 の 3 シーンである。

1. `$work/scripts/` の `fetch_subset.py` と `remotezip.py` を使う。
   段階0のスクリプトを作業先にコピーし、画像のパターンをキャプチャ名と JPG／PNG に対応させた。
   ZIP の `<scene>/images/frame_*` を名前順に並べ、先頭から STEP=2 で取得する。
   HTTP Range で指定した画像と 1 件の `transforms.json` を読み、後者は
   `raw/transforms_bundled.json` に参照用として残す。

   ```bash
   scene=library
   file_id=1Hjbh_-BuaWETQExn2x2qGD74UwrFugHx
   scene_work="$work/$scene"
   "$python" -BI "$work/scripts/fetch_subset.py" "$scene" "$file_id" "$scene_work/raw" 2
   ```

2. 段階0の venv、CUDA 設定、COLMAP ラッパーを使う。このホストでは IPv6 が
   タイムアウトするため、取得には `remotezip.py` の IPv4 固定、Nerfstudio には
   venv 内の `sitecustomize.py` を使う。CUDA 拡張のキャッシュと Ninja は試行時のものを使う。
   COLMAP は取得した画像から姿勢を推定する。学習は splatfacto の 7000 iter とし、
   書き出しで自分のチェックポイントを読むときだけ `TORCH_FORCE_NO_WEIGHTS_ONLY_LOAD=1` を付ける。

   ```bash
   (
       source "$trial/scripts/env.sh"
       export TORCH_EXTENSIONS_DIR="$trial/home/.cache/torch_extensions/py310_cu130"
       mkdir -p "$scene_work"/{processed,outputs,exports}
       ns-process-data images --data "$scene_work/raw/images" --output-dir "$scene_work/processed" \
           --matching-method sequential --colmap-cmd "$trial/scripts/colmap_compat.sh" --verbose &&
       ns-train splatfacto --data "$scene_work/processed" --output-dir "$scene_work/outputs" \
           --experiment-name "$scene" --timestamp trial --max-num-iterations 7000 --vis tensorboard &&
       TORCH_FORCE_NO_WEIGHTS_ONLY_LOAD=1 ns-export gaussian-splat \
           --load-config "$scene_work/outputs/$scene/splatfacto/trial/config.yml" \
           --output-dir "$scene_work/exports"
   )
   ```

3. リポジトリの `assemble_occupancy_scene.py` を使う。
   `recon_up_axis.py` と `make_occupancy_gt.py` をそれぞれ既定値で実行する。
   生成先は組み立て中のシーンの `occupancy/{run_id}` とし、検証後にシーンごと
   データセットのルートに置く。ルートに同名のシーンがある場合は処理を止める。

   ```bash
   "$python" -B "$repo/tools/sim2real/assemble_occupancy_scene.py" \
       "$dataset" "$scene" "$file_id" "$scene_work/raw/images" \
       "$scene_work/processed/transforms.json" "$scene_work/exports/splat.ply" \
       --dataparser-transforms "$scene_work/outputs/$scene/splatfacto/trial/dataparser_transforms.json"
   ```

   `ns-process-data images` は入力を名前順に並べ、処理済み画像に
   `frame_00001` からの連番を付ける。組み立て時はこの順序で `file_path` を
   取得元のファイル名へ戻す。姿勢とカメラ内部パラメータは処理済み JSON の値を保つ。
   COLMAP の登録が欠けた場合は、全画像とフレームが対応するまで組み立てを止める。

   PLY は Nerfstudio の学習座標系にある。画像姿勢とグリッドを対応させるときは
   シーンの `meta.json` に転記した `nerfstudio_dataparser` の変換とスケールを使う。
   `transforms.json` の `applied_transform` を A、`nerfstudio_dataparser.transform` を
   D とすると、保存済みの各カメラ姿勢に左から D A⁻¹ を掛け、並進に
   `nerfstudio_dataparser.scale` を掛ける（A と D は最下行に `[0, 0, 0, 1]` を補う）。
   これで PLY と同じ座標系の姿勢になる。グリッドの原点と軸は占有 run の `meta.json` にある。

### COLMAP が複数のモデルを出力した場合

学習前に `Colmap matched ... images` の件数を確認する。redwoods2 では Nerfstudio が
`colmap/sparse/0` を読み、2 件の姿勢を出力した。同じ COLMAP 実行でできた
`colmap/sparse/1` の `images.bin` には 173 枚すべてが登録されていた。
最初の学習を中断し、モデル 0 とその `transforms.json` を `first-attempt/` に退避した。
`$work/scripts/recover_colmap_model.sh redwoods2 1` でモデル 1 を
`colmap/sparse/0` にコピーし、段階0と同じ
`bundle_adjuster --BundleAdjustment.refine_principal_point 1` で内部パラメータを調整した。
`ns-process-data images` に `--skip-colmap --skip-image-processing` を加えて
既存の画像と調整済みモデルから姿勢を再出力し、全 173 件を確認してから同じ設定で学習した。

### vegetation の組み立て

段階0で取得した 463 枚中 232 枚のサブセットと、新規に推定済みの COLMAP 姿勢を使う。
既存の PLY、上向き推定 JSON、占有 run はそのままコピーする。

```bash
"$python" -B "$repo/tools/sim2real/assemble_occupancy_scene.py" \
    "$dataset" vegetation 1wBhLQ2odycrtU39y2akVurXEAt9SsVI3 \
    "$trial/data/vegetation_raw/images" "$trial/data/vegetation_processed/transforms.json" \
    "$trial/exports/splat.ply" --up-axis "$vegetation/up_axis.json" \
    --existing-run "$vegetation/20261128T072223Z_occupancy_gt" \
    --dataparser-transforms "$trial/outputs/vegetation/splatfacto/trial/dataparser_transforms.json"
```

## 確認手順

`check_occupancy_dataset.py` は NumPy が必要。ルート直下の各シーンについて、
必須ファイル、画像とフレームの件数・参照、PLY の頂点数、NPY の形状と占有数、
シーンの `meta.json` にある SHA-256 を確認する。欠けや不整合があれば終了コード 1 を返す。
画質と占有率は記録として扱う。

```bash
"$python" -B "$repo/tools/sim2real/check_occupancy_dataset.py" "$dataset"
```

## サンプル記録（2026-11-28、GPU ワークステーション）

library は 398 枚中 199 枚、redwoods2 は 346 枚中 173 枚を取得した。
両シーンとも別々に 7000 iter 学習し、`step-000006999.ckpt` から PLY を書き出した。
実行ログは `~/recon-2b-2026-11-28/logs/` に残した。

| シーン | PLY・占有 run | 画像数 | フレーム数 | ガウシアン数 | グリッド寸法（u × h × v） | 占有ボクセル数 | 占有率 | チェック |
|---|---|---:|---:|---:|---|---:|---:|---|
| vegetation | 既存 | 232 | 232 | 534,709 | 214 × 132 × 228 | 97,776 | 1.5181% | OK |
| library | 新規 | 199 | 199 | 552,909 | 302 × 107 × 270 | 318,662 | 3.6524% | OK |
| redwoods2 | 新規 | 173 | 173 | 655,504 | 202 × 173 × 220 | 138,251 | 1.7982% | OK |

全シーンを組み立てた後、データセットのルートに対してチェックスクリプトを実行した。
終了コードは 0。以下は標準出力の全文。

```text
[library]
  OK images/
  OK transforms.json
  OK splat.ply
  OK up_axis.json
  OK meta.json
  OK occupancy/ の run 数 (1)
  OK 画像数、フレーム数、画像参照 (199)
  OK PLY の頂点数 (552909)
  OK occupancy/20261128T080932Z_occupancy_gt/density.npy
  OK occupancy/20261128T080932Z_occupancy_gt/occupancy.npy
  OK occupancy/20261128T080932Z_occupancy_gt/meta.json
  OK occupancy/20261128T080932Z_occupancy_gt/up_axis.json
  OK occupancy/20261128T080932Z_occupancy_gt/bev.png
  OK occupancy/20261128T080932Z_occupancy_gt/slices.png
  OK density.npy の形状 ([302, 107, 270])
  OK occupancy.npy の形状 ([302, 107, 270])
  OK 占有ボクセル数 (318662)
  OK SHA-256 splat_ply
  OK SHA-256 transforms_json
  OK SHA-256 up_axis_json
  OK SHA-256 occupancy_density
  OK SHA-256 occupancy_grid
  シーン判定 OK
[redwoods2]
  OK images/
  OK transforms.json
  OK splat.ply
  OK up_axis.json
  OK meta.json
  OK occupancy/ の run 数 (1)
  OK 画像数、フレーム数、画像参照 (173)
  OK PLY の頂点数 (655504)
  OK occupancy/20261128T080717Z_occupancy_gt/density.npy
  OK occupancy/20261128T080717Z_occupancy_gt/occupancy.npy
  OK occupancy/20261128T080717Z_occupancy_gt/meta.json
  OK occupancy/20261128T080717Z_occupancy_gt/up_axis.json
  OK occupancy/20261128T080717Z_occupancy_gt/bev.png
  OK occupancy/20261128T080717Z_occupancy_gt/slices.png
  OK density.npy の形状 ([202, 173, 220])
  OK occupancy.npy の形状 ([202, 173, 220])
  OK 占有ボクセル数 (138251)
  OK SHA-256 splat_ply
  OK SHA-256 transforms_json
  OK SHA-256 up_axis_json
  OK SHA-256 occupancy_density
  OK SHA-256 occupancy_grid
  シーン判定 OK
[vegetation]
  OK images/
  OK transforms.json
  OK splat.ply
  OK up_axis.json
  OK meta.json
  OK occupancy/ の run 数 (1)
  OK 画像数、フレーム数、画像参照 (232)
  OK PLY の頂点数 (534709)
  OK occupancy/20261128T072223Z_occupancy_gt/density.npy
  OK occupancy/20261128T072223Z_occupancy_gt/occupancy.npy
  OK occupancy/20261128T072223Z_occupancy_gt/meta.json
  OK occupancy/20261128T072223Z_occupancy_gt/up_axis.json
  OK occupancy/20261128T072223Z_occupancy_gt/bev.png
  OK occupancy/20261128T072223Z_occupancy_gt/slices.png
  OK density.npy の形状 ([214, 132, 228])
  OK occupancy.npy の形状 ([214, 132, 228])
  OK 占有ボクセル数 (97776)
  OK SHA-256 splat_ply
  OK SHA-256 transforms_json
  OK SHA-256 up_axis_json
  OK SHA-256 occupancy_density
  OK SHA-256 occupancy_grid
  シーン判定 OK
全体 OK（3 シーン、OK 3、NG 0）
```
