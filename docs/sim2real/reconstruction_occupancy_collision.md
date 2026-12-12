# 占有グリッドからの簡易衝突形状の生成

状態: 確認手順と実施結果（2026-11-28）。シミュ基盤拡張・方向2（3D reconstruction
で実環境を再現）の段階2-d。既存の要件（requirements.md）、設計
（design.md）を変更しない。合否の数値基準は定めない（新しい数値基準は
作らない）。

## 1. 目的と範囲

- [reconstruction_alignment_collision.md](reconstruction_alignment_collision.md)
  （M3）の地面コライダに加えて、占有グリッドから地面以外の簡易衝突形状を
  自動生成する経路を足し、Unity で確認できるようにする。
- 入力は段階2-a の正解グリッド（[occupancy_gt.md](occupancy_gt.md)）。段階2-c の
  予測グリッド（float の確率の `.npy`）は、入力ファイルの差し替えだけで
  同じ経路にかけられる。
- 見た目は splat、物理は簡易形状とする前提は M3 から変えない。
- 座標系は段階2-a と同じ。原点は `ground_center`、軸は
  (`axis_u`, `up_axis`, `axis_v`) で、グリッド座標 (u, h, v) の点は PLY 座標で
  `origin + axis_u*u + up_axis*h + axis_v*v`。

## 2. 方法

### 2.1 二値化と粗視化

- グリッドが float なら `--tau` 以上を占有とする。値は 0〜1 であること。
  整数・真偽なら値（0 / 1）をそのまま占有とし、`--tau` は使わない。
- `--block` の大きさで各軸を区切り、区画内に占有が 1 つでもあれば占有とする
  （最大値プーリング）。端数は 0 で埋めて切り上げる。

### 2.2 箱への統合

1. (u, v) の列ごとに、h 方向の連続区間（ラン）を抜き出す。
2. 列のランの並び（シグネチャ）が同一で、u 方向に隣接する列を統合する。
3. その結果のうち、u の範囲とシグネチャが同一で、v 方向に隣接するものを
   統合する。
4. ランごとに 1 つの箱を作る。インデックス範囲を元のグリッドに戻し（0 で
   埋めた部分は含めない）、中心と大きさをグリッド座標で計算する。

- 中心は `first_voxel_center + (i0+i1)/2 * voxel_size`、大きさは
  `(i1-i0+1) * voxel_size`（各軸共通。i0、i1 は両端を含むインデックス）。
- 箱どうしは重ならない。箱の和はプーリング後の占有を元のグリッドの範囲に
  切ったものと一致する。
- 箱の並びは元のインデックスの (k0, i0, j0, k1, i1, j1) の昇順
  （i、j、k はそれぞれ u、h、v）。同じ入力とパラメータなら同じ並びになる。
- 箱はグリッドの軸に平行な直方体に限る。回転した形状は作らない。
- 箱の数を最小にする方法ではない。

### 2.3 プローブ対象の選び方

1. 全部の箱を、上面の面積（su × sv）が大きい順、上面が高い（h の上限が
   大きい）順、グリッドの (u, v) の範囲（`grid.bounds`）の中心に近い順に
   並べる。それでも同じなら箱の添字順。
2. 先頭から順に、その箱の上面中心から水平距離 `--probe-radius` 以内に、
   その箱より上面が高い箱が無いかを調べる。距離は点と相手の箱の水平面上の
   矩形との距離で、矩形の内側は 0。ちょうど半径の距離は「以内」とする。
3. 最初に条件を満たした箱を対象にする。無ければ `probe_target` を null にし、
   `stats.probe_target_found` を false にする（道具はエラーにしない）。

この規則は箱だけを見る。地面コライダは考慮しない（§7）。

## 3. 道具の使い方

`tools/sim2real/occupancy_to_boxes.py`（numpy が必要）。位置引数は段階2-a の
run ディレクトリで、`meta.json` とグリッドの `.npy`（軸順 `[u, h, v]`、
形は `grid.dimensions`）を読む。

```bash
run="$HOME/occupancy-gt/vegetation/<run_id>"
python="$HOME/recon-trial-2026-11-28/venv/bin/python"
"$python" -B tools/sim2real/occupancy_to_boxes.py "$run" \
  --block <倍率> --probe-radius <半径> --out "$HOME/occupancy-boxes/<名前>/boxes.json"
```

| パラメータ | 既定 | 内容 |
|---|---|---|
| `--grid-file` | `occupancy.npy` | run ディレクトリ内のグリッドのファイル名 |
| `--tau` | 0.5 | float のグリッドを二値化する閾値（0〜1） |
| `--block` | 1 | 最大値プーリングの倍率（1 以上の整数） |
| `--probe-radius` | 0.5 | プローブ球の半径（グリッドの長さ単位） |
| `--out` | なし（必須） | 出力 JSON のパス。既にある場合はエラー |

`--block` と `--probe-radius` は対象の長さの単位と細かさに依存するため、
シーンごとに指定する。

予測グリッドを使う場合は、同じグリッド定義の `.npy` を run ディレクトリ
（`meta.json` があるディレクトリ）に置き、`--grid-file` で指定する。

出力 JSON の項目（座標はグリッド座標 [u, h, v]。`grid` を除く）：

| キー | 内容 |
|---|---|
| `kind` | `occupancy_boxes` |
| `source` | 入力の `run_id`、`grid_file`、`hashes`（グリッドと meta.json の SHA-256） |
| `parameters` | `block`、`tau`、`probe_radius`、`grid_file` |
| `grid` | meta.json のグリッド定義（原点と軸は PLY 座標） |
| `stats` | `occupied_voxels_raw`（プーリング前）、`occupied_voxels`（プーリング後）、`column_runs`、`boxes`、`probe_target_found` |
| `boxes` | 箱ごとの `center` と `size` |
| `probe_target` | `box_index`（`boxes` の添字）、`top_center`、`top`（上面の h）。無ければ null |
| `git` | 実行時の `sha` と `dirty` |

## 4. Unity 側の手順

エディタでプロジェクトを閉じた状態で、リポジトリのルートから実行する。
作業ディレクトリには次を置く。

- `splat.ply`：グリッドの生成に使った PLY。
- `align.json`：グリッドの生成に使った上向き推定 JSON（run ディレクトリの
  `up_axis.json`）。
- `boxes.json`：§3 の出力。

```bash
UNITY=/Applications/Unity/Hub/Editor/6000.0.85f1/Unity.app/Contents/MacOS/Unity
WORK="$HOME/s2r-work/recon-unity"

# 1. 推定は済んでいるものを使う（$WORK/align.json）

# 2. 確認シーンを生成する
RECON_PLY_PATH="$WORK/splat.ply" RECON_ALIGN_JSON="$WORK/align.json" \
  RECON_BOXES_JSON="$WORK/boxes.json" \
  "$UNITY" -batchmode -quit -projectPath "$PWD/unity" \
  -executeMethod Robots.Environments.Recon.Editor.ReconOccupancySetup.SetupScene \
  -logFile -

# 3. 検証用の Mac プレイヤーをビルドする
RECON_BUILD_PATH="$WORK/ReconOccupancy.app" \
  "$UNITY" -batchmode -quit -projectPath "$PWD/unity" \
  -executeMethod Robots.Environments.Recon.Editor.ReconOccupancySetup.BuildMacPlayer \
  -logFile -

# 4. プレイヤーを実行する（描画するため -batchmode / -nographics は付けない）
open -W -n "$WORK/ReconOccupancy.app" --args -reconOut "$WORK/out-occ"
```

エディタのメニューは Robots/Environments/Recon/ の下の
「Setup occupancy scene」と「Build occupancy Mac player」。

| 環境変数 | 必須 | 内容 |
|---|---|---|
| `RECON_PLY_PATH` | シーン生成 | PLY の絶対パス |
| `RECON_ALIGN_JSON` | シーン生成 | 上向き推定 JSON。軸が箱の JSON と一致しなければ失敗 |
| `RECON_BOXES_JSON` | シーン生成 | §3 の出力 JSON。箱が 0 件、または `probe_target` が null なら失敗 |
| `RECON_BUILD_PATH` | ビルド | プレイヤーの出力先 |
| `RECON_GROUND_THICKNESS` | 任意 | 地面コライダの厚み。既定 1.0 |
| `RECON_PROBE_RADIUS` | 任意 | プローブの半径。0 か未指定なら箱の JSON の `parameters.probe_radius` |
| `RECON_PROBE_DROP` | 任意 | 対象の上面からプローブ下端までの高さ。既定は半径の 10 倍 |

- `RECON_PROBE_RADIUS` を `--probe-radius` より大きくすると、対象の周囲に
  高い箱が無いことが保証されない。半径を変える場合は §3 からやり直す。
- 生成されるシーンは
  `unity/Assets/Environments/Recon/Scenes/ReconOccupancy.unity`。
  `RECON_PLY_PATH` の絶対パスがシーンに保存されるため、コミットしない。
  M3 の `ReconEnvironment.unity` は変更しない。
- `open -W` はプレイヤーの終了コードを返さないため、成否は `result.json` の
  `success` で判断する（プレイヤーは成功で 0、失敗で 2 を返す）。

シーンの構成：

- `GaussianSplat` と `GroundCollider` は M3 と同じ作り方。
- `OccupancyColliders` の下に、チャンクごとの `BoxCollider` と表示用の
  代理メッシュを置く。チャンクは箱の中心の (u, v) を一辺
  `32 * voxel_size` のタイルに分けたもので、表示と物理の実装上の区切り。
  形状は変えない。

## 5. 検証方法

M3 と同じく、目視とプローブの記録の 2 本立てとする。

### 5.1 表示の確認

- 占有の箱は水色、地面コライダは橙色の半透明の代理メッシュで表示される。
- `occ_view_0.png` 〜 `occ_view_4.png`（方位角 0/90/180/270 度・仰角 20 度と、
  方位角 45 度・仰角 45 度）で、代理メッシュが splat の地物に重なるかを
  目視する。

### 5.2 物理の確認

- 対象の箱の上面中心の真上から球（プローブ）を落とし、静止位置を記録する。
- 速度が 0.01 未満の状態が 0.5 秒続いたら静止とみなす。20 秒で打ち切り、
  `targetTopY - 5` より下に落ちた場合もすり抜けとして打ち切る。
- `probe_view.png` で静止後のプローブと対象の箱を目視する。
- 確かめられるのは対象の箱 1 つと球の衝突だけで、箱の全体が再構成に
  合っているかは 5.1 の目視で判断する。

`result.json` の項目：

| 項目 | 内容 |
|---|---|
| `success` | 読み込み、スクリーンショット取得、`probeSettled` がすべて成立 |
| `splatCount` | 読み込んだガウシアン数 |
| `boxCount`, `chunkCount` | 箱の数とチャンクの数 |
| `boundsCenter`, `boundsSize` | splat のローカル bounds |
| `upAxis` | シーン生成に使った上向き（PLY の座標系） |
| `angleToDeclaredDeg` | 上向きと公称軸のなす角 [deg] |
| `targetBoxIndex` | プローブ対象の箱の添字 |
| `targetTopY` | 対象の上面のワールド Y |
| `expectedRestY` | 静止時の球の中心の期待値（`targetTopY` + 半径） |
| `probeStartY` | 落下開始時の球の中心の Y |
| `probeRestY` | 静止（または打ち切り）時の球の中心の Y |
| `probeDeltaY` | `probeRestY - expectedRestY` |
| `probeSettled` | 静止条件を満たし、`probeDeltaY` の絶対値が半径の 0.5 倍以下 |
| `screenshots` | 保存したファイル名 |
| `screenWidth`, `screenHeight` | 画面の大きさ |
| `graphicsDeviceName`, `graphicsDeviceType` | 描画デバイス |
| `workingSetBytes` | メモリ使用量 |
| `error` | 失敗の理由（成功なら空） |

`probeSettled` の判定条件は M3 の確認と同じものを使う。

## 6. 結果（サンプル）

2026-11-28 に実施した。環境は M3 と同じで、Apple Silicon の Mac（Metal）、
Unity 6000.0.85f1、検証用プレイヤー（3024×1898）。対象は公開サンプル
vegetation の段階2-a の正解グリッド（run `20261128T072223Z_occupancy_gt`、
グリッド 214×132×228、占有 97,776 ボクセル）で、パラメータは
`--block 3 --probe-radius 0.2`、他は既定値とした。

- 箱の生成：プーリング後の占有は 22,196 ボクセル、列ランは 10,513、
  箱は 10,264 個になった。参考に `--block 1`（粗視化なし）では列ラン
  47,782、箱 44,760 個で、この種の細かい再構成では粗視化が実質的に
  必要になる。
- プローブ対象：規則で選ばれた箱は添字 5907、中心はグリッド座標
  [18.037, 2.801, 4.461]、大きさ [0.6, 1.2, 0.6]、上面の h は 3.401。
  上面のワールド Y は 1.529 で、地面コライダの上面（M3 の記録で
  -1.872）より上にある。
- Unity 側：チャンクは 54 個。読み込んだガウシアン数は 534,709 で
  PLY と一致した。
- 物理の確認：プローブ（半径 0.2、落下高さ 2.0）を対象の上面中心の
  真上から落とした。静止位置の中心 Y は 1.7289845 で、期待値との差
  （`probeDeltaY`）は約 0（-3.6e-7）。`probeSettled` と `success` は
  どちらも true で、`probe_view.png` でもプローブが箱の上に載って
  いることを目視した。
- 表示の確認：周回スクリーンショットで、水色の代理メッシュの集まりが
  植生の本体の広がりに重なることを確認した。グリッドの範囲の外にある
  背景側の splat には箱が無い。
- 記録：`result.json` とスクリーンショットは Mac の
  `~/s2r-work/recon-unity/out-occ/` に保存した（リポジトリには
  入れない）。`boxes.json` は GPU ワークステーションの `~/occupancy-boxes/vegetation/` と
  Mac の `~/s2r-work/recon-unity/boxes.json` にある。

所見：

- 箱 1 万個規模でも、シーン生成・ビルド・実行は実用的な時間で終わった
  （プレイヤーのワーキングセットは約 400 MB）。ただし生成シーンの
  ファイルは約 21 MB になる。
- プローブ撮影の視点は対象に近いため、周囲の splat が手前に大きく
  写り、接触面そのものは鮮明には見えない。静止位置の数値が主たる
  証跡になる。

## 7. 限界

- 植生のような細かい再構成では箱の数が多くなる。`--block` はそのための
  粗視化のパラメータで、大きくするほど形状は外側へ膨らむ。
- 箱は占有の外形の近似でしかない。占有はガウシアンの密度を閾値で切った
  もので、実物の表面とは一致しない。
- 地面コライダと箱が重なる領域がある。地面平面より下にも箱ができる。
- プローブ対象の選び方は地面コライダを考慮しない。対象の上面が地面平面
  より下になると、プローブは地面コライダで止まり、確認は失敗になる。
  `result.json` の `targetTopY` と地面の高さを見比べて切り分ける。
- プローブ撮影の視点は固定のため、周囲の高い箱で対象が隠れる場合がある。
- 長さの単位は PLY の座標のままで、実寸合わせはしていない。

## 8. 関連 Issue

- 段階2-a：占有グリッドの正解データ
- 段階2-c：占有グリッドの予測
- 本書
