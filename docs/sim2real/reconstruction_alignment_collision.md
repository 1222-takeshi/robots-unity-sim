# 3D 再構成の上向き合わせと簡易衝突形状

状態: 確認手順と実施結果（2026-11-28）。シミュ基盤拡張・方向2（3D reconstruction
で実環境を再現）の M3。既存の要件（requirements.md）、設計（design.md）を
変更しない。合否の数値基準は定めない（新しい数値基準は作らない）。

## 1. 目的と範囲

- [reconstruction_unity_import.md](reconstruction_unity_import.md)（取り込み
  確認）の続き。
- 方向2は、まずサンプル／オープンデータで一周（再構成 → Unity 化 → 既存
  シナリオ実行）を通すことを先にし、実シーンの撮影は後段とする。
- 本書の対象は次の2つ。
  - M3-a：上向き合わせ（再構成全体が傾いて見えることへの対処）。
  - M3-b：簡易衝突形状の併置と、物理の確認方法。
- 既存シナリオの実行は本書の範囲外で、最終段として別に扱う。
- 見た目は splat、物理は簡易形状とする前提
  （撮影手順（見た目は splat））は変えない。

## 2. 上向き合わせの方法

- PLY の全点の位置（x/y/z）を主成分分析し、最も平たい方向（共分散行列の
  最小固有値の固有ベクトル）を上向きとする。床や机面のように水平な広がりが
  支配的なシーンでは、点の分布は上下方向に最も薄くなる、という考えによる。
  壁が支配的な場合や、縦横の広がりに差が小さい場合はこの前提が成り立たない
  ため、固有値とスクリーンショットで確認する。
- 固有ベクトルは符号が定まらないので、公称軸との内積が正になる向きに
  揃える。公称軸と推定した上向きのなす角も出力する。
- 公称軸は、`--declared-axis` の指定があればそれを、無ければ PLY ヘッダの
  コメント `Vertical Axis: x|y|z` を使う。両方あって値が異なる場合は、
  警告を出して `--declared-axis` を優先する。
- コメントが無い PLY（例：Gaussian-SLAM の出力 PLY）では
  `--declared-axis` での明示指定が必須で、指定が無ければ道具は理由を示して
  止まる（終了コード 1）。
- Unity では `GaussianSplat` オブジェクトの回転を
  `Quaternion.FromToRotation(up_axis, Vector3.up)` にする。PLY の座標は
  そのまま Unity のローカル座標になる（ローダ側の軸変換はない）ため、
  オブジェクトの回転だけで全体が回る。PLY は書き換えない。
- これは上向きを +Y に合わせる最小回転で、鉛直軸まわりの向き（ヨー）は
  定まらない。向きが必要な場合は、回転後に Y 軸まわりの回転を手で加える。
  このとき地面コライダなども一緒に回す。
- 代替手順（書き出し側で合わせる）：再構成の書き出し前に、学習・編集側の
  ツールで上向きと原点を合わせてから PLY を出力する。その PLY を本書の道具に
  かけると、公称軸とのなす角で合っているかを確かめられる。ヘッダの
  `Vertical Axis` が回転後の座標と一致していることも確認する。

## 3. 道具の使い方

`tools/sim2real/recon_up_axis.py`（Python 標準ライブラリのみ）。入力は
binary_little_endian の PLY で、property がすべて float のもの。

```bash
python3 tools/sim2real/recon_up_axis.py \
  "$HOME/s2r-work/recon-unity/splat.ply" \
  --out "$HOME/s2r-work/recon-unity/align.json"
```

| パラメータ | 既定 | 内容 |
|---|---|---|
| `--declared-axis` | なし | 公称の上向き軸（`x` / `y` / `z`）。省略時はヘッダのコメントを使う。コメントが無い PLY では必須 |
| `--ground-percentile` | 5 | 地面の高さに使う、上向き方向の射影のパーセンタイル |
| `--extent-percentile` | 1 | 水平方向の範囲を決めるとき、両端から切るパーセンタイル |
| `--out` | なし | 出力先。省略時は標準出力 |

出力 JSON の項目（座標はすべて PLY の座標系）：

| キー | 内容 |
|---|---|
| `splat_count` | 頂点（ガウシアン）の数 |
| `eigenvalues` | 共分散行列の固有値（昇順） |
| `up_axis` | 推定した上向き（単位ベクトル） |
| `declared_vertical_axis` | 公称の上向き軸（`x` / `y` / `z`） |
| `declared_axis_source` | 公称軸の出どころ（`option`：`--declared-axis`、`header`：ヘッダのコメント） |
| `angle_to_declared_deg` | 推定した上向きと公称軸のなす角 [deg] |
| `ground_offset` | 地面平面の `up_axis` 方向の位置 |
| `ground_center` | 点の平均を地面平面へ下ろした点 |
| `axis_u` | 水平基底（分布が最も広い方向） |
| `axis_v` | 水平基底（`cross(axis_u, up_axis)`） |
| `range_u`, `range_v` | `ground_center` から見た各水平基底方向の範囲 [下限, 上限] |
| `ground_percentile`, `extent_percentile` | 使ったパラメータ |

## 4. Unity 側の手順

エディタでプロジェクトを閉じた状態で、リポジトリのルートから実行する。

```bash
UNITY=/Applications/Unity/Hub/Editor/6000.0.85f1/Unity.app/Contents/MacOS/Unity
WORK="$HOME/s2r-work/recon-unity"

# 1. 上向きと地面平面を推定する
python3 tools/sim2real/recon_up_axis.py "$WORK/splat.ply" --out "$WORK/align.json"

# 2. 確認シーンを生成する
RECON_PLY_PATH="$WORK/splat.ply" RECON_ALIGN_JSON="$WORK/align.json" \
  "$UNITY" -batchmode -quit -projectPath "$PWD/unity" \
  -executeMethod Robots.Environments.Recon.Editor.ReconEnvironmentSetup.SetupScene \
  -logFile -

# 3. 検証用の Mac プレイヤーをビルドする
RECON_BUILD_PATH="$WORK/ReconEnvironment.app" \
  "$UNITY" -batchmode -quit -projectPath "$PWD/unity" \
  -executeMethod Robots.Environments.Recon.Editor.ReconEnvironmentSetup.BuildMacPlayer \
  -logFile -

# 4. プレイヤーを実行する（描画するため -batchmode / -nographics は付けない）
open -W -n "$WORK/ReconEnvironment.app" --args -reconOut "$WORK/out-env"
```

| 環境変数 | 必須 | 内容 |
|---|---|---|
| `RECON_PLY_PATH` | シーン生成 | PLY の絶対パス |
| `RECON_ALIGN_JSON` | シーン生成 | §3 の出力 JSON |
| `RECON_BUILD_PATH` | ビルド | プレイヤーの出力先 |
| `RECON_GROUND_THICKNESS` | 任意 | 地面コライダの厚み。既定 1.0 |
| `RECON_PROBE_RADIUS` | 任意 | プローブの半径。0 か未指定なら地面の幅の大きい方の 0.02 倍 |
| `RECON_PROBE_DROP` | 任意 | 地面上面からプローブ下端までの高さ。既定は半径の 10 倍 |

- 生成されるシーンは
  `unity/Assets/Environments/Recon/Scenes/ReconEnvironment.unity`。
  `RECON_PLY_PATH` の絶対パスがシーンに保存されるため、コミットしない。
- `open -W` はプレイヤーの終了コードを返さないため、成否は `result.json` の
  `success` で判断する（プレイヤーは成功で 0、失敗で 2 を返す）。

## 5. 簡易衝突形状の併置

### 5.1 地面の自動配置

- シーン生成が `GroundCollider`（Cube、BoxCollider）を置く。
- 向きは `axis_u` / `up_axis` / `axis_v` を `GaussianSplat` と同じ回転で
  回したもの。上面が推定した地面平面に一致するように、厚みの半分だけ下げる。
- 大きさは `range_u` の幅 × 厚み × `range_v` の幅。
- 調整するパラメータ：
  - 高さが合わない場合は `--ground-percentile`（上げると面が上がる）。
  - 範囲が広すぎる・狭すぎる場合は `--extent-percentile`（上げると狭くなる）。
  - 厚みは `RECON_GROUND_THICKNESS`。上面の位置は変わらない。
- パラメータを変えたら、道具の実行とシーン生成をやり直す。
- 長さの単位は PLY の座標そのままで、実寸合わせはしていない。厚みや半径の
  値、物理の挙動はこの単位に依存する。

### 5.2 個別の形状を手で合わせる

1. シーン生成後、`ReconEnvironment.unity` をエディタで開く。
2. 物体ごとに GameObject > 3D Object で Cube / Sphere / Capsule などを置く
   （空のルート、例えば `Colliders` の下にまとめる）。
3. Scene ビューで splat を見ながら、位置・回転・大きさを合わせる。複数の
   方向（上、正面、横）から確認する。splat が表示されない場合は、
   Collider の位置を数値で合わせ、プレイヤーのスクリーンショットで確認する。
4. 位置が合ったら、必要に応じて MeshRenderer を無効にする（Collider は
   残す）。
5. シーンを再生成すると手で置いた形状は消える。残す場合は Prefab にするなど
   して別に保存し、再生成後に配置し直す。回転や推定値が変わった場合は
   合わせ直す。

## 6. 検証方法

### 6.1 表示の確認

- 地面コライダは橙色の半透明の代理メッシュとして表示される。
- 代理メッシュとプローブを見やすくするため、確認シーンには平行光源を 1 つ置き、プローブ確認の撮影時にだけ点ける（周回撮影時は消灯する）。
- `aligned_view_0.png` 〜 `aligned_view_4.png`（方位角 0/90/180/270 度・仰角
  20 度と、方位角 45 度・仰角 45 度）で、再構成の床・机面が水平に見えるか、
  代理メッシュがその面に重なるかを目視する。

### 6.2 物理の確認

- 地面上面の中心の真上から球（プローブ）を落とし、静止位置を記録する。
- 速度が 0.01 未満の状態が 0.5 秒続いたら静止とみなす。20 秒で打ち切り、
  `groundTopY - 5` より下に落ちた場合もすり抜けとして打ち切る。
- `probe_view.png` で静止後のプローブと地面を目視する。
- 確かめられるのは地面コライダと球の衝突だけで、コライダが再構成の面に
  合っているかは 6.1 の目視で判断する。

`result.json` の項目：

| 項目 | 内容 |
|---|---|
| `success` | 読み込み、スクリーンショット取得、`probeSettled` がすべて成立 |
| `splatCount` | 読み込んだガウシアン数 |
| `boundsCenter`, `boundsSize` | splat のローカル bounds |
| `upAxis` | シーン生成に使った上向き（PLY の座標系） |
| `angleToDeclaredDeg` | 上向きと公称軸のなす角 [deg] |
| `groundAlignmentErrorDeg` | 地面コライダの上向きと +Y のなす角 [deg] |
| `groundTopY` | 地面上面のワールド Y |
| `expectedRestY` | 静止時の球の中心の期待値（`groundTopY` + 半径） |
| `probeStartY` | 落下開始時の球の中心の Y |
| `probeRestY` | 静止（または打ち切り）時の球の中心の Y |
| `probeDeltaY` | `probeRestY - expectedRestY` |
| `probeSettled` | 静止条件を満たし、`probeDeltaY` の絶対値が半径の 0.5 倍以下 |
| `screenshots` | 保存したファイル名 |
| `screenWidth`, `screenHeight` | 画面の大きさ |
| `graphicsDeviceName`, `graphicsDeviceType` | 描画デバイス |
| `workingSetBytes` | メモリ使用量 |
| `error` | 失敗の理由（成功なら空） |

### 6.3 確認できたと言える条件

- `result.json` の `success` が true。
- スクリーンショットで、再構成の床・机面が水平に見え、代理メッシュが
  その面に重なっている。
- `probe_view.png` で、プローブが代理メッシュの上に載っている。
- `groundAlignmentErrorDeg` は同じ推定値から作った回転の確認であり、推定が
  実際の床に合っていることは示さない。推定の妥当性は目視で判断する。

## 7. 結果（サンプル）

2026-11-28 に実施した。環境は取り込み確認（M2）と同じで、Mac
（Apple Silicon、Metal）、Unity 6000.0.85f1、検証用プレイヤー
（3024×1898）。対象は公開サンプル vegetation の再構成 PLY
（534,709 ガウシアン）で、パラメータはすべて既定値とした。

- 推定：`up_axis` は (-0.205, -0.336, 0.919)、公称軸（z）とのなす角は
  23.18 度、固有値は 3.79 / 14.78 / 18.21 だった。M2 の所見
  （Z 軸から約23度）と一致する。
- 上向き合わせ：回転を適用した結果、地面コライダの上向きと +Y のなす角
  （`groundAlignmentErrorDeg`）は 0.0 度。周回スクリーンショットで、
  再構成の平たい面が水平に見えることを確認した。
- 地面コライダ：大きさは `range_u` の幅 21.3 × 厚み 1.0 × `range_v` の
  幅 22.7（PLY の座標単位）。上面のワールド Y は -1.872。
- 物理の確認：プローブ（半径 0.454）を上面中心の真上から落とした。
  静止位置の中心 Y は -1.417446 で、期待値との差（`probeDeltaY`）は
  約 0（-4.8e-7）。`probeSettled` と `success` はどちらも true で、
  `probe_view.png` でもプローブが代理メッシュの上に載っていることを
  目視した。
- 記録：`result.json` とスクリーンショットは Mac の
  `~/s2r-work/recon-unity/out-env/` に保存した
  （リポジトリには入れない）。

所見：

- 確認シーンに平行光源を常時点灯すると、周回スクリーンショットの
  splat が暗く写った（光源なしと比べて再現性あり）。そのため光源は
  プローブ確認の撮影時にだけ点ける形にした。splat の描画が光源の
  有無で変わる理由は未確認である。
- 地面の範囲は `extent-percentile` の既定（1%）で両端を切っており、
  背景側の飛び値の影響は避けられる一方、対象の広がり全体は覆わない。
  実シーンではパラメータの調整が前提になる。
- 左右の反転（学習側の右手系と Unity の左手系の違い）の確認は
  本書の範囲外で、サンプルには文字等が無く判別できない。実シーンで
  別途確認する。

## 8. 関連 Issue

- M3-a：上向き合わせ
- M3-b：簡易衝突形状の併置と物理確認
- 既存シナリオの実行
