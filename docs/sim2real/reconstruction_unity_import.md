# 3D 再構成の Unity 取り込み確認（PLY）

状態: 確認手順と実施結果（2026-11-28）。シミュ基盤拡張・方向2（3D reconstruction
で実環境を再現）の M2 の段階0。既存の要件（requirements.md）、設計
（design.md）を変更しない。合否の数値基準は定めない（新しい数値基準は
作らない）。

## 1. 目的と範囲

- 撮影手順の続き。
  撮影 → SfM → 学習で得た 3D Gaussian Splatting の PLY を Unity に取り込み、
  表示できる経路を確認する。
- 対象は Unity 6000.0.85f1、Built-in Render Pipeline（BiRP）、Mac（Metal）。
- 扱うのは見た目側の取り込みと表示だけ。衝突などに使う簡易形状は扱わない。

## 2. 取り込み方式の結論

- [UnityGaussianSplatting](https://github.com/aras-p/UnityGaussianSplatting)
  （aras-p）v2.0.0 を使う。
  - UPM パッケージ名: `org.nesnausk.gaussian-splatting`
  - ライセンス: MIT
  - git 参照でバージョンを固定する：
    `https://github.com/aras-p/UnityGaussianSplatting.git?path=/package#v2.0.0`
- v2 は実行時読み込み方式。PLY をアセットに変換せず、`GaussianSplatRenderer`
  の `m_SourcePath` に指定したパス（StreamingAssets 相対、絶対パス、URL）を
  実行時に読み込む。
- BiRP では追加設定は不要。
- 対応グラフィックス API は Metal / D3D12 / Vulkan。
- MSAA は使えないため無効にする（検証シーンでは `ReconOrbitCapture` が
  実行時に無効化する）。

## 3. 導入手順

1. `unity/Packages/manifest.json` の `dependencies` に次を追記する
   （追記済み）：

   ```json
   "org.nesnausk.gaussian-splatting": "https://github.com/aras-p/UnityGaussianSplatting.git?path=/package#v2.0.0"
   ```

2. Unity 6000.0.85f1 で `unity/` を開き、パッケージを解決させる。
3. 依存はレジストリから自動解決される。パッケージが要求する下限は
   `com.unity.burst` 1.8.8、`com.unity.collections` 2.1.4、
   `com.unity.mathematics` 1.2.6 で、今回実際に解決された版は
   burst 1.8.30、collections 2.7.1、mathematics 1.3.2
   （`unity/Packages/packages-lock.json` が正）。
4. 再生成された `packages-lock.json` と `.meta` ファイルを確認する。

## 4. PLY の置き方

- PLY はリポジトリには入れない（約 132MB）。
- 今回の検証対象は Nerfstudio splatfacto が出力した標準の binary 3DGS 形式
  （534,709 ガウシアン、SH 次数 3）。
- 今回の検証では、Mac の `~/s2r-work/recon-unity/splat.ply` を
  絶対パスで参照する。
- プレイヤーに同梱する場合は StreamingAssets への配置が候補だが、容量と
  管理方法は別途判断とする。

## 5. 検証シーンと実行手順

エディタでプロジェクトを閉じた状態で、リポジトリのルートから実行する。

```bash
UNITY=/Applications/Unity/Hub/Editor/6000.0.85f1/Unity.app/Contents/MacOS/Unity

# 1. 確認シーンを生成する
RECON_PLY_PATH="$HOME/s2r-work/recon-unity/splat.ply" \
  "$UNITY" -batchmode -quit -projectPath "$PWD/unity" \
  -executeMethod Robots.Environments.Recon.Editor.ReconImportCheckSetup.SetupScene \
  -logFile -

# 2. 検証用の Mac プレイヤーをビルドする
RECON_BUILD_PATH="$HOME/s2r-work/recon-unity/ReconImportCheck.app" \
  "$UNITY" -batchmode -quit -projectPath "$PWD/unity" \
  -executeMethod Robots.Environments.Recon.Editor.ReconImportCheckSetup.BuildMacPlayer \
  -logFile -

# 3. プレイヤーを実行する（描画するため -batchmode / -nographics は付けない）
APP="$HOME/s2r-work/recon-unity/ReconImportCheck.app"
OUT="$HOME/s2r-work/recon-unity/out"
open -W -n "$APP" --args -reconOut "$OUT"
```

- 生成されるシーンは
  `unity/Assets/Environments/Recon/Scenes/ReconImportCheck.unity`。
  `RECON_PLY_PATH` の絶対パスがシーンに保存されるため、コミットしない。
- `<出力先>/result.json` で `success`、`splatCount`、`error`、描画負荷
  （平均 FPS、平均・最大フレーム時間）、メモリ使用量を確認する。
- `view_0.png` 〜 `view_4.png` で表示を目視確認する（方位角 0/90/180/270 度・
  仰角 20 度と、方位角 45 度・仰角 45 度）。
- `open -W` はプレイヤーの終了コードを返さないため、成否は `result.json` の
  `success` で判断する（プレイヤーは成功で 0、失敗で 2 を返す）。
- 描画負荷の計測では `ReconOrbitCapture` が垂直同期を切る
  （`QualitySettings.vSyncCount = 0`）。表示確認だけなら通常設定でもよい。

## 6. 結果

2026-11-28 に実施した。

- 環境：Apple Silicon の Mac（Metal）、Unity 6000.0.85f1、BiRP。
  検証用プレイヤー（3024×1898）で実行した。
- パッケージ解決：`org.nesnausk.gaussian-splatting` が git 参照（#v2.0.0）
  で解決され、依存の burst / collections / mathematics も自動解決した。
  プロジェクトはコンパイルエラーなく開けた。
- 表示：PLY を読み込み、5 視点のスクリーンショットを取得した。
  読み込まれたガウシアン数は 534,709 で、PLY の要素数と一致する。
  読み込みエラーはなかった。
- 描画負荷：平均 126.1 FPS（平均フレーム時間 7.93 ms、最大 42.9 ms）。
  垂直同期を切って計測した。プレイヤーのワーキングセットは約 332 MB。
- 記録：`result.json` と `view_0.png` 〜 `view_4.png` は Mac の
  `~/s2r-work/recon-unity/out/` に保存した（リポジトリには入れない）。

## 7. 所見

- 向き：PLY ヘッダには `Vertical Axis: z` とある。点分布の最も平たい
  方向は Z 軸から約 23 度ずれており、Unity の Y-up に対して再構成全体が
  傾いて見える（スクリーンショットで確認）。実シーンの取り込みでは、
  学習・書き出し側で上向きを揃えるか、Unity 側で `GaussianSplat`
  オブジェクトに回転を与えて地面を水平にする対処が要る。対処の方法と確認手順は [reconstruction_alignment_collision.md](reconstruction_alignment_collision.md) で確立した。
- スケール：バウンディングボックスは約 76.4 × 63.2 × 58.0 で、SfM 由来の
  任意単位である。実寸合わせは M4 で既知寸法の物体を使って行う。
- 構図：バウンディングボックスは背景の地面側のスプラットまで含むため
  大きく、周回カメラでは対象が小さく写る。実シーンでは撮影範囲を対象に
  絞るのが有効である。
- 本方式で再現できるのは見た目のみで、物理・LiDAR の応答は持たない
  （ハイブリッド構成の前提どおり）。

## 8. ライセンス注記

- 本パッケージ（UnityGaussianSplatting）は MIT。同梱ライブラリも MIT。
- PLY 生成側の Nerfstudio / gsplat は Apache-2.0 で、公式 3DGS 学習実装
  （INRIA）のライセンスとは別系統である。

## 9. 関連 Issue

- 導入方法の確認
- 取り込み・表示確認
