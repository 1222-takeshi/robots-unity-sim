# SO-101 VLA-0 画像付き LeRobot データセット

本書では、SO-101 のピック＆プレース実演を動画付きの
LeRobot v3 データセットに変換する経路を追加した。

## 形式

各エピソードは 50 Hz（1 ステップ 0.02 秒）で記録する。

| キー | 型 | 形状 | 内容 |
| --- | --- | --- | --- |
| `observation.state` | float32 | (6,) | 行動前の関節状態 |
| `observation.object_state` | float32 | (7,) または (10,) | 対象物の位置と色。オプションで手先からの相対位置を追加 |
| `observation.images.camera1` | video | (256, 256, 3) | 固定俯瞰の RGB 動画 |
| `action` | float32 | (6,) | そのステップで実行した関節目標の増分 |
| `task` | 文字列 | スカラー | 色に対応する `task_text(color)` |

画像特徴の軸名は `height`, `width`, `channels`。LeRobot がデコードした
サンプルではチャネルが先頭に移り、テンソル形状は `(3, 256, 256)` となる。
対象物の色は red、green、blue、yellow の順の one-hot で記録する。
`--include-relative-vector` は対象物位置から記録済みの手先位置を引いた
3 成分を末尾に追加する。

## カメラ

描画モジュールが提供する 1 視点を採用する。
`render_episode.DEFAULT_CAMERA` の固定俯瞰で、解像度は `DEFAULT_SIZE=256`。
配布版 SmolVLA base の第 1 視点と同じ `observation.images.camera1` を使うため、
`rename_map` は不要。カメラ 2 と 3 の欠損は `empty_cameras=2` で扱う。
`modeling_smolvla.py` の `prepare_images` は欠損した視点をこの個数まで
マスク付き空画像で補う。同じ画像を別視点のキーに登録すると多視点の情報を
偽るため、動画特徴は 1 つだけ記録する。

## フレームの対応

時刻 `t / 50` の画像と状態は、行動 `action[t]` を決める前の観測に対応する。
収集時の `image_fn(obs)` は reset の観測から初回の画像を作り、
各 step の戻り観測から次回用の画像を作る。ステップを記録するとき、
保留中の画像を観測・行動ペアと同じ位置に積む。エピソード末尾の
戻り観測には次の行動がないため、対応するフレームも追加されない。

後付け描画はステージングの `ep{i}_obs` の各行から関節状態、対象物位置、
色を復元する。相対位置とグリッパ状態の列から保持状態を再導出し、
記録済み観測の決定的な関数として各画像を描画する。

## 生成手順

リポジトリのルートから GPU venv で実行する。試行では先頭 3 件を変換する。

```bash
export PYTHONPATH="$PWD/ros2_ws/src/so101_rl_env"
export MUJOCO_GL=egl
~/so101_lerobot_gpu_venv/bin/python -m so101_rl_env.write_lerobot \
  --staging ~/so101_il_datasets/pick_place_sim_v10_staging \
  --out ~/so101_il_datasets/pick_place_sim_v10_img_trial \
  --include-relative-vector --include-images --max-episodes 3
```

- 収集時に画像を得る場合は、観測から固定俯瞰の RGB uint8 配列を返す
  `image_fn` を Python の `collect(..., image_fn=image_fn)` に渡す。
  変換元の `episodes.npz` に観測・行動と同順で `ep{i}_img` を保存する。
  変換時には形状 `(steps, 256, 256, 3)` の配列を使う。
- `ep{i}_img` がないエピソードは、変換時に `EpisodeRenderer` で描画する。
  同じステージングに画像付きと画像なしのエピソードを混在させられる。
- 出力の `collection_summary.json` は変換したエピソードだけを列挙する。
  画像の出所は `images.source` に `staging`、`rendered`、または `mixed` として記録する。
  `--include-images` を省略すると従来の数値特徴だけを変換する。

## 試行結果

GPU venv のパッケージテストは 298 件通過。v10 の先頭 3 エピソードを
後付け描画し、AV1 動画付きの 728 フレームを生成した。エピソード長は
143、395、190 フレーム。v10 の同じ範囲で関節状態、行動、対象物状態が
全フレームで完全一致した。

エピソード 0 の 既存出力の PNG に対する平均絶対差は、先頭、
中央、末尾でそれぞれ 2.275604、2.241740、2.188477（RGB の 0–255 尺度）。
動画の読み戻しには PyAV が使われた。TorchCodec は FFmpeg ライブラリを
読み込めなかったため、LeRobot がデコーダを自動で切り替えた。

SmolVLA に試行のサンプル 0 の camera1、関節状態、タスク文を渡し、
他の 2 視点をマスク付き空画像で補完できた。前処理、推論、後処理を通した
出力は `(1, 50, 6)` で全要素が有限だった。
`verify_dataset --replay-count 3` の読み戻しと 3 件の再生が通過した。

| 対象 | 容量（バイト） | バイト/フレーム | 生 RGB 比 |
| --- | ---: | ---: | ---: |
| 動画ファイル | 1,303,085 | 1,789.95 | 0.9104% |
| データセット全体（検証 JSON 含む） | 1,433,353 | 1,968.89 | 1.0014% |
| 生 RGB | — | 196,608 | 100% |
