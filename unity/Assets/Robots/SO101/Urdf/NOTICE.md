# NOTICE — SO-101 URDF / meshes

このフォルダの URDF とメッシュ（STL）は、次のリポジトリから取得したものです。

- 取得元: https://github.com/TheRobotStudio/SO-ARM100
- コミット: a758567c3978dfeefe282ede0500085a48fe8f78
- 元のファイル: `Simulation/SO101/so101_new_calib.urdf`（sha256 3a65d2d35e68a8d2f0c2cc176d19b884506543c93ba72980145b80abe276022c）、`Simulation/SO101/assets/*.stl` のうち URDF が参照する 13 個（`SHA256SUMS`）
- ライセンス: Apache License 2.0（全文は `LICENSE_SO-ARM100.txt`）。Copyright は元のリポジトリの著作者に帰属します。

## 変更点
- `so101_new_calib.urdf`: メッシュの参照 `filename="assets/…"` を `filename="meshes/…"` に書き換えた（34 か所）。それ以外は変更していない。
  書き換えを戻すと元のファイルとバイト単位で一致する（`tools/so101/so101_stage1.sh` で置き、`tools/so101/verify_so101.sh` で検証）。
- STL: 変更なし（`meshes/` に置いた）。
- ROS 用の `ros2_ws/src/so101_description/urdf/so101_new_calib.urdf` は同じ URDF の参照を `package://so101_description/meshes/…` にしたもの。
  `ros2_ws/src/so101_description/meshes` はこの `meshes/` へのシンボリックリンク（STL の実体はここだけ）。ROS 側の変更点は `ros2_ws/src/so101_description/urdf/NOTICE.md`。

上流のファイルを変えたときは、変更点を同じフォルダの NOTICE.md に書く（URDF 本体には注記を足さない）。
