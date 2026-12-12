# NOTICE — so101_description/urdf

- `so101_new_calib.urdf` は TheRobotStudio/SO-ARM100（https://github.com/TheRobotStudio/SO-ARM100、commit a758567c3978dfeefe282ede0500085a48fe8f78）の
  `Simulation/SO101/so101_new_calib.urdf`（sha256 3a65d2d35e68a8d2f0c2cc176d19b884506543c93ba72980145b80abe276022c）。ライセンスは Apache License 2.0。
- 変更点: メッシュの参照 `filename="assets/…"` を `filename="package://so101_description/meshes/…"` に書き換えた（34 か所）。それ以外は変更していない。
  書き換えを戻すと元のファイルとバイト単位で一致する（`tools/so101/verify_so101.sh` で確認）。
- メッシュ（STL）とライセンス全文、Unity 用 URDF の変更点: `unity/Assets/Robots/SO101/Urdf/NOTICE.md` と `LICENSE_SO-ARM100.txt`
  （インストール後は `share/so101_description/` にも入る）。
