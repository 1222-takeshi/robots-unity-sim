# so101_description

SO-101（フォロワー）の URDF を ROS 2 Jazzy で使うためのパッケージ。

- `urdf/so101_new_calib.urdf`: TheRobotStudio/SO-ARM100（commit a758567c3978dfeefe282ede0500085a48fe8f78）の `Simulation/SO101/so101_new_calib.urdf`。
  メッシュの参照だけを `package://so101_description/meshes/…` に書き換えた（34 か所。戻すと元とバイト単位で一致）。
- 起動: `ros2 launch so101_description display.launch.py`（robot_state_publisher だけ。/joint_states は Unity から来る）

## meshes はシンボリックリンク
- `meshes` → `../../../unity/Assets/Robots/SO101/Urdf/meshes`（git のモード 120000）。STL の実体は Unity 側の 1 か所だけに置き、ここには置かない。
- **Mac / Linux が前提**。Windows で clone すると、設定（`core.symlinks` と開発者モード）によってはリンクがただのテキストファイルになる。
- **Docker ではリポジトリ全体をマウントする**（`docker/compose.yaml` は `/robots-unity-sim` にマウント）。`ros2_ws` だけをマウントすると `unity/` が見えず、CMake がリンク先なしで止まる。
- CMake はリンク先の実体のパスに解決してから `*.stl` だけをインストールする（`--symlink-install` でもリンク切れにならない。Unity の `.meta` や importer の生成物は入らない）。リンク先がフォルダでないか、STL が 13 個でなければビルドを止める（Windows の core.symlinks=false でメッシュ 0 個のまま通るのを防ぐ）。
- STL は Git LFS を使わずにそのままコミットしている（13 個で約 16 MB、最大 2.7 MB）。**1 ファイルが 10 MB を超えるか、合計が 100 MB を超えたら LFS を再検討する**。
- 確認: `tools/so101/verify_so101.sh`（STL と URDF の sha256、リンクのモードとリンク先、2 つの URDF の差がメッシュのパスだけであること）。

## ライセンスと変更点の記録
- Apache-2.0（SO-ARM100 由来）。全文は `unity/Assets/Robots/SO101/Urdf/LICENSE_SO-ARM100.txt`。
- **方針: 上流のファイルを変えたときは、変更点を同じフォルダの `NOTICE.md` に書く**（URDF 本体には注記を足さない。足すと上流との一致が崩れるため）。
  - ROS 用 URDF の変更点: `urdf/NOTICE.md`
  - Unity 用 URDF と STL の出典・変更点: `unity/Assets/Robots/SO101/Urdf/NOTICE.md`
- `colcon build` で `LICENSE_SO-ARM100.txt` と `NOTICE.md` を `share/so101_description/` に、`urdf/NOTICE.md` を `share/so101_description/urdf/` に入れる。
