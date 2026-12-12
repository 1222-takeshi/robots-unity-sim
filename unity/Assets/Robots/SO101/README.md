# Assets/Robots/SO101（SO-101 フォロワー）

## 配置の規約（3 台共通）
- **メッシュは各ロボットの URDF のフォルダの下（`Urdf/meshes/`）に置き、URDF からは `../` を使わない相対パス（`meshes/…`）で参照する。**
  - URDF Importer v0.5.2 は URDF のあるフォルダを起点にパスを解決し、`../` で始まるパスを `package://` に置き換えてしまうため。
  - `package://` は Unity 用の URDF では使わない（ROS 用の URDF だけで使う）。
- 上流のファイルを変えたときは、変更点を同じフォルダの `NOTICE.md` に書く（URDF 本体には注記を足さない）。

## 中身
| パス | 中身 |
|---|---|
| `Urdf/so101_new_calib.urdf` | SO-ARM100 a758567 の URDF。メッシュのパスだけ `assets/` → `meshes/` |
| `Urdf/meshes/*.stl` | STL 13 個（LFS なし。ROS 側 `so101_description/meshes` はここへのシンボリックリンク） |
| `Urdf/NOTICE.md`, `Urdf/LICENSE_SO-ARM100.txt`, `Urdf/SHA256SUMS` | 出典・変更点・ライセンス・ハッシュ |
| `Editor/` | 取り込みの確認（メニュー Robots/SO101、`-executeMethod`） |
| `Prefabs/`, `Scenes/` | 取り込み後に保存する |

## Unity が作るファイルの容量
- 取り込みで `Urdf/meshes/*.prefab`・`*_<n>.asset`、`Urdf/Materials/*.mat`、`Prefabs/*.prefab`、`Scenes/*.unity` ができる。
- **コミットする前に合計サイズを測る**（Robots/SO101/1. Check import が「生成物の容量」を出す）。
  **1 ファイルが 10 MB を超えるか、合計が 100 MB を超えたらコミットしない**。そのファイルは `.gitignore` に入れ、
  Robots/SO101/9. Import（`ImportBatch`）で各自作り直す。
- 確認: `tools/so101/verify_so101.sh`
