# InvertedPendulum（balance_bot）

`inverted_pendulum` リポジトリの balance_bot を Unity 6 で動かすためのアセット置き場（要件定義書 v1.2.1 の FR-11〜FR-14）。

- 出典: **1222-takeshi/inverted_pendulum@ef29510**（同じ所有者の別リポジトリ）。同じ所有者の自作物で、本リポジトリの MIT ライセンスに従う
- 展開元の詳細（URL、コミット、xacro の sha256、xacro の版、イメージの digest）は `Urdf/balance_bot.urdf.source.txt`

| パス | 内容 |
|---|---|
| `Urdf/balance_bot.urdf` | `src/balance_bot_description/urdf/balance_bot.urdf.xacro` を既定の引数で展開したもの（FR-11）。**手で編集しない** |
| `Urdf/balance_bot.urdf.source.txt` | 展開元の記録 |
| `Urdf/meshes/*.stl` | `cad/envelopes/*.stl` をそのままコピーしたもの（9個、**単位は mm**）。共通規約により URDF のフォルダの下に置く。**URDF から参照するときは `../` を使わず `meshes/…` と書く**（URDF Importer v0.5.2 は `../` を `package://` に置き換えるため。UrdfAssetPathHandler.cs:96-99）。visual 専用（FR-14）。URDF からは参照しない |
| `../../../../tools/inverted_pendulum/gen_urdf.sh` | Docker Desktop（`ros:humble@sha256:…`）の中で xacro（版を固定）を入れて展開し、STL をコピーし、自動確認を実行する |
| `../../../../tools/inverted_pendulum/verify_urdf.py` | URDF の自動確認（Python 標準ライブラリのみ、135項目、PASS/FAIL） |
| `../../../../tools/inverted_pendulum/check_meta.sh` | コミット前チェック: この配下のファイルとフォルダに Unity の `.meta` がそろっているか（Unity プロジェクトがまだなければ SKIP。`--strict` では SKIP を FAIL にする。`--strict` は厳格な事前確認用） |

## 再生成と確認（リポジトリ直下で）

```bash
tools/inverted_pendulum/gen_urdf.sh          # 再生成 + STL コピー + source.txt 更新 + 確認
tools/inverted_pendulum/gen_urdf.sh --check  # 何も書き換えずに確認だけ（出力先は :ro でマウント）
tools/inverted_pendulum/check_meta.sh        # コミット前に .meta の欠けを確認
```

- 展開元は `SOURCE_COMMIT`（既定 ef29510…）を `git archive` で取り出したもの。元リポジトリにこのコミットがあることだけを必須にする（`git cat-file -e`）。HEAD の位置と作業ツリーの変更は結果に入らないので INFO で出すだけ
- 一時ディレクトリは `~/workspace` の中（Docker Desktop の共有範囲）。`~/workspace` がなければ `<リポジトリ>/eval`（git の対象外）。`GEN_URDF_TMPBASE` で変えられる
- `--check` は、xacro の sha256・source_commit・xacro の版・イメージが source.txt と一致し、再生成した URDF がコミット済みとバイト単位で同じで、verify_urdf.py がすべて PASS かを見る。`ros_image_id` は source.txt の `ros_image_platform`（Mac の linux/arm64）での値なので照合せず、INFO で出す
- **簡易版（DEGRADED、暫定）**: **既定では使わない**（`--check` で apt で xacro=XACRO_VERSION が入らなければ FAIL・終了コード 1）。`GEN_URDF_ALLOW_DEGRADED=1` を付けたときだけ、xacro の展開を飛ばして、コミット済み URDF の sha256 と source.txt の `urdf_sha256` の照合と verify_urdf.py だけを行い、`== CHECK: DEGRADED`・**終了コード 3** で終わる（xacro からの再生成は確かめていない。完全な確認ではない）。`1` 以外の値は許可にならない。再生成（`--check` なし）は簡易版にならない。S1（`s1_switch.sh`）は DEGRADED を一切認めない。手で使ったときはコミットメッセージに `[gen-check: degraded]` を付け、記録を残す
- apt から古い版が消えて gen_urdf.sh が FAIL したときは、XACRO_VERSION を更新して対応する（gen_urdf.sh の既定値。`apt-cache madison ros-humble-xacro` をコンテナ内で見て新しい版にし、再生成して source.txt と URDF の差分を確かめてからコミットする）

## verify_urdf.py が確認すること
- **このスクリプトが確認するのは URDF の文面まで。Unity に取り込んだあとの M1〜M4（質量・コライダー・接地・転がり、要件 4.4.1）は Unity 側の担当**（P1-3 の `PendulumModelCheck.cs`、P1-4 の評価）
- 期待値は2系統: xacro のプロパティから計算した値と、要件 v1.2.1 の数値（base 0.45 kg・慣性 5.888e-4 / 8.700e-4 / 1.189e-3、車輪 0.02 kg・軸まわり 1.225e-5・ほかの2軸 6.29e-6、imu 0.01 kg、合計 0.50 kg は ±1%。寸法、原点、μ=1.0、IMU ノイズ gyro σ=2e-4・accel σ=1.7e-2・mean 0・gaussian（FR-2）など）
- 要素の欠けと余分も FAIL: visual・collision・inertial が各1個、base_footprint が空、`<limit>` がない、各 origin（inertial も含む）の xyz と rpy、トップレベルのタグの個数（link 5、joint 4、gazebo 6、ros2_control 1）、確認項目の件数

## メモ
- URDF の geometry は box と cylinder だけで、`<mesh>`（`package://`）の参照はない。URDF Importer でのパスの解決は起きない。verify_urdf.py は、`<mesh filename>` がすべて `../` も `package://` も含まず、URDF のフォルダから参照先が実在することも確かめる（今は 0 件で PASS）
- `<gazebo>` と `<ros2_control>` のタグは残している（Unity では使わない）。`controllers_file` の既定値 `$(find balance_bot_gazebo)/...` は、コンテナ内に作った仮の ament index のパス（`/opt/bb_ament/...`）に展開される
- **P1-3 で扱う（今回はしない）**: 車輪の円柱コライダー（Convex MeshCollider、FR-13a）の誤差、STL の変換（×0.001、両面マテリアル、車輪の 90° 回転と −5 mm 補正）、車輪以外の STL を車体のどこに付けるか
- 取り込みの GUI 手順（URDF Importer v0.5.2、Mesh Decomposer = Unity、VHACD は使わない）。Unity が作った `.meta` は必ず一緒にコミットする
