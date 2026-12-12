# アセット台帳

## 目的と位置づけ

sim2real の Unity シミュレーションで使う外部アセットについて、出典とライセンスを管理する台帳です。方向4 M1 として、台帳の形式と取り込み手順を定めます。

- 対象は CC0 の素材のみです。
- 再配布制限のある素材（Fab、Unity Asset Store の無料枠など）は取り込みません。
- ライセンスを確認できない素材は取り込みません。
- 外部アセットを追加・更新・削除するときは、同じ変更の中で台帳も更新します。

## 台帳の形式

| 列 | 記入内容 |
|---|---|
| アセットID | 配布元での ID |
| 種別 | HDRI／モデル／テクスチャ |
| 出典 | 配布元のページURL |
| ライセンス | ライセンス名（CC0） |
| 取得日 | ダウンロードした日（YYYY-MM-DD） |
| 解像度・形式 | 取得した解像度とファイル形式 |
| 加工の有無 | 「なし」、または加工内容（形式変換、リサイズ、メッシュ編集など） |
| 配置先パス | リポジトリのルートからの相対パス |
| 備考 | ファイル名一覧、その他の注意点 |

## 取り込み手順

### 1. ライセンスを確認する

- 配布元のライセンスページとアセットのページで、CC0 であることを確認します。Poly Haven のアセットはすべて CC0 です（<https://polyhaven.com/license>）。
- 配布サイト単位で判断できない場合は、アセットごとに確認します。「無料」であることは CC0 を意味しません。
- CC0 が対象とするのはアセット本体です。Poly Haven のサイト上のレンダー画像やロゴなどは対象外なので、取り込みません。
- Poly Haven の公開 API には、アセットとは別の[利用規約](https://github.com/Poly-Haven/Public-API/blob/master/ToS.md)があります。API 呼び出しには、ソフトウェアを識別できる User-Agent（または Referer）を付けます（取得スクリプトは設定済み）。API を使って Poly Haven の内容を利用者に提示するソフトウェアでは、出所の表示も必要です。

### 2. ファイルを取得する

Poly Haven のファイル一覧（URL、サイズ、md5）は `https://api.polyhaven.com/files/<アセットID>` で取得できます。ダウンロードにはリポジトリのルートで次のスクリプトを使います（Python 標準ライブラリのみ）。

```bash
python3 tools/fetch_polyhaven_asset.py <asset_id> [--kind model|hdri] [--res 1k] [--dest <配置先ルート>]
```

```bash
# モデル（1k）
python3 tools/fetch_polyhaven_asset.py cardboard_box_01
# HDRI（2k）
python3 tools/fetch_polyhaven_asset.py empty_warehouse_01 --res 2k
```

| 引数 | 説明 |
|---|---|
| `--kind` | 省略時は API の応答から自動判定します（`hdri` キーがあれば HDRI、それ以外はモデル） |
| `--res` | 解像度。既定は `1k` |
| `--dest` | 配置先ルート。省略時はリポジトリのルート |

取得するファイルは次のとおりです。

- モデル：FBX、Diffuse の JPG、Normal（OpenGL 形式）の JPG
- HDRI：HDR 形式

API が md5 を返すファイルは検証し、一致しない場合はエラー終了します。テクスチャ単体の取得には対応していません。

### 3. 配置する

配置先の規約は `unity/Assets/ExternalAssets/<配布元>/<アセットID>/` です。ファイル名は配布元の名前のまま変更しません。Poly Haven の場合、スクリプトがこの規約どおりに配置します。

モデルの注意点：

- Poly Haven の FBX は、`textures/` 配下のテクスチャ（一部は EXR 形式）を参照する前提で配布されています。この手順ではテクスチャを FBX と同じ階層に置くため、Unity でのマテリアルへの割り当てを確認し、必要に応じて手動で設定します。
- Roughness、Metallic などのマップは取得しません。必要になった場合は追加で取得し、台帳の備考に追記します。
- Normal マップは、Unity のインポート設定で Texture Type を「Normal map」にします。

### 4. 台帳に記録する

スクリプトは、取得後に台帳用の Markdown の行を標準出力に出します。下の「台帳」の表に貼り付けてください。取得日には実行した日が入ります。取得後に加工した場合は、「加工の有無」を書き換えます。

## 台帳

| アセットID | 種別 | 出典 | ライセンス | 取得日 | 解像度・形式 | 加工の有無 | 配置先パス | 備考 |
|---|---|---|---|---|---|---|---|---|
| empty_warehouse_01 | HDRI | https://polyhaven.com/a/empty_warehouse_01 | CC0 | 2026-11-28 | 2k / HDR | なし | `unity/Assets/ExternalAssets/PolyHaven/empty_warehouse_01/` | `empty_warehouse_01_2k.hdr` |
| cardboard_box_01 | モデル | https://polyhaven.com/a/cardboard_box_01 | CC0 | 2026-11-28 | 1k / FBX、JPG（Diffuse、Normal GL） | なし | `unity/Assets/ExternalAssets/PolyHaven/cardboard_box_01/` | `cardboard_box_01_1k.fbx`、`cardboard_box_01_diff_1k.jpg`、`cardboard_box_01_nor_gl_1k.jpg` |
| metal_toolbox | モデル | https://polyhaven.com/a/metal_toolbox | CC0 | 2026-11-28 | 1k / FBX、JPG（Diffuse、Normal GL） | なし | `unity/Assets/ExternalAssets/PolyHaven/metal_toolbox/` | `metal_toolbox_1k.fbx`、`metal_toolbox_diff_1k.jpg`、`metal_toolbox_nor_gl_1k.jpg` |
| metal_jerrycan | モデル | https://polyhaven.com/a/metal_jerrycan | CC0 | 2026-11-28 | 1k / FBX、JPG（Diffuse、Normal GL） | なし | `unity/Assets/ExternalAssets/PolyHaven/metal_jerrycan/` | `metal_jerrycan_1k.fbx`、`metal_jerrycan_diff_1k.jpg`、`metal_jerrycan_nor_gl_1k.jpg` |
| barrel_03 | モデル | https://polyhaven.com/a/barrel_03 | CC0 | 2026-11-28 | 1k / FBX、JPG（Diffuse、Normal GL） | なし | `unity/Assets/ExternalAssets/PolyHaven/barrel_03/` | `barrel_03_1k.fbx`、`barrel_03_diff_1k.jpg`、`barrel_03_nor_gl_1k.jpg` |
| hotel_room | HDRI | https://polyhaven.com/a/hotel_room | CC0 | 2026-11-29 | 2k / HDR | なし | `unity/Assets/ExternalAssets/PolyHaven/hotel_room/` | `hotel_room_2k.hdr` |
| Sofa_01 | モデル | https://polyhaven.com/a/Sofa_01 | CC0 | 2026-11-29 | 1k / FBX、JPG（Diffuse、Normal GL） | なし | `unity/Assets/ExternalAssets/PolyHaven/Sofa_01/` | `Sofa_01_1k.fbx`、`Sofa_01_diff_1k.jpg`、`Sofa_01_nor_gl_1k.jpg` |
| ArmChair_01 | モデル | https://polyhaven.com/a/ArmChair_01 | CC0 | 2026-11-29 | 1k / FBX、JPG（Diffuse、Normal GL） | なし | `unity/Assets/ExternalAssets/PolyHaven/ArmChair_01/` | `ArmChair_01_1k.fbx`、`Armchair_01_diff_1k.jpg`、`Armchair_01_nor_gl_1k.jpg` |
| CoffeeTable_01 | モデル | https://polyhaven.com/a/CoffeeTable_01 | CC0 | 2026-11-29 | 1k / FBX、JPG（Diffuse、Normal GL） | なし | `unity/Assets/ExternalAssets/PolyHaven/CoffeeTable_01/` | `CoffeeTable_01_1k.fbx`、`CoffeeTable_01_diff_1k.jpg`、`CoffeeTable_01_nor_gl_1k.jpg` |
| dining_chair_02 | モデル | https://polyhaven.com/a/dining_chair_02 | CC0 | 2026-11-29 | 1k / FBX、JPG（Diffuse、Normal GL） | なし | `unity/Assets/ExternalAssets/PolyHaven/dining_chair_02/` | `dining_chair_02_1k.fbx`、`dining_chair_02_diff_1k.jpg`、`dining_chair_02_nor_gl_1k.jpg` |
| Ottoman_01 | モデル | https://polyhaven.com/a/Ottoman_01 | CC0 | 2026-11-29 | 1k / FBX、JPG（Diffuse、Normal GL） | なし | `unity/Assets/ExternalAssets/PolyHaven/Ottoman_01/` | `Ottoman_01_1k.fbx`、`Ottoman_01_diff_1k.jpg`、`Ottoman_01_nor_gl_1k.jpg` |
| wooden_crate_01 | モデル | https://polyhaven.com/a/wooden_crate_01 | CC0 | 2026-11-29 | 1k / FBX、JPG（Diffuse、Normal GL） | なし | `unity/Assets/ExternalAssets/PolyHaven/wooden_crate_01/` | `wooden_crate_01_1k.fbx`、`wooden_crate_01_diff_1k.jpg`、`wooden_crate_01_nor_gl_1k.jpg` |
