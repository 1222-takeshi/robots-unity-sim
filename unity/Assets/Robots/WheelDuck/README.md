# WheelDuck（ホイールダック風 統合シーン）

DiffDrive 車両のデッキへ SO-101 アームを搭載し、床の対象物を荷台トレイへ
載せる「積み下ろし」統合シナリオのためのシーン一式。

## 統合シーンの再生成

`Assets/Scenes/WheelDuck/WheelDuck_Integrated.unity` は生成物であり、
手で編集しない。再生成は次のどちらかで行う。

- メニュー：`Robots/WheelDuck/Build integrated scene`
- batchmode：`-executeMethod Robots.WheelDuck.Editor.WheelDuckSceneSetup.BuildBatch`

生成は DiffDrive シーンを開き直して行うため、何度実行しても同じ結果になる。
元の DiffDrive シーンは書き換えない。

## 構成

- `Runtime/WheelDuckLayout.cs`：配置（搭載位置・トレイ・ゾーン・対象物）の正本
- `Runtime/WheelDuckPropsBuilder.cs`：トレイ・ゾーン・対象物をコードから生成
- `Editor/WheelDuckSceneSetup.cs`：アーム搭載とシーン保存、構成確認 PNG の描画
- `Tests/Editor/`：配置と対象物寸法の EditMode テスト

対象物の寸法は Unity プリミティブの単位に注意する。特に Cylinder は
直径 1・高さ 2 が単位のため、φ32×64 mm は scale (0.032, 0.032, 0.032)
になる（`PickObjectDef.Cylinder` が換算を持つ）。
