# 3D 再構成環境での既存シナリオ実行

状態: 確認手順とサンプルでの実行記録（2026-11-28）。実行結果は §5 に記録済み。シミュ基盤拡張・方向2
（3D reconstruction で実環境を再現）の最終段。既存の要件（requirements.md）、
設計（design.md）を変更しない。合否の数値基準は定めない（新しい数値基準は
作らない）。

## 1. 目的と位置づけ

- [reconstruction_alignment_collision.md](reconstruction_alignment_collision.md)
  （上向き合わせと簡易衝突形状）の続き。
- 方向2の一周（再構成 → Unity 化 → 既存シナリオ実行）の残りの段。サンプルの
  再構成環境に DiffDrive 車両を置き、走行シナリオ S01（diff-drive-robot の
  `docs/driving-scenarios.md`：1.0 m 前進、速度の目安 0.15〜0.20 m/s）を
  走らせる。
- 実シーンでは入力の PLY とスケール係数の決め方だけが変わり、手順は同じ。
- 見た目は splat、物理は簡易形状とする前提
  （撮影手順（見た目は splat））は変えない。

## 2. 設計

### 2.1 スケール変換

- 再構成の長さは任意単位なので、環境側（`ReconEnvironment`）に一様スケール s を
  付けて m に合わせる。車両と ROS 側の寸法は変えない。
- s = L / max(`range_u` の幅, `range_v` の幅)。地面の長辺を実寸 L [m] にする。
- L は入力パラメータ（`RECON_GROUND_EXTENT_M`、既定 6.0）で、合否基準ではない。
  サンプルでの L は実寸の根拠を持たない運用値である。
- 実シーンでは、s は既知寸法の物体から決める M4 の係数に置き換わる。
- 地面コライダの厚み（`RECON_GROUND_THICKNESS`、既定 1.0）は M3 と同じく
  PLY の座標単位で、実寸では s 倍になる。

### 2.2 配置

- スケール後の地面上面の中心（`range_u`、`range_v` の中央）がワールド原点に
  来るように、`ReconEnvironment` を平行移動する。地面上面は y = 0 になる。
  `DiffDriveProfileLoader` は車両ルートの高さを車輪半径（床が y = 0 の前提）に
  書き直すため、床を y = 0 に置く必要がある。
- 車両は地面中心の真上に置く。ルート（`base_link`、車軸中心）の高さは車輪半径で、
  `base_footprint` が地面上面に乗る。
- 車両の前進軸（Unity のローカル +Z）を、回転後の `axis_u` に合わせる。
  シナリオの +x は `axis_u` の方向になる。`axis_u` は分布が最も広い方向で、
  どちらの端を向くかは道具の符号の揃え方で決まる。
- カメラは固定で、車両の前進が画面の右向きになる真横から、仰角 50 度で
  地面全体を見下ろす。
- 平行光源は置かず（splat の写りが暗くなる M3 の所見）、環境光だけを与える。

### 2.3 ROS 2 の接続経路

既存の DiffDrive の実行経路と同じ構成にする。車両まわりの部品は
`DiffDriveProjectSetup.BuildScene` と揃える。

- プレイヤー（Mac）の ROSConnection → `127.0.0.1:10001` の ROS-TCP-Endpoint
  （`rus-ros-jazzy`、`ROS_DOMAIN_ID=20`）。
- コンテナの base_driver → `host.docker.internal:9000` の仮想 Pico
  （プレイヤー側が待ち受ける）。
- プレイヤーは `/clock` と `/scan` を出し、`/sim/reset` を受ける。
- 走行指令は `/cmd_vel`、計測は base_driver の `/odom`。

違いは環境だけで、`DiffDriveRoom` の部屋の代わりに splat と地面コライダを置く。

## 3. 手順

Mac のリポジトリのルートから実行する。Unity はプロジェクトを閉じた状態にする。
PLY は [reconstruction_alignment_collision.md](reconstruction_alignment_collision.md)
と同じものを使う。

```bash
UNITY=/Applications/Unity/Hub/Editor/6000.0.85f1/Unity.app/Contents/MacOS/Unity
WORK="$HOME/s2r-work/recon-unity"
APP="$WORK/ReconScenario.app"
OUT="$WORK/out-scenario"

# 1. 上向きと地面平面を推定する
python3 tools/sim2real/recon_up_axis.py "$WORK/splat.ply" --out "$WORK/align.json"

# 2. シナリオ用シーンを生成する
RECON_PLY_PATH="$WORK/splat.ply" RECON_ALIGN_JSON="$WORK/align.json" RECON_GROUND_EXTENT_M=6.0 \
  "$UNITY" -batchmode -quit -projectPath "$PWD/unity" \
  -executeMethod Robots.Environments.Recon.Editor.ReconScenarioSetup.SetupScene \
  -logFile -

# 3. 検証用の Mac プレイヤーをビルドする
RECON_BUILD_PATH="$APP" \
  "$UNITY" -batchmode -quit -projectPath "$PWD/unity" \
  -executeMethod Robots.Environments.Recon.Editor.ReconScenarioSetup.BuildMacPlayer \
  -logFile -
```

ROS 側は別の端末で先に起動する。diff-drive-robot の ws は
`docker/compose.ddr.yaml` で `/ddr_ws/src` にマウントする。

```bash
export DDR_WS="$HOME/workspace/diff-drive-robot/ros2_ws/src"
COMPOSE="docker compose -f docker/compose.yaml -f docker/compose.ddr.yaml"
$COMPOSE up -d ros-jazzy

# 4. base_driver などを起動する（端末を占有する）
$COMPOSE exec ros-jazzy ros-env bash -c \
  'cd /ddr_ws && colcon build && source install/setup.bash && ros2 launch ddr_bringup sim.launch.py'
```

元の端末に戻り、プレイヤーを起動してシナリオを実行する。

```bash
# 5. プレイヤーを起動する（描画するため -batchmode / -nographics は付けない）
rm -f "$OUT/scenario_start.png"
open -n "$APP" --args -reconOut "$OUT"

# 6. scenario_start.png ができ、HUD の仮想 Pico の client が connected になってから実行する
mkdir -p eval/<run_id>  # run_id は記録仕様（recording_spec.md）の形。例: 20261128T060453Z_s01
$COMPOSE exec ros-jazzy ros-env python3 /robots-unity-sim/tools/sim2real/run_scenario_s01.py \
  --out /eval/<run_id>/s01_result.json

# 7. プレイヤーを Cmd+Q で終了し、記録を確認する
cat eval/<run_id>/s01_result.json "$OUT/result.json"
open "$OUT/scenario_start.png" "$OUT/scenario_end.png"
```

- プレイヤーの終了記録は、終了時と読み込み完了から 180 秒後の早い方で 1 回だけ
  書く。手順 6 は開始のスクリーンショットから 180 秒以内に走り終える。超えた
  場合はプレイヤーを起動し直す。
- 終了は Cmd+Q で行う。強制終了では終了記録が書かれないことがある。
- やり直す場合はプレイヤーを起動し直す。
- 生成されるシーンは
  `unity/Assets/Environments/Recon/Scenes/ReconScenario.unity`。PLY の絶対パスが
  保存されるため、コミットしない。
- `BuildMacPlayer` は、シーンがあればそのままビルドする。入力や L を変えた場合は
  手順 2 からやり直す。シーンが無ければ生成し、`RECON_BUILD_PATH` が未指定なら
  ビルドしない。

| 環境変数 | 必須 | 内容 |
|---|---|---|
| `RECON_PLY_PATH` | シーン生成 | PLY の絶対パス |
| `RECON_ALIGN_JSON` | シーン生成 | `recon_up_axis.py` の出力 JSON |
| `RECON_GROUND_EXTENT_M` | 任意 | 地面の長辺の実寸 L [m]。既定 6.0 |
| `RECON_GROUND_THICKNESS` | 任意 | 地面コライダの厚み（PLY の座標単位）。既定 1.0 |
| `RECON_BUILD_PATH` | 任意 | プレイヤーの出力先 |

`run_scenario_s01.py` の引数：

| 引数 | 既定 | 内容 |
|---|---|---|
| `--speed` | 0.15 | 前進速度 [m/s] |
| `--distance` | 1.0 | 目標距離 [m] |
| `--duration` | 0 | 指令時間 [s]（シミュ時刻）。0 なら distance / speed |
| `--out` | なし | 結果 JSON の出力先 |
| `--odom-timeout` | 60 | 開始前に `/odom` などを待つ時間 [s] |

指令は時間で打ち切る開ループで、`/odom` を見て止めることはしない。

## 4. 完走の確認方法

- スクリプトが終了コード 0 で終わり、1 行の要約を出す。非 0 は `/odom` が
  来ないなど、計測できなかった場合である。値の大小は判定しない。
- 記録する S01 の計測項目は、距離の誤差、横方向の誤差、最終ヨー誤差。
  左右の車輪速度差は、このスクリプトでは記録しない。
- `s01_result.json` の項目（開始姿勢のフレームで、x が前方、y が左）：

| 項目 | 内容 |
|---|---|
| `start`, `end` | `/odom` の姿勢（x, y [m]、yaw [rad]） |
| `traveled_m` | 前進方向の変位 |
| `lateral_m` | 横方向の変位 |
| `yaw_deg` | ヨーの変化（反時計回りが正） |
| `distance_error_m` | `traveled_m` - 目標距離 |

- `/odom` の yaw は仮想 Pico の IMU の値で、車両の Unity 上の向きから決まる。
  開始時に 0 とは限らないため、変位は開始姿勢のフレームで計算する。
- プレイヤーの `result.json` の項目：

| 項目 | 内容 |
|---|---|
| `success` | splat の読み込みと記録ができた。走行の成否ではない |
| `splatCount` | 読み込んだガウシアン数 |
| `scaleFactor` | 環境に付けた一様スケール s |
| `groundExtentM_u`, `groundExtentM_v` | スケール後の地面の広がり [m] |
| `groundTopY` | 地面上面のワールド Y |
| `vehicleStart`, `vehicleEnd` | ワールドの位置 [m] と `yawDeg`（Unity の向き、上から見て時計回りが正） |
| `vehicleDisplacement` | 開始フレームでの変位（`dx` 前方、`dy` 左、`dz` 上、`dyawDeg` 反時計回りが正） |
| `elapsedSeconds` | 開始記録から終了記録までの実時間 |
| `screenWidth`, `screenHeight`, `graphicsDeviceName` | 描画環境 |
| `error` | 失敗の理由（成功なら空） |

- `s01_result.json` はエンコーダと IMU から求めたオドメトリ、`vehicleDisplacement` は
  Unity 上の車両の姿勢そのもので、両方を記録する。
- `scenario_start.png` と `scenario_end.png`（同じ視点。HUD は写らない）で、
  車両が地面に載り、前進していることを目視する。

## 5. 結果（サンプルでの記録）

2026-11-28 に実施した。ROS 側は起動済みの rus-ros-jazzy コンテナ
（docker/compose.yaml + compose.ddr.yaml の構成、/ddr_ws はビルド済み）に
docker exec で入り、プレイヤーはバイナリを直接起動して
`-ddQuitAfter 280` で終了させた（§3 の `open` + Cmd+Q と等価な自動実行）。
実行記録は記録仕様（recording_spec.md）の形で
`eval/20261128T060453Z_s01/` に残した（bag（mcap、16,362 メッセージ）、
meta.json、scenario.yaml、s01_result.json、unity_result.json、
scenario_start.png、scenario_end.png、player.log、sim_launch.log）。

| 項目 | 値 |
|---|---|
| 実施日・環境 | 2026-11-28、Apple Silicon の Mac（Unity 6000.0.85f1 のプレイヤー）＋ rus-ros-jazzy（ddr_bringup sim.launch.py、ROS_DOMAIN_ID=20） |
| 入力 PLY | Nerfstudio 公式サンプル vegetation の再構成（534,709 ガウシアン） |
| L [m] / `scaleFactor` | 6.0 / 0.2642 |
| 地面の広がり（u × v）[m] | 5.64 × 6.00 |
| `traveled_m` | 0.9890 |
| `lateral_m` | 0.0000 |
| `yaw_deg` | -0.00（変化なし） |
| `distance_error_m` | -0.0110 |
| `vehicleDisplacement`（dx, dy, dz, dyawDeg） | (0.9889, -0.0000, 0.0, 0.0)。/odom 側の計測とほぼ一致 |
| スクリーンショットの所見 | 車両が地面コライダの上に載り、開始→終了で約 1 m 前進した位置に移っていることを確認した。視点は地面全体（約 6 m）を見渡す距離のため、車両は小さく写る |

/odom の開始 yaw は -2.637 rad だった。IMU 由来の絶対方位であり、
シナリオの初期姿勢 (0, 0, 0) とは原点の取り方が異なるため、
変位は §4 のとおり開始姿勢のフレームで計算した。

## 6. 注意点

- splat は LiDAR の応答を持たない。シーンのコライダは地面だけで、`/scan` の
  水平なビームは当たらないため、大部分（想定ではすべて）が無効値 0.0
  （当たらない場合の値）になる。SLAM や障害物回避の確認には使えない。
- 車両は運動学で transform を直接動かす。地面コライダは車両の高さや走行に
  影響せず、再構成の凹凸にも追従しない。完走は、地形や衝突の再現を確かめた
  ことにはならない。
- サンプルのスケールは任意単位の再構成に与えた運用値で、画面上の大きさの比は
  実寸を表さない。
- 背景の splat がカメラと地面の間にあると、車両が隠れることがある。

## 7. 関連 Issue

- M3-a：上向き合わせ
- M3-b：簡易衝突形状の併置と物理確認
- 既存シナリオの実行
