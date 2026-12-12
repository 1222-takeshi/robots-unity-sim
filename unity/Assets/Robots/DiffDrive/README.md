# DiffDrive

2輪車両（diff-drive-robot）の Unity アセット置き場です。車体と室内コースはシーンの手作業ではなくコードから生成します。仮想 Pico（ファームウェアの相手役をする TCP サーバ）もここに含まれます。

## VirtualPico（仮想 Pico）

Pico ファームウェアの相手役を Unity 上で務める TCP サーバ。diff-drive-robot の
base_driver が実機の代わりに接続し、`VEL` を送ると `ENC` / `IMU` が返る。
仕様の正は diff-drive-robot リポジトリの `tools/mock_pico/`（Python 製モック）で、
通信形式・車輪モデル・ウォッチドッグ・仮想時間の進め方までそれに合わせてある。
Python 版との違いは、置き場所が Unity の中になり、車体の実測値を返せる受け口があることだけ。

### 置き場所

- `Runtime/VirtualPico/` … 本体。通信と計算は UnityEngine に依存しない純粋な C#。
  - `VirtualPicoProtocol` … 行分割と VEL 解釈（ファームウェアの strtol の読み方まで同じ）
  - `VirtualPicoWheelModel` … ランプ・F/P_true 換算・ウォッチドッグ（FR-M-9/10/13/14）
  - `VirtualPicoBody` … 差動駆動の運動学と IMU 行（FR-M-11/12）
  - `VirtualPicoCore` … 周期管理と仮想時間、イベント記録
  - `VirtualPicoServer` … TcpListener の待ち受け。同時に相手は 1 つだけで、新しい接続が来たら入れ替える
  - `VirtualPicoVehicle` … 車体との受け渡し口（`IVirtualPicoVehicle` / `IVirtualPicoVehicleFeedback`）と実測スナップショット
  - `VirtualPicoBehaviour` … シーンに置くコンポーネント
- `Tests/Editor/` … EditMode テスト。期待値は Python 版のテストに合わせている

### 使い方

1. 車体の GameObject（または別の GameObject）に `VirtualPicoBehaviour` を付ける
2. `IVirtualPicoVehicle` を実装した車体コンポーネントを vehicleComponent に指定する
   （空なら同じ GameObject から探す）。指令は VEL 値と車輪角速度 [rad/s] で渡る
3. 既定では TCP 9000 番で待ち受ける。ROS 側は `PICO_TCP=host.docker.internal:9000`
   または launch 引数 `pico_tcp` で接続する
4. 車体が `IVirtualPicoVehicleFeedback` も実装し、useVehicleFeedback を有効にすると、
   ENC / IMU 行は内部モデルではなく車体の実測値で作る（内部の車輪モデルも並行して進み、
   指令はこちらから渡り続ける）

### 既定値（mock_pico / params_sim.yaml と同じ）

| 項目 | 値 |
| --- | --- |
| ポート | 9000 |
| 制御周期 | 0.1 s（ENC / IMU は 10 Hz） |
| ウォッチドッグ | 0.3 s（有効な VEL が途絶えたら即停止） |
| 車輪半径（真値） | 0.0335915 m |
| 車輪間距離（真値） | 0.12873 m |
| エンコーダ（真値） | 20 パルス/回転 |
| ファームウェア想定スリット数 | 24 |
| VEL 255 のときの回転数 | 50 rpm（ファームウェア単位） |
| ランプ | 5 rpm / 周期 |

### 動作の要点

- 切断しても車輪はすぐには止めない。VEL が来なくなるため、ウォッチドッグで 0.3 秒後に止まる
- サーバ停止・コンポーネント無効化のときは即時停止し、車体へも StopWheels を呼ぶ
- 完全停止中（目標 0 でランプも 0）は ENC 行を送らない。IMU 行は常に出る
- 姿勢は仮想時間で進む。ホストが 1 秒より長く止まったら周期時計を合わせ直す（resync）

### 確認方法

Unity の Test Runner（EditMode）で `Robots.DiffDrive.Tests` を実行する。
プロトコル・車輪モデル・仮想時間・ループバック接続のテストが入っている。

## 車体と部屋（Vehicle / Room）

## 構成

- `Vehicle/Runtime`
  - URDF 相当の寸法、差動2輪の計算、車輪、車体、生成処理、検証処理
- `Vehicle/Editor`
  - 現在のシーンへ車体を生成するメニューと、選択した車体の検証メニュー
- `Room/Runtime`
  - 床、4面の壁、四隅マーカー、スタート線を持つ最小の室内コース
- `Room/Editor`
  - 現在のシーンへ部屋を生成するメニューと、選択した部屋の検証メニュー
- `Tests/Editor`
  - 寸法、座標変換、運動計算、生成後の階層と寸法を確認する EditMode テスト

`ProjectSettings` と `EditorBuildSettings` は変更していません。シーンも保存していないため、必要なシーンで生成メニューを実行してください。

## 車体の出典と座標

寸法の出典は diff-drive-robot の `ros2_ws/src/ddr_description/urdf/ddr.urdf.xacro` です。

| 項目 | 値 | URDF 上の扱い |
| --- | ---: | --- |
| 車輪中心間距離 | 0.12873 m | 2026-11-29 実測（幾何学的なトレッド） |
| 車輪直径 | 0.067183 m | 2026-11-29 実測（タイヤ外径、左右平均由来の代表値） |
| 車輪半径 | 0.0335915 m | 直径から算出。`params_sim.yaml` の `wheel_radius` と一致 |
| 車体 | 0.20 × 0.15 × 0.04 m | URDF の provisional 値 |
| 車輪幅 | 0.024567 m | 2026-11-29 実測（左右平均） |
| キャスター半径 | 0.015 m | URDF の球形状 |
| IMU 位置 | (0, 0, 0) m | URDF の `imu_joint` |
| laser 位置 | ROS (0.05, 0, 0.05) m | URDF の `laser_joint` |

ROS 座標は x=前方、y=左、z=上です。Unity へは `Unity = (-ROS y, ROS z, ROS x)` で変換します。そのため Unity では z=前方、左車輪は x=-0.06435 m、右車輪は x=+0.06435 m、`laser_frame` は (0, 0.05, 0.05) m です。

生成される主な階層は次のとおりです。

```text
base_link
├─ Chassis
├─ left_wheel
├─ right_wheel
├─ caster
├─ base_footprint
├─ imu_link
└─ laser_frame
```

今回は座標系の置き場として `laser_frame` を作るだけです。LiDAR の計測や `/scan` の配信は含みません。

## 駆動の境界

- `DiffDriveWheel` は1車輪の角速度、接地点速度、累積回転角だけを扱います。指令角速度はモーターモデル（下記）を通して実際の角速度になります。
- `DiffDriveVehicle` は左右車輪へ速度を与え、`FixedUpdate` で車輪の回転と車体の平面移動を進めます。
- `DiffDriveKinematics` は速度変換と pose の積分だけを行い、Transform や通信を扱いません。
- 仮想Picoや通信アダプタは、次のどちらかを呼ぶ想定です。

```csharp
vehicle.SetWheelSurfaceSpeed(leftMetersPerSec, rightMetersPerSec);
vehicle.SetWheelAngularVelocity(leftRadPerSec, rightRadPerSec);
```

TCP、ROS、仮想Pico固有の処理は `Vehicle` と `Room` には入れていません。

## モーターモデル（車輪ごとの個体差）

`DiffDriveMotorModel`（`Vehicle/Runtime`）は、指令角速度がそのまま車輪の回転になる理想モデルに、実車の左右個体差を近似する3要素を挟みます。モデル化の対象は、実車 Pico の PID + エンコーダで達成される「車輪速度の応答」です。ファームウェア側のランプ等（`VirtualPicoWheelModel`）とは別の層で、指令は 車体アダプタ → `DiffDriveVehicle` → `DiffDriveWheel` → モーターモデル → 実際の角速度 の順に流れます。車輪の回転・接地点速度・エンコーダ相当の実測（アダプタの ENC）は実際の角速度から作るため、ゲイン差や遅れは実測にも現れます。

パラメータは `DiffDriveWheel` の Inspector 項目（`motorGain` / `motorDeadbandRadPerSec` / `motorTimeConstantSec`）で左右別々に設定します。生成した車体では両輪とも既定値です。

| パラメータ | 単位 | 既定値 | 意味 | 実車側の対応 |
| --- | --- | ---: | --- | --- |
| `motorGain` | 無次元 | 1 | 指令角速度への倍率（トリム） | トリム（`PWM_TRIM_LEFT` / `PWM_TRIM_RIGHT`）で左右の実 RPM を揃えた後に残る出力差の倍率。左右の実 RPM 比較の比から決める |
| `motorDeadbandRadPerSec` | rad/s | 0 | この角速度以下の指令では動かない | 実車で回り始める目標 RPM を rad/s に換算したもの（rpm × 2π / 60） |
| `motorTimeConstantSec` | s | 0 | 実際の角速度が目標へ追従する一次遅れの時定数。0 なら遅れなし | 実車のステップ指令への立ち上がり（目標の約 63% に達するまでの時間） |

効き方は次のとおりです。目標角速度は、指令の絶対値がデッドバンド以下なら 0、そうでなければ 指令 × ゲイン です。実際の角速度は目標へ一次遅れ（時定数）で追従し、時定数 0 のときは即座に目標と一致します。

既定値（ゲイン 1、デッドバンド 0、時定数 0、左右対称）では指令 = 実際の角速度になり、従来の理想モデルと完全に同じ動作です。既存のテストと過去の走行確認の結果は変わりません。個体差を入れる場合は、実測（同じ目標 RPM での左右の実 RPM 比較、回り始める目標 RPM、ステップ応答の立ち上がり）から左右別に値を決めてください。実車の調整順は トリム → 幾何 → PID で、sim 側のこのモデルはその結果として達成される応答を写すものです。

## 部屋

`DiffDriveRoomDimensions.BuilderDefaults` は、実在の部屋を測った値ではなく、最小コースを再現するための構築用既定値です。内寸 4 m × 4 m、壁高 1 m、壁厚 0.05 m、床上面 y=0 です。寸法を変える場合は構造体の値を変更して再生成してください。

壁と床には Cube の Collider を残すため、後段の LiDAR Raycast の対象として使えます。四隅には色の異なるマーカー、原点にはスタート線を置きます。

## Unity Editor での使い方

1. Unity 6000.0.85f1 で、このリポジトリの `unity` フォルダを開きます。
2. 対象シーンを開きます。
3. メニュー `Robots > DiffDrive > Room > 1. Build room in current scene` を実行します。
4. メニュー `Robots > DiffDrive > Vehicle > 1. Build vehicle in current scene` を実行します。
5. 車体を確認する場合は `base_link` を選択し、`Robots > DiffDrive > Vehicle > 2. Validate selected vehicle` を実行します。
6. 部屋を確認する場合は `DiffDriveRoom` を選択し、`Robots > DiffDrive > Room > 2. Validate selected room` を実行します。
7. シーンとして使う場合は、生成結果を確認してから利用側でシーンを保存します。

作り直す場合は、同じメニューを再実行してください。生成済みの `base_link` または `DiffDriveRoom` がある場合は、新しい生成結果に置き換わります（手作業で削除する必要はありません）。

## テスト

Unity Editor の Test Runner で EditMode の `Robots.DiffDrive.Tests` を実行します。batchmode では次の形式です。`<UNITY>` は Unity 6000.0.85f1 の実行ファイルに置き換えます。

```sh
<UNITY> -batchmode -nographics \
  -projectPath unity \
  -runTests -testPlatform EditMode \
  -testFilter Robots.DiffDrive.Tests \
  -testResults /tmp/diffdrive-test-results.xml \
  -logFile /tmp/diffdrive-unity-test.log
```

テストでは、URDF の寸法と座標変換、直進・その場回転・円弧の計算、生成後のリンク階層、車輪間距離、`laser_frame` の親子関係と位置、部屋の内寸と壁内面、床上面を確認します。生成メニューを再実行しても生成物が重複せず、置き換わることも確認します。

## 車体アダプタと DDPlayer

仮想 Pico と車体をつなぎ、単体で起動できるプレーヤー（DDPlayer）にするための層です。

### 置き場所とアセンブリ

- アダプタ本体は `Runtime/Adapter/`（`Robots.DiffDrive.Runtime` アセンブリ）。`Robots.DiffDrive.Runtime.asmdef` の references に `Robots.DiffDrive.Vehicle` を 1 本追加しています。Runtime はもともと ROS-TCP-Connector を参照する DiffDrive の統合層であり、車体側（Vehicle）は依存を持たないままに保てるためです。アダプタ用のアセンブリは新設していません。
- 換算だけの純粋コード（`DiffDriveVehicleFeedbackMath`）と鮮度管理（`DiffDriveVehicleFeedbackBuffer`）も同じ場所に置き、UnityEngine なしでテストできるようにしています。
- プレーヤー用の設定と HUD は `Runtime/Player/`、シーン生成とビルドは `Editor/DiffDriveProjectSetup.cs`（`Robots.DiffDrive.Editor` アセンブリ）です。

### 指令と実測の変換

- 指令：仮想 Pico のコアが出す車輪角速度 [rad/s] を `DiffDriveVehicle.SetWheelAngularVelocity` へそのまま渡します。符号の対応は車体の運動学（右車輪が速いと左へ曲がり、ROS の yaw が増える）と一致します。
- 実測 ENC：車輪角速度から `|ω| × 60 / (2π) × P_true / F` でファームウェア単位の rpm に換算します（既定は P_true=20、F=24、符号なし。`signedEnc` を有効にした場合だけ符号を付けます）。換算は mock_pico の `MeasuredRpm` と同じで、ファームウェアモデルが出す ENC 行と一致することをテストで確認しています。
- 実測 IMU：ROS の yaw と gz は Unity の yaw と yaw 角速度の符号反転です（座標変換 Unity = (-ROS y, ROS z, ROS x) の帰結）。

### 実測の鮮度

実測モードでは古い値を出し続けないようにしています。

- アダプタは物理ステップごとに実測を取り込みますが、`maxFeedbackAge`（既定 0.3 秒＝制御周期 0.1 秒の 3 周期）を超えたサンプルは返しません。車体が無い・値が有限でない場合もサンプルを消します。
- `VirtualPicoBehaviour` も、実測が取れない物理ステップではスナップショットをクリアします。この場合コアは内部モデル（ファームウェアの車輪モデル）へ自動で戻ります。

### DDPlayer のビルド

Editor メニュー `Robots > DiffDrive > Player > 1. Build DiffDrive scene` で `Assets/Robots/DiffDrive/Scenes/DiffDrive.unity` を生成し、`2. Build DDPlayer (macOS)` で `unity/Builds/DDPlayer.app` を作ります。EditorBuildSettings は書き換えず、対象シーンはビルド時に直接指定します。productName はビルド中だけ `DDPlayer` に変えて元へ戻すため、`ProjectSettings.asset` に差分は残りません。

batchmode では次の形式です。

```sh
<UNITY> -batchmode -nographics -quit -projectPath unity \
  -executeMethod Robots.DiffDrive.Editor.DiffDriveProjectSetup.BuildScene \
  -logFile /tmp/ddplayer-buildscene.log
<UNITY> -batchmode -nographics -quit -projectPath unity \
  -executeMethod Robots.DiffDrive.Editor.DiffDriveProjectSetup.BuildMacPlayer \
  -logFile /tmp/ddplayer-buildplayer.log
```

シーン生成時のシナリオは環境変数 `DD_SCENARIO` で選びます（`plain` = 素の部屋が既定、`obstacles` = 障害物 5 個、`house` = 間仕切り 4 本で 3 空間を構成、`dynamic` = 動く障害物と時刻指定の出現イベント、`dynamic_probe` = 未実走要素の試験、`dynamic_crossing_probe` = 到達中の横断の試験、`dynamic_clear` = 経路を塞がない動く物体の正式計測）。定義は `Room/Runtime/DiffDriveScenario.cs` で、正本は diff-drive-robot の `tools/sim_eval/scenarios/obstacles.yaml` と `house.yaml`（設計と事前登録は diff-drive-robot の `docs/sim-cam-extra-scenarios.md`）です。Editor メニューからは `1b` / `1c` / `1d` / `1e` / `1f` / `1g` でも選べます。シナリオを変えるときはシーンを生成し直してからプレーヤーをビルドしてください。

`dynamic` は 動作確認専用（評価シナリオへの登録対象外）で、正本は diff-drive-robot の `tools/sim_eval/scenarios/dynamic.yaml` です。`DiffDriveDynamicRuntime` がアクターの運動とイベントを処理し、アクターの真値を `/sim/truth/actor/<name>`、発火したイベントを `/sim/events` に出します。`dynamic_probe`も合否基準を持たない試験専用で、正本は diff-drive-robot の `tools/sim_eval/scenarios/dynamic_probe.yaml` です。triggered / hidden アクター、ドアパネル、`ego_within`、`repeat_every` を 1 シナリオに含みます。`dynamic_crossing_probe`も閾値・合否・有効条件を持たない試験専用で、正本は diff-drive-robot の `tools/sim_eval/scenarios/dynamic_crossing_probe.yaml` です。objects / doorways は無く、hidden アクター `X1` を `ego_within` イベントの show で出現させて一度だけ横切らせます。地図化経路と到達ゴールは sim 側だけで駆動します。`dynamic_clear`は合否なしの試験ではなく、経路を塞がない動く物体がある環境で既存の地図化・到達の物差しを流用する正式計測シナリオで、正本は diff-drive-robot の `tools/sim_eval/scenarios/dynamic_clear.yaml`、基準の所在は diff-drive-robot 側の計測前登録です。objects / doorways / events は無く、アクター `A1` が (-0.50, 1.75) と (0.50, 1.75) の間を 0.15 m/s で pingpong 往復します（dwell なし、at_start）。

シーンの中身は、ROSConnection（127.0.0.1:10001、ConnectOnStart）、部屋と車体（既存 Builder で生成）、車体ルート上の仮想 Pico（ポート 9000、アダプタ経由で車体と接続、実測モード有効）と /clock publisher、`laser_frame` 上の LiDAR publisher、設定と HUD です。画面左上の HUD に、ROS-TCP と仮想 Pico の接続状態、/clock の時刻、最新の指令（VEL と車輪角速度）、/scan の件数と最短距離を表示します。

### 起動と終了

```sh
open unity/Builds/DDPlayer.app
# または直接
unity/Builds/DDPlayer.app/Contents/MacOS/DDPlayer -rosIP 127.0.0.1 -rosPort 10001 -picoPort 9000
```

起動引数は `-rosIP`、`-rosPort`（既定 10001）、`-picoPort`（既定 9000）、`-ddQuitAfter <秒>`（指定秒数で自動終了）、`-ddEvalDir <dir>`（評価ログの追記先）、`-profile <path>`（個体プロファイルの指定）です。終了は Cmd+Q、または `-ddQuitAfter` を使います。

### /sim/reset（共通手順）

シーンには共通手順（`docs/sim_common/sim_reset.md`）の受け手が入っています。`SimResetService` が `/sim/reset_request` を受け、車体ルートの `DiffDriveSimResetTarget` が次を初期状態へ戻します。

- 車体の姿勢（開始位置・向き）と車輪の積分角、モーターモデルの状態（指令・目標・実際の角速度）
- 仮想 Pico の内部状態（指令・ランプ・姿勢・周期時計）と、実測フィードバックのサンプル（リセット後の車体状態で取り直します）

`/clock` は約束どおり巻き戻しません。ROS 側では、リセット後に AMCL へ `/initialpose` を再投入する前提です。

### 個体プロファイル（段階1）

個体差パラメータはリポジトリ直下 `profiles/` の YAML（ROS 2 パラメータ形式）から読みます。設計は `docs/sim2real/parameter_profiles.md` です。

- 型式既定は `profiles/diffdrive/default.yaml` で、値は現在の正（URDF 実測・コード既定）と同値です。プロファイル経由でも従来動作は変わりません。
- 車体ルートの `DiffDriveProfileLoader` が Play の物理開始前に層（コード既定 < 型式既定 < 個体）を解決し、`DiffDriveVehicle.dimensions`（wheelDiameter / wheelSeparation）、左右 `DiffDriveWheel` の wheelRadius と motor* 項目へ適用します。あわせて、VirtualPicoBehaviour（幾何とファームウェア量）と LiDAR／camera／sonar の各パブリッシャへも適用し、適用内容の要約がログに残ります。解決結果（robot / unit / ハッシュ）は `[DiffDrive] profile ...` としてログに残ります。
- 個体プロファイルは Editor ではローダの `unitProfilePath`、プレーヤーでは起動引数 `-profile <path>` で指定します。指定したファイルが無い・不正な場合はエラーで止まります。型式既定が見つからない場合だけ、警告を出してコード既定値で続行します。
- 適用範囲は、幾何2量とモーターモデルに加え、`firmware` 節（VirtualPicoBehaviour の幾何・ファームウェア量）、`lidar`／`camera`／`sonar` の各節（sonar は取り付け条件を含む）まで広がっています。

### 結合確認の合格条件

ROS 側（diff-drive-robot の `sim.launch.py`）とつないだときに、次をすべて満たすことを合格とします。

- 仮想 Pico が 9000 で待ち受け、base_driver が接続する（プレーヤーのログに `listening on 0.0.0.0:9000`、HUD の client が connected）。
- teleop の VEL で車体が前後・旋回し、ENC / IMU が返る。
- `/odom` と TF が記録でき、record_tf → check_tf が PASS する（mock_pico での結合リハーサルと同じ手順）。
- `/clock` が単調に進む。`/scan` が `laser_frame`・5 Hz・360 本で出て、壁までの距離が HUD の最短距離と概ね一致する。
- 接続を切ると、仮想 Pico のウォッチドッグ（0.3 秒）で車体が止まる。
