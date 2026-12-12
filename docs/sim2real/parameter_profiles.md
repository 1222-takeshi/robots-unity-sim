# 個体プロファイル schema 設計（ドラフト）

状態: ドラフト（2026-11-22）。本書は設計提案であり、既存の要件（requirements.md）と
設計（design.md）を変更しない。パラメータの合格基準や数値基準は本書では新設せず、
必要な箇所は既存の要件・基準を参照する。

## 1. 目的と原則

方針（2026-11-22）に基づく。

- 個体差で変わるパラメータ（車体幾何／モーター特性／センサ特性／制御）は外部ファイルに
  外出しし、sim と実機が**同じ構造**のパラメータを読む形にする。
- 実機ごとに「個体プロファイル」を 1 つ持ち、実機投入時はそこだけ差し替える。
- 形式は ROS 2 のパラメータ（YAML）に寄せる。
- 狙いは「実機で測る → プロファイルを書き換える → sim が同じ挙動になる → sim で詰める
  → 実機に戻す」の往復が回るレベル。

本書の範囲は schema（ファイルの構造・キー・単位・読み込み経路・優先順位）の設計まで。
ローダの実装と既存値の移行は段階計画（§8）に分ける。

## 2. 現状の棚卸し（2026-11-22、origin/main 12ecc30 時点）

同じ物理量が置き場所ごとに別々に保持され、値が食い違う例もある。

### 2.1 DiffDrive（Unity 側）

| パラメータ | 現在の置き場所 | 備考 |
|---|---|---|
| 車体寸法・車輪径・トレッド・キャスター・IMU/LiDAR 位置 | `DiffDriveVehicleDimensions.UrdfDefaults`（C# 定数）＋シーン/プレハブのシリアライズ値 | 出典は別リポジトリ diff-drive-robot の `ddr.urdf.xacro`。wheelDiameter 0.067183 m、wheelSeparation 0.12873 m は 2026-11-29 実測 |
| 車輪半径 | `DiffDriveWheel.wheelRadius`（シリアライズ値） | 寸法構造体と二重保持 |
| モーターモデル（ゲイン／デッドバンド／一次遅れ時定数） | 導入済み：`DiffDriveWheel` のシリアライズ項目 `motorGain` / `motorDeadbandRadPerSec` / `motorTimeConstantSec` から `DiffDriveMotorModel.Configure()` へ | 既定値 1 / 0 / 0 で従来の理想モデルと同一動作。本書の最初の適用例（§5） |
| 仮想 Pico の車輪モデル（ランプ、ウォッチドッグ、エンコーダスリット数 F と P_true 等） | `VirtualPicoWheelModel` のコンストラクタ既定値（コード内） | 仕様の正は diff-drive-robot の `tools/mock_pico/wheel_model.py`。スリット数は実機の物理特性そのもの |
| LiDAR（ビーム数、距離範囲、周期） | `DiffDriveLidarMath` の const（360 本、0.12〜8.0 m、5 Hz）を `DiffDriveLidarPublisher` のシリアライズ項目が参照 | センサ特性。実機センサ（YDLIDAR X4）の特性とは別に管理されている |
| camera（解像度、水平視野角、周期） | `DiffDriveCameraMath` の const を `DiffDriveCameraPublisher` のシリアライズ項目が参照 | Raspberry Pi Camera Module v2 の代表値（水平視野角 62.2 度はデータシート値）。プロファイル schema 対応済み。取り付け位置の暫定値（前方 0.09 m、上方 0.08 m）は `DiffDriveCameraMath` の定数で管理し、schema の対象外 |
| sonar（測距範囲、ビーム角、分散、周期、取り付け条件） | `DiffDriveSonarMath` の const を `DiffDriveSonarPublisher` のシリアライズ項目と `DiffDriveProjectSetup` のフレーム配置が参照 | HC-SR04 級の代表値（0.02〜4.0 m、ビーム角約 15 度、分散は標準偏差 0.01 m の二乗、10 Hz）。取り付け条件は diff-drive-robot の `docs/sim-cam-sonar-mounting.md` にある前方 3 本配置と床面反射対策の設計値。プロファイル schema 対応済みで、レイ本数（16 本）は schema の対象外 |
| 部屋の寸法 | `DiffDriveRoomDimensions.BuilderDefaults`（C# 定数） | 環境側。個体差ではないのでプロファイル対象外（§3.3） |
| 接続先（ROS IP/ポート、Pico ポート） | `DiffDrivePlayerConfig` のシリアライズ値＋コマンドライン上書き | 運用設定。プロファイル対象外（§3.3） |

### 2.2 DiffDrive（ROS 側）

| パラメータ | 現在の置き場所 | 備考 |
|---|---|---|
| wheel_radius / track | `sim2real_drivers` の DiffDriveNode の ROS パラメータ（既定 0.033 / 0.16） | **仮値**。URDF 実測（半径 0.0335915、トレッド 0.12873）と食い違う |
| mock の一次遅れ tau / むだ時間 dead | 同 node の `mock_tau_s`（0.1）/ `mock_dead_s`（0.05） | 動きのモデル（`FirstOrderDelay`）。Unity 側モーターモデルの時定数とは別管理 |
| 実機側（Pico ファームウェア、ddr_description） | 別リポジトリ diff-drive-robot | PWM_TRIM_LEFT/RIGHT、WHEEL_DIAMETER_MM 等。調整順は トリム → 幾何 → PID |

### 2.3 SO-101

| パラメータ | 現在の置き場所 | 備考 |
|---|---|---|
| 関節ごとの offset_ticks / direction / min・max [rad]、ボーレート | 較正 YAML（`so101_hardware/config/calibration_template.yaml`）を node の `calibration_file` パラメータで指定 | **個体差の中心**。既にファイル外出し済みで、design.md §3 も位置 limit の正を較正 YAML と定める。本書では置き換えず、プロファイルとの関係を §6.3 で扱う |
| 関節範囲 [rad] | Unity `SO101JointMath` の定数配列、URDF `so101_new_calib.urdf` の limit、較正テンプレートの 3 か所に重複 | 値は一致（URDF が出典）。URDF の velocity/effort は全関節一律 10 で、design.md §3 のとおり limit としては使わない |
| ドライブ特性（stiffness / damping / forceLimit / jointFriction / angularDamping / sign） | Unity の ScriptableObject `SO101DriveConfig`（`.asset`） | 関節ごとに保持。**アセット値とクラス既定値が食い違う例あり**（damping: アセットは関節により 400 / 100、クラス既定は 100）。design.md §6 の同定対象（stiffness/damping/jointFriction/遅れ）に対応 |
| サーボ指令特性 goal_speed / goal_acc | `so101_hardware/sts3215.py` のコンストラクタ既定値（1000 / 50、コード内定数） | ROS パラメータ化されていない |
| 指令タイムアウト、周期 | node の ROS パラメータ `command_timeout_s`（0.5）/ `rate_hz`（50）、Unity 側は `SO101JointCommandSubscriber.cmdTimeout`（0.5） | 両側で別管理（値は一致） |
| mock の tau / latency / noise 等 | node の `mock_*` パラメータ | 試験用のプラントモデル。個体特性ではない（§3.3） |

### 2.4 棚卸しの結論

- 外出しの土台は既にある：ROS 側はパラメータ宣言、SO-101 は較正 YAML、Unity 側は
  シリアライズ項目と ScriptableObject。不足しているのは**両側で同じ構造を読む約束**と
  **個体単位の差し替え点**。
- 値の食い違い（DiffDrive の wheel_radius/track 仮値、SO-101 の damping）が示すとおり、
  正の置き場所を 1 つに決めないと往復（実機で測る → sim に反映）が回らない。

## 3. プロファイルの構造

### 3.1 層（レイヤ）

値は次の順で重ねる（後が勝つ）。各層は §4 の形式の YAML ファイル。

1. **コード既定値**：現行の既定値そのもの。プロファイルが無い・キーが無い場合はこれが
   効き、従来動作と一致する（例：モーターモデルの理想既定 1 / 0 / 0）。
   ここでいう欠落は層の未指定または補完可能なキーの欠落を指し、指定したファイルの欠落は §7.2 に従う。
2. **型式既定ファイル**：ロボット型式ごとの標準値。実測で得た代表値（例：2026-10-17
   実測の車輪径・トレッド）をここに置く。
3. **個体プロファイル**：実機 1 台につき 1 ファイル。その個体で測った値だけを書く
   （sparse）。実機投入時の差し替えはこのファイルだけ。
4. **実行時上書き**：launch 引数・ROS パラメータ上書き。運用上の都合（接続先、mode、
   ポート等）だけに使い、物理量の上書きは監査のため解決済みプロファイルに記録する（§7）。

### 3.2 置き場所と命名（提案）

- 置き場所：リポジトリ直下の `profiles/`（sim と実機のどちらにも属さない中立の場所。
  Unity からも ROS パッケージからも相対参照しやすい）。
  - `profiles/diffdrive/default.yaml`（型式既定）
  - `profiles/diffdrive/<unit>.yaml`（個体。例：`unit-01.yaml`）
  - `profiles/so101/default.yaml`、`profiles/so101/<unit>.yaml`
- ファイル名の `<unit>` は実機の個体識別子（通し番号または機体名）。1 個体 1 ファイル。
- DiffDrive の実機側は別リポジトリ（diff-drive-robot）にあるため、実機投入時は個体
  プロファイルをそちらへコピーして使う運用を想定する（同期方法は未決事項、§9）。

### 3.3 プロファイルに入れるもの／入れないもの

入れる（個体差で変わる物理量）：

- 車体幾何の実測値（車輪径、トレッド、関節範囲の実測補正など）
- モーター／サーボ特性（ゲイン＝トリム、デッドバンド、一次遅れ時定数、指令速度・加速度）
- センサ特性（エンコーダのスリット数・ギア比、LiDAR の本数・距離範囲・周期、
  camera の解像度・水平視野角・周期、sonar の測距範囲・ビーム角・分散・周期・取り付け条件）
- 制御の個体依存量（ファームウェアのランプ、ウォッチドッグ、Unity ドライブ特性）

入れない：

- **評価の基準**（criteria 等）。基準はプロファイルで緩めない（従来原則どおり、基準は
  実機を見る前に固定）。
- **domain randomization の範囲**：エピソードごとに変わる量で、design.md §6 の設定
  ファイルが担当する。個体プロファイルは「その個体の中心値」を持つ。
- **運用設定**：mode、接続先、ポート、トピック名。従来どおり launch 引数と ROS
  パラメータで扱う。
- **環境**：部屋の寸法などシーン側の量。シーン／ビルダの既定が担当する。
- **試験用のプラント量**（mock の tau・latency・noise 等）：個体特性ではなく試験条件。
  ただし sim 側の応答モデルとして個体プロファイルの時定数を参照する使い方は妨げない。

## 4. 形式（ROS 2 パラメータ YAML に寄せる）

ROS 2 のパラメータファイルと同じ形にする：トップレベルは対象ノード名（または `/**`）、
その下に `ros__parameters`、配下はドット名に展開される入れ子マップ。ROS ノードは
パラメータ名をドット区切りで宣言すればそのまま読め、Unity 側ローダは同じ入れ子を辿る。

共通の決まり：

- キーは snake_case。値には SI 単位を使い、単位が曖昧なキーには接尾辞を付ける
  （`_m`、`_rad`、`_rad_per_s`、`_s`、`_hz`、`_ticks`）。無次元量（ゲイン、符号）は
  接尾辞なし。既存コードの命名（`DeadbandRadPerSec`、`wheel_radius` 等）と対応付ける。
- 左右対称な量は `wheels.left` / `wheels.right` のように対象ごとに分ける。関節は
  `joints.<関節名>` で、名前は較正 YAML・URDF と同じものを使う。
- 先頭に `profile` 節（メタ情報）を必ず置く：`robot`（型式）、`unit`（個体。型式既定
  ファイルでは `default`）、`schema_version`（本書の版。初版は 1）。
- 未知のキーは読み手が警告して無視する（前方互換）。必須キーの欠落はコード既定値で
  補う（§3.1 の層）。

## 5. 最初の適用例：DiffDrive モーターモデル

2 輪トラックのモーターモデル（車輪ごとにゲイン・デッドバンド・一次遅れ。導入済み）を
最初の適用例とする。意味は実装（`DiffDriveMotorModel`）の定義どおり：

- `gain`：指令角速度への倍率（トリム）。実車の PWM_TRIM に対応。
- `deadband_rad_per_s`：この角速度 [rad/s] 以下の指令では動かない。
- `time_constant_s`：一次遅れの時定数 [s]。実車の PID＋エンコーダで達成される車輪速度
  応答の立ち上がりの近似。
- 既定（1 / 0 / 0）では指令がそのまま実際の角速度になり、従来動作と一致する。

```yaml
/**:
  ros__parameters:
    profile:
      robot: diffdrive
      unit: unit-01
      schema_version: 1
    vehicle:
      # 幾何（型式既定は 2026-11-29 実測。個体で測り直したらここが変わる）
      wheel_diameter_m: 0.067183
      wheel_separation_m: 0.12873
    wheels:
      left:
        motor:
          gain: 1.0
          deadband_rad_per_s: 0.0
          time_constant_s: 0.0
      right:
        motor:
          gain: 1.0
          deadband_rad_per_s: 0.0
          time_constant_s: 0.0
    firmware:
      # 仮想 Pico／実機ファームウェア側の量（VirtualPicoWheelModel に対応）
      target_rpm_max: 50.0
      ramp_rpm_per_step: 5.0
      control_period_s: 0.1
      watchdog_s: 0.3
      encoder:
        firmware_slits: 24.0
        true_slits: 20.0
        gear_ratio: 1.0
        edges_per_slit: 1.0
    lidar:
      beam_count: 360
      range_min_m: 0.12
      range_max_m: 8.0
      publish_rate_hz: 5.0
    camera:
      # DiffDriveCameraMath の既定に対応
      image_width_px: 640
      image_height_px: 480
      horizontal_fov_deg: 62.2
      publish_rate_hz: 10.0
    sonar:
      # DiffDriveSonarMath の既定に対応
      range_min_m: 0.02
      range_max_m: 4.0
      field_of_view_rad: 0.261799
      range_variance_m2: 0.0001
      publish_rate_hz: 10.0
      mount:
        # 取り付け条件（base_link 原点からの位置と、振り角・上向きの傾き）
        forward_m: 0.10
        side_m: 0.05
        up_m: 0.10
        yaw_deg: 45.0
        tilt_deg: 7.0
```

ROS 側との対応（読み替えは 1 か所に集める。design.md §4 の「変換は driver の 1 か所」
の原則に従う）：

| プロファイル | ROS 側の現在値 | Unity 側の現在値 |
|---|---|---|
| `vehicle.wheel_diameter_m` / 2 | DiffDriveNode `wheel_radius`（仮値 0.033 → 実測 0.0335915 に是正される） | `DiffDriveVehicleDimensions.wheelDiameter`、`DiffDriveWheel.wheelRadius` |
| `vehicle.wheel_separation_m` | DiffDriveNode `track`（仮値 0.16 → 実測 0.12873 に是正される） | `DiffDriveVehicleDimensions.wheelSeparation` |
| `wheels.<side>.motor.*` | （対応物なし。mock の `mock_tau_s` は試験用プラントで別） | `DiffDriveWheel.motorGain` / `motorDeadbandRadPerSec` / `motorTimeConstantSec` |
| `firmware.encoder.*` | diff-drive-robot 側のエンコーダ定数 | `VirtualPicoWheelModel` の引数 |
| `lidar.*` | 実機ドライバ側の LaserScan 設定 | `DiffDriveLidarPublisher` の各項目 |
| `camera.*` | 消費ノードなし（`profile.py` が解決・照合用に保持） | `DiffDriveCameraPublisher` の `imageWidth` / `imageHeight` / `horizontalFovDeg` / `publishRateHz` |
| `sonar.*`（`mount` を除く） | 消費ノードなし（`profile.py` が解決・照合用に保持） | `DiffDriveSonarPublisher` の `rangeMin` / `rangeMax` / `fieldOfViewRad` / `rangeVariance` / `publishRateHz` |
| `sonar.mount.*` | 消費ノードなし（`profile.py` が解決・照合用に保持） | シーン生成時のフレーム配置（`DiffDriveProjectSetup` が `DiffDriveSonarMath` の設計値で配置） |

ROS 側の `profile.py` は camera / sonar の既定値と検証を持ち、解決値を正規化ダンプと
ハッシュ（§7.4）に含める。

実測との対応（2026-11-28〜29 の実測項目）：左右の実 RPM 比較 → `gain` の左右差、
回り始める目標 RPM → `deadband_rad_per_s`（rad/s 換算）、ステップ応答の立ち上がり →
`time_constant_s`。実車の調整順（トリム → 幾何 → PID）とプロファイルの編集順を一致
させる。

## 6. SO-101 の適用候補

### 6.1 ドライブ特性（Unity 側）

design.md §6 の同定対象（stiffness/damping/jointFriction/遅れ）がそのまま候補。
関節ごとに `drive` 節を持つ。

```yaml
/**:
  ros__parameters:
    profile:
      robot: so101
      unit: unit-01
      schema_version: 1
    joints:
      shoulder_pan:
        drive:
          stiffness: 10000.0
          damping: 400.0        # 現在の正は SO101DriveConfig.asset（クラス既定 100 と異なる関節がある。§2.3）
          force_limit_nm: 10.0
          joint_friction: 0.05
          angular_damping: 0.05
          sign: 1
      # shoulder_lift, elbow_flex, wrist_flex, wrist_roll, gripper も同形
    servo:
      # sts3215.py のコード内定数をパラメータ化する場合の置き場所（候補）
      goal_speed: 1000
      goal_acc: 50
```

### 6.2 関節範囲

関節範囲の正は URDF と較正 YAML（§6.3）。プロファイルには複製しない。Unity 側の
定数配列（`SO101JointMath`）は URDF から生成・照合する対象として移行計画で扱う。

### 6.3 較正 YAML との関係

較正 YAML（offset_ticks / direction / min・max）は既に個体ファイルとして機能して
おり、design.md §3 も位置 limit の正を較正 YAML と定めている。したがって：

- 較正 YAML は**置き換えない**。ticks 換算に属する量（offset、direction、4096
  カウント/周）は較正 YAML 側に残す。
- `calibration_file` はプロファイルの schema キーには**含めない**（段階3の実装
  で確定）。理由は、node の既存の運用パラメータ `calibration_file` と同名で
  衝突することと、パスは機械ごとに異なり sim／実機の解決値ダンプの一致対象に
  ならないこと。較正ファイルの指定は従来どおり node の `calibration_file`
  パラメータで行う。
- プロファイルが持つのは rad 単位の物理量と特性（drive、servo 指令特性）で、較正
  YAML と単位の領域を分ける（ticks 系は較正、rad/SI 系はプロファイル）。
- 将来 1 ファイルへ統合するかは未決事項（§9）。当面は 2 ファイルを対にして
  管理する。対の担保は ROS ノードの起動ログで行う：起動時に解決済み
  プロファイルの識別情報（unit とハッシュ）と、実際に使う `calibration_file`
  を同じ行に記録し、どの個体プロファイルとどの較正ファイルの組み合わせで
  動いたかを後から照合できるようにする（§7.1）。

## 7. 読み込み経路と優先順位

### 7.1 ROS 側

- launch が型式既定ファイルと個体プロファイルを `parameters=[...]` の順でノードへ
  渡す（ROS 2 の標準的な重ね方）。ノードは現行どおりパラメータを宣言して読む。
- 既存の `calibration_file` パラメータの仕組みはそのまま使う。プロファイルの
  schema には較正ファイルへの参照を含めず、対の記録は起動ログで担保する
  （§6.3）。
- 起動ログには解決済みの有効値とプロファイルの識別情報（`robot` / `unit` /
  `resolved_hash`）を残す。`resolved_hash` は層解決後の有効値のダンプを入力として
  算出する（§7.4）。評価メタ情報（design.md §5 の `meta.json`）には
  [recording_spec.md](recording_spec.md) §3 に従い `profile: {unit, resolved_hash}` を
  残し、sim と実機の記録を照合できるようにする。

### 7.2 Unity 側

- プロファイルローダ（新規部品）を置く。責務は次の 4 つに限る：
  1. ファイルの読み込みと §4 の構造・単位・範囲の検証（検証は既存の
     `TryValidate` / `Require*` の流儀に合わせ、新しい基準は作らない）。
  2. 層の解決（§3.1）と有効値の確定。
  3. 対象コンポーネントへの適用：`DiffDriveWheel` の motor* 項目、
     `DiffDriveVehicleDimensions`、`DiffDriveLidarPublisher` の各項目、
     `DiffDriveCameraPublisher` と `DiffDriveSonarPublisher` の各項目、sonar の取り付け条件
     （対応先は §5）、
     `VirtualPicoWheelModel` の引数、`SO101DriveConfig` の関節ごと drive 値。
  4. 解決済みプロファイルの記録（`robot` / `unit` / `resolved_hash` をログに出す）。
- パスの指定は既存の流儀に合わせる：プレーヤーはコマンドライン引数
  （`DiffDrivePlayerConfig` の `-rosIP` 等と同じ形で `-profile <path>`）、Editor では
  対象コンポーネントのシリアライズ項目でファイルを指定する。
- 適用のタイミングは Play の物理開始前（コンポーネントの初期化順で保証する）。

DiffDrive と SO-101 の Unity ローダは、型式既定と個体プロファイルを次のように扱う。

| 状況 | 個体プロファイル | 型式既定ファイル |
|---|---|---|
| 未指定 | 個体パスが空なら型式既定のみで解決する | 個体パスの指定にかかわらず型式既定ファイルを読み込む |
| 読み込み対象ファイルの欠落 | 指定されたファイルが無ければエラーを出して止める | 警告を出してコード既定値で続行する。型式既定はコード既定値と同値に保つため、従来動作と一致する |
| 解析失敗 | 読み取り不能、`ros__parameters` の欠落、同一性（`robot` / `schema_version`）の不一致、範囲検証の不合格はいずれもエラーを出して止める | 個体プロファイルと同じ |
| キー欠落 | `profile.robot` / `profile.unit` / `profile.schema_version` は必須で、欠ければエラーを出して止める。他のキーは下の層で補う | 同じ 3 キーが必須で、欠ければエラーを出して止める。他のキーはコード既定値で補う |

未知キーはどちらの層でも警告して無視する。

ROS 側の `profile.py` では、解決に渡されたファイルが欠落または不正なら例外
（`ProfileError` 等）で失敗する。`resolve` に層を渡さない（`None`）場合のみ、
その層を省いて下の層で解決する。ただし launch 経由の扱い
（`diffdrive.launch.py`／`so101.launch.py` がパスを Node へ渡す経路）については、
監査で原則との食い違いが見つかっており、別途対応中である。

### 7.3 優先順位のまとめ

コード既定値 ＜ 型式既定ファイル ＜ 個体プロファイル ＜ 実行時上書き。
sim と実機で同じ順序・同じ解決規則を使う。実行時上書きで物理量を変えた場合は、
解決済みプロファイルとして記録に残す（§7.1）。

### 7.4 解決済みプロファイルのハッシュ（resolved_hash）

層解決後の有効値のダンプを UTF-8 で
エンコードし、SHA-256 でハッシュ化する。評価メタ情報には
`profile: {unit, resolved_hash}` を残す（§7.1）。プロファイルを使わない記録では
`profile` は `null` とする。

- **リポジトリ側（DiffDrive / SO-101）**。Unity の `CanonicalDump` / `ComputeHash`
  と ROS 側 `profile.py` の `canonical_dump` / `profile_hash` は同じ方式を使う。
  `key=value` の行を schema のキー定義順に並べ、改行（`\n`）で連結する
  （末尾改行なし）。文字列はそのまま、整数は小数点なし、それ以外の数値は最短の
  往復可能な 10 進表記とする（Unity 側の float の `R` 表記と Python の `repr`）。
  `resolved_hash` は SHA-256 の先頭 12 桁（16 進小文字）。
  ゴールデン値は DiffDrive が既定 `675aeae4b209`、個体フィクスチャ `26ccc649abae`、
  SO-101 が既定 `def19c8f6c18`、個体フィクスチャ `2b870cdf903d`（2026-12-07 の shoulder_lift stiffness 40000 の型式既定への採用により、既定 `0d42d01abdc1`、個体フィクスチャ `97438a1ee15b` から更新）。
  quadruped は ROS 側（quadruped_hardware/profile.py）で先に固定し、既定 `810806b20293`、
  個体フィクスチャ `55c5a02c75e0`。Unity 側ローダは未実装で、実装時は同じゴールデンに合わせる。
  humanoid は ROS 側（humanoid_hardware/profile.py）で先に固定し、既定 `fa9464a29f56`、
  個体フィクスチャ `601c33ea1d0a`。Unity 側ローダは未実装で、実装時は同じゴールデンに合わせる。
  DiffDrive の値は 導入時点では既定 `c7a535da8fa1`、個体フィクスチャ
  `6abe6e922eb6` で、その後の実測是正等により現行値へ更新された。

## 8. 検証方法

新しい合格基準は作らない。検証は「同じ入力からは同じ有効値が解決される」ことと
「既定では従来動作が変わらない」ことに限る。

- **schema 検証**：必須節（profile）の有無、キーの型、単位接尾辞、値の有限性と
  符号（既存の検証流儀を再利用）。未知キーは警告。
- **解決の一致（往復テストの基礎）**：同じプロファイル群を ROS 側と Unity 側で
  読ませ、解決済み有効値のダンプ同士を比較する試験を用意する（ダンプ形式と
  ゴールデンハッシュは §7.4）。物理挙動の一致は
  既存の評価（design.md §5、requirements.md の受け入れ項目）で測るもので、本書の
  範囲では扱わない。
- **既定の不変性**：プロファイル未指定・型式既定のみの場合に、既存の検証
  （conformance、Unity 側テスト）が従来どおり通ること。モーターモデルについては
  理想既定で従来動作と一致することが実装側の前提になっている。

- **参照実装とのドリフト検査（quadruped）**：プロファイルの幾何値（脚長・
  股配置・中立股高・elbow_sign）は mini-quadruped 側の C++ 参照実装にも
  同じ値があるため、`tools/sim2real/check_quadruped_drift.py` で両者を
  突き合わせ、ずれを検出する。どちらの値を正とするかは決めず、両側の値を
  並べて表示する（mini-quadruped 側の `check_params.py` と同じ流儀）。
  mini-quadruped のチェックアウトが隣にある環境で実行する。

## 9. 段階的な移行計画

各段階とも「既定では従来動作と一致」を守り、段階ごとに独立して取り込める形にする。

1. **段階 0（本書）**：schema の確定と型式既定ファイルの作成。値は現在の正（実測値・
   アセット値）を写し、食い違いのある項目（DiffDrive の wheel_radius/track 仮値、
   SO-101 の damping）は正側に寄せて記録する。コードは変えない。
2. **段階 1**：DiffDrive の Unity ローダとモーターモデル適用（最初の適用例）。
   マージ済みのモーターモデルのシリアライズ項目を、
   ローダ経由の適用に置き換える。幾何（wheel_diameter / wheel_separation）も
   同時にローダ対象にする。
3. **段階 2**：DiffDrive の ROS 側（DiffDriveNode、仮想 Pico）をプロファイルから
   読むようにし、仮値の既定を型式既定へ移す。diff-drive-robot 側との個体プロ
   ファイルの同期方法を決める。
4. **段階 3**：SO-101。較正 YAML との対管理を始め、Unity の drive 特性をローダ
   適用にする。`goal_speed` / `goal_acc` のパラメータ化をあわせて判断する。
5. **段階 4 以降**：UE5 パイロット等、新しい sim が同じプロファイルを読む側として
   加わる（本書の schema をそのまま使う）。

## 10. 未決事項

- 個体プロファイルの置き場所の最終決定（本書はリポジトリ直下 `profiles/` を提案。
  ROS パッケージの config 配下に置く案との比較は未実施）。
- DiffDrive 実機側（diff-drive-robot リポジトリ）への個体プロファイルの同期方法
  （コピー、submodule、生成のいずれにするか）。
- SO-101 の較正 YAML とプロファイルを将来 1 ファイルに統合するか、対管理を続けるか。
- `schema_version` の上げ方（キー追加時の互換規則の詳細）。
- sim/mock でプロファイル読み込みに失敗したときの扱い。ローダ経路については
  段階 1・3 の実装で決定済み（§7.2）。
