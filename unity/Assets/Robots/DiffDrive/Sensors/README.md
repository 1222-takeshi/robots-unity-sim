# DiffDrive LiDAR

`DiffDriveLidarPublisher` は、付けた GameObject の位置と向きから Unity の Raycast で周囲を測り、
`/scan`（`sensor_msgs/LaserScan`）を ROS-TCP-Connector 経由で出す。

## 置き方

- コンポーネントを付けた GameObject の位置が計測原点になる。URDF の `laser_frame` は
  `base_link` から `xyz="0.05 0 0.05"`、`rpy="0 0 0"` にあるので、シーン側でも同じ相対配置にする。
- GameObject のローカル軸は **+Z 前方 / +Y 上 / -X 左** とする。
- このコンポーネントは TF を出さない。`base_link -> laser_frame` は URDF /
  `robot_state_publisher` など既存の経路で出す。
- 自機のコライダーが近い壁として当たらないよう、`obstacleMask` で環境側のレイヤーだけを選ぶか、
  `ignoredRoot` に自機のルート、`ignoredColliders` に個別のコライダーを指定する。

## 既定のスキャン仕様

| 項目 | 値 | 根拠 |
|---|---:|---|
| topic | `/scan` | `ddr_navigation` の SLAM / Nav2 設定 |
| frame_id | `laser_frame` | diff-drive-robot の URDF と YDLIDAR X4 設定 |
| angle_min | -π rad | YDLIDAR X4 設定の -180° |
| angle_increment | 2π / 360 rad（1°） | シミュレータ側の設定。実機の角度刻みは ROS 側資料に固定値が無い |
| angle_max | π - angle_increment rad | `LaserScan.angle_max` は最後のビームの角度。継ぎ目を重複させない |
| range_min / range_max | 0.12 m / 8.0 m | `ydlidar_x4_params.yaml`。SLAM の `max_laser_range` も 8.0 m |
| 周期 | 5 Hz | `ydlidar_x4_params.yaml` の `frequency` |
| scan_time | 0.2 s | 周期の逆数 |
| time_increment | 0 s | Unity では全ビームを同じ物理ステップで測るため |
| intensities | 空 | YDLIDAR X4 設定の `intensity: false` |
| 無効値 | 0.0 | 当たらない、近すぎる、遠すぎる、有限でない距離。実機設定 `invalid_range_is_inf: false`（false は 0.0）の意味に合わせる |

角度の向きは ROS の LaserScan の約束に合わせる。前方を 0、左を正とする。
Unity ローカル方向への変換は `DiffDriveLidarMath.UnityLocalDirection` に集め、EditMode テストで確かめる。

## QoS と実接続での確認

Unity 側は `RegisterPublisher<LaserScanMsg>(topic, queue_size: 10, latch: false)` を使う。
ただし ROS-TCP-Endpoint が DDS 側に作る publisher QoS は Unity 側 API だけでは決まらない。
`docs/sim2real/design.md` の公開 QoS は **reliable / volatile / keep_last depth 10** なので、
実接続では次を確認し、違っていたら mode 間の公開グラフ差として扱う。

- `ros2 topic info -v /scan` で publisher 側の reliability / durability / history / depth を見る
- `ros2 topic echo /scan --once` で frame、角度、距離配列の長さが表と一致するか見る
- `ros2 topic hz /scan` で約 5 Hz か見る
- SLAM Toolbox と Nav2 の購読が実際にマッチするか見る。特に購読側が SensorDataQoS
  （best effort）を要求する場合、reliable publisher との互換はあるが、逆の組合せは接続しない
- 前方・左方・後方に既知の距離の壁を置き、符号が ROS の向きと一致するか見る
- URDF の TF で `base_link -> laser_frame` を引けるか見る

実機 YDLIDAR ドライバは `SensorDataQoS` で公開している一方、sim2real の公開契約は
reliable / volatile / depth 10 としている。この差は既存資料間の差で、ここでは公開契約を採用した。
実接続の採取結果で差が確認されたら、許可リストに入れるかどうかの判断が別途必要になる。

## スキャンの可視化（デバッグレイ）

測定したレイは `Debug.DrawRay` で描く。Scene ビューと、Gizmos を有効にした Game ビューで見える
（スタンドアロンのプレーヤーでは描かれない。エディタでの確認用）。

- 既定は表示オフ（従来どおり）。Inspector の `drawDebugRays` が初期値になる。
- 実行中は `/sim/scan_viz`（`std_msgs/Bool`）でも切り替える。true で表示、false で非表示。
  状態の設定なので、同じ値を送り直しても問題ない。
- 切り替えても `/scan` の測定・送信（内容・周期・QoS）は変わらない。

# Pi Camera 相当カメラ

`DiffDriveCameraPublisher` は、付けた GameObject の位置と向きを光学中心とし、同じ
GameObject の Unity Camera で描いた画像を `/camera/image_raw`（`sensor_msgs/Image`）と
`/camera/camera_info`（`sensor_msgs/CameraInfo`）で ROS-TCP-Connector 経由で出す。
後段の RTAB-Map 導入がそのまま受けられるよう、
画像と CameraInfo は同じ stamp で対にして出す。

## 置き方

- コンポーネントを付けた GameObject の位置が光学中心になる。ローカル軸は LiDAR と同じ
  **+Z 前方 / +Y 上 / -X 左** とする。
- 描画用の Unity Camera が同じ GameObject に必要（`sensorCamera` で明示もできる）。
  シーン生成（`DiffDriveProjectSetup.BuildScene`）では、車体ルートの子に `camera_frame`
  を作り、暫定位置（base_link から前方 0.09 m・上方 0.08 m）に置く。
- このコンポーネントは TF を出さない。`base_link -> camera_frame` は URDF /
  robot_state_publisher など既存の経路で出す。

## 既定のカメラ仕様

| 項目 | 値 | 根拠 |
|---|---:|---|
| image topic | `/camera/image_raw` | ROS のカメラ命名の慣例（RTAB-Map の入力） |
| camera_info topic | `/camera/camera_info` | 同上。画像と同じ名前空間・同じ stamp |
| frame_id | `camera_frame` | シーン側のフレーム名 |
| 解像度 | 640 x 480 | VGA 級。Pi Camera v2 の代表的な低解像度設定 |
| 水平視野角 | 62.2 度 | Pi Camera v2 データシート値 |
| 垂直視野角 | 約 48.7 度 | 水平視野角と縦横比から計算（データシート値 48.8 度とほぼ一致） |
| 周期 | 10 Hz | sim 側の設定。RTAB-Map 側の処理周期に合わせた控えめな値 |
| encoding | `rgb8` | RenderTexture からの読み出し形式 |
| 歪み | なし（d は全て 0、plumb_bob） | 歪みの再現はこのモデルではしない |

- CameraInfo の K・P はピンホールモデルで、主点は画像中心、焦点距離は視野角から計算する
  （`DiffDriveCameraMath`、EditMode テストで確認）。
- Unity の描画結果は下端の行から並ぶため、送信前に上下を反転して ROS の画像の並び
  （上端から）に合わせる。

## ノイズと照明変化の簡易再現

凝った再現は検証側の仕事とし、このモデルでは画素単位の簡易なものだけを用意する。

- `noiseStdDev`：画素値（0～255）に対するガウスノイズの標準偏差。0 で無効。
  フレーム番号と `noiseSeed` から決まる決定的な乱数を使うので、同じ進み方では同じ
  ノイズになり、再現性がある。
- `brightnessGain`：全画素への倍率。1 が等倍。照明変化の代わりにまずこれで試す。
  シーン自体の照明を変える場合は、部屋のライト強度を変える方法も併用できる。

## QoS と実接続での確認

LiDAR と同じく、Unity 側は `RegisterPublisher<ImageMsg>(topic, queue_size: 10, latch: false)`
を使う。実接続では次を確認する。

- `ros2 topic hz /camera/image_raw` で約 10 Hz か見る
- `ros2 topic echo /camera/camera_info --once` で幅・高さ・K が表と一致するか見る
- 画像の上下・左右が実機カメラの向きと一致するか見る（壁の模様などで確認）
- RTAB-Map が画像と CameraInfo の対を受けられるか見る

# 超音波センサー

`DiffDriveSonarPublisher` は、付けた GameObject の位置を計測原点、向きをセンサーの正面とし、
測距を `sensor_msgs/Range` で ROS-TCP-Connector 経由で出す。1 コンポーネントが 1 本の
センサーに対応し、前方複数本はコンポーネントを複数置いて topic と frame_id を分ける。
後段では、緊急停止と接触判定（閾値 0.05 m）の入力として使う。

## 置き方

- ローカル軸は LiDAR と同じ **+Z 前方 / +Y 上 / -X 左** とする。
- シーン生成（`DiffDriveProjectSetup.BuildScene`）では、車体ルートの子に前方 3 本を
  配置する：中央 `sonar_front_link`（`/sonar/front`）、左 `sonar_front_left_link`
  （`/sonar/front_left`、横 -0.05 m・振り角 -30 度）、右 `sonar_front_right_link`
  （`/sonar/front_right`、横 +0.05 m・振り角 +30 度）。いずれも前方 0.10 m・
  上方 0.10 m・上向き 7 度。
- 高さと傾きは、床面反射に負けずに壁（0.8〜2 m 級）を測るための幾何設計で決めた。
  旧配置（上方 0.02 m・水平、床面からの高さ約 0.054 m）ではコーン下端が約 0.42 m
  先の床面に当たり続け、壁の測距が残らなかった（Sim Cam 地図化検証の切り分け）。
  設計配置では床面からの高さが約 0.134 m になり、上向き 7 度によりコーン下端が
  床面と交わる距離は約 15 m（測距上限 4.0 m の外側）になるため、床反射は測距
  として返らない。設計の根拠と許容差は diff-drive-robot の
  `docs/sim-cam-sonar-mounting.md` にある。
- 自機のコライダーを数えないよう、`ignoredRoot` に車体ルートが設定される。
- このコンポーネントは TF を出さない。フレームは URDF / robot_state_publisher など
  既存の経路で出す。

## 測距の仕方（コーン近似）

- ビームを点ではなくコーンとして扱う。コーン内に複数レイ（既定 16 本）を sunflower
  配置で散らして（`DiffDriveSonarMath.ConeDirection`）当たりを探し、測距値は
  中心軸のレイの距離を基本とする。軸上に当たりが無い場合に限り、コーン内の最短を
  返す（`DiffDriveSonarMath.SelectRange`）。軸と別方向のレイの距離を測距値にすると、
  後段（占有格子の合成）が軸上の距離として配置する際にヒットが反射面より手前へ
  系統的にずれるため、この選択規則にしている。
  Raycast の使い方は LiDAR 実装と同じ土台（`RaycastNonAlloc`＋無視リスト）。
- 当たらなかった場合の `range` は **+∞**。0.0 にすると「閾値未満＝接触」の判定が
  常時誤動作するため、ROS の Range の慣例どおり +∞ を使う。
- `range_min`（既定 0.02 m）より近い当たりも、実測としてそのまま出す。接触判定の
  閾値 0.05 m は range_min より大きいので、この扱いで判定に使える。

## 既定の超音波仕様

送信には同梱の生成クラスではなく `DiffDriveRangeMsg`（このリポジトリ内の定義）を使う。
現行 ROS 2 の `sensor_msgs/Range` には末尾に `float32 variance` があり、同梱生成クラスは
これを持たないため、シリアライズが 4 バイト短くなり購読側でデシリアライズできない。

| 項目 | 値 | 根拠 |
|---|---:|---|
| topic | `/sonar/front`（左・右は `/sonar/front_left`・`/sonar/front_right`） | 配置ごとの命名 |
| frame_id | `sonar_front_link` など配置先のフレーム名 | シーン側のフレーム名 |
| radiation_type | ULTRASOUND (0) | `sensor_msgs/Range` の定義 |
| range_min / range_max | 0.02 m / 4.0 m | HC-SR04 級モジュールの代表値 |
| field_of_view | 約 0.262 rad（15 度、全角） | HC-SR04 級モジュールの代表値 |
| variance | 0.0001 m^2 | 標準偏差 0.01 m の二乗（HC-SR04 級の実効精度から置いた代表値） |
| レイ本数 | 16 本 | コーン近似の sim 側設定 |
| 周期 | 10 Hz | HC-SR04 級の測定周期（約 60 ms）より控えめな sim 側設定 |

実機キットの超音波モジュールの型番と実測（OQ の確定）が済んだら、既定値を実測に合わせる。

## 実接続での確認

- `ros2 topic echo /sonar/front --once` で frame と range が出るか見る
- 既知の距離に壁を置き、測距が一致するか、壁を外すと +∞ になるか見る
- 3 本それぞれの向き（振り角）が想定どおりか、斜めの壁で確認する
