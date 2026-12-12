# 記録仕様 v1（方向1 M1）

状態: v1（2026-11-28。2026-12-04 に拡張キー `ground_truth` の定義と `robot` への `quadruped` の追加を追記し、同日に `robot` への `humanoid` の追加と §4.5 を追記し、2026-12-05 に拡張キー `camera` の定義と §4.6・§7 の追加を追記し、2026-12-06 に §4.3 へ任意トピック（`/sim/truth`・`/sonar/front`）を追加し、同日に記録形式の役割分担（§1.1）を明記）。本書は要件 [requirements.md](requirements.md) の R-10（記録の品質）が
定める記録について、「何を・どの形式で・どの meta と一緒に残すか」を1か所に固定する
具体仕様である。合否の数値基準は新設しない（判定は R-10 の既存基準が正）。
対象は SO-101・2 輪車両（diffdrive）・倒立二輪（pendulum）・4 脚（quadruped）・ヒューマノイド（humanoid）の5機種で、sim・mock・real・
replay の全 mode に同じ仕様を使う（mode で記録の形を変えない。R-01 の公開契約と同じ考え方）。

位置づけ: 本書はシミュ基盤拡張の方向1（rosbag／ログからの実機ライク再現）の M1 で定める。
R-08（replay）・R-15（同定）・R-20（実機記録での実施）は、本書に従って取られた記録を入力にする。

## 1. 形式

- bag は **rosbag2 の MCAP** を正とする（R-10 が 2 輪車両・倒立二輪の記録形式として
  mcap を前提にしていることに合わせ、全機種で統一する）。記録時は storage id を
  明示する（例: `ros2 bag record -s mcap`）。
- 記録・再生は QoS override ファイルを使う（design.md §4 の取り決めどおり）。
  override の内容は記録ごとに meta へ残す（§3）。
- 再生の手順は R-08 の2層（固定刻み harness／`ros2 bag play --clock`）に従う。本書は
  再生方法を新しく定めない。

### 1.1 記録形式の役割分担（MCAP と CSV）

- 本仕様における記録の正は、run ディレクトリに残す MCAP 形式の bag（§1）と
  `meta.json`（§3）である。記録の内容が問題になる場合は、この2つに答えを求める。
- CSV 等の表形式ファイルは、記録から派生させた評価入力であり、記録の正ではない。
  評価・集計の入力として CSV を使うことは妨げないが、CSV と bag の内容が食い違う
  場合は bag を正とする。
- bag を取らない記録（SO-101 の CSV のみの記録など、§2 で定める形）は、従来どおり
  その形を当該 run の記録として扱う。本項で既存の記録の扱いは変更しない。
- 2 輪トラック（diff-drive-robot リポジトリ）側の評価入力は CSV＋DB（RUN_DIR の
  結果ファイル群と DB）の文化であり、本仕様の記録とは形式が異なる。両者の接続は
  結果サマリ様式（result_summary_format.md、version 1）を介して行う。変換は各側の
  変換器が行い、元の記録の値の写しに徹する（値の再計算や判定の新設はしない）。
  様式のエントリーと元の記録が食い違う場合は、元の記録を正とする。
- 本項は役割分担の明記であり、R-08・R-10・R-20 の意味は変更しない。

## 2. 置き場と命名

R-10 の置き場と一致させる。

| 機種 | 置き場 | 中身 |
|---|---|---|
| SO-101 | `so101_eval` の run ディレクトリ（既存のまま） | 既存の steps.csv／samples.csv／run.json に `meta.json` を足す。bag を取る場合は同じディレクトリの `bag/` に MCAP 一式 |
| 2 輪車両・倒立二輪・4 脚・ヒューマノイド | `eval/<run_id>/` | bag（MCAP 一式）、`meta.json`、`scenario.yaml` |

注記（カメラ）: 画像を記録する run は、任意で `bag_camera/`（MCAP 一式）を持てる（§3 の `camera`、§4.6）。
フレーム台帳（§7）は run ディレクトリの中に書かず、`<親ディレクトリ>/camera_ledger/<run_id>/` に置く派生物とする。

- `run_id` は開始時刻（UTC、ISO 8601 の基本形式 `YYYYMMDDTHHMMSSZ`）＋シナリオ名とする。
- 記録は run ディレクトリ単位で不変に保つ（後からの追記・上書きをしない。R-14 の
  「入力の結果ディレクトリは読むだけ」と同じ前提）。

## 3. meta 項目（meta.json）

R-10 が挙げる項目を実項目として定義する。欠けた項目がある記録は、品質チェックで
「meta 不足」として洗い出す（合否自体は R-10 の基準で判定する）。

| キー | 内容 |
|---|---|
| `robot` | `so101` / `diffdrive` / `pendulum` / `quadruped` / `humanoid` |
| `run_id` | §2 の命名どおり |
| `mode` | `sim` / `mock` / `real` / `replay` |
| `started_at` | 開始時刻（UTC、ISO 8601） |
| `git` | `{ "sha": ..., "dirty": true/false }`（記録を取ったコードの状態） |
| `seed` | シナリオ／DR の seed。使わない場合は null |
| `clock_source` | `sim`（シミュレータの /clock。Unity のシミュレータ時計はこの値）/ `replay`（bag の /clock）/ `wall`（mock・real）。R-05 の記録項目 |
| `hashes` | `{ "urdf": ..., "calibration": ..., "unity_config": ..., "scenario": ..., "container_digest": ... }`。該当しないものは null（SO-101 の calibration は較正 YAML、unity_config は sim のみ） |
| `profile` | 個体プロファイルの `{ "unit": ..., "resolved_hash": ... }`（parameter_profiles.md の解決値ダンプのハッシュ）。プロファイルを使わない記録は null |
| `bag` | `{ "storage_id": "mcap", "path": ... }`。bag を取らない記録（SO-101 の CSV のみ等）は null |
| `qos_override` | 記録に使った QoS override ファイルの hash。使わない場合は null |

拡張キー `source_run` を定義する。再生（`mode` = `replay`）の run では必須とし、
`{ "run_id": 元の run の run_id, "bag_sha256": 元の bag のハッシュ }` を持つ。`bag_sha256` は、
bag ディレクトリ内の全ファイルをファイル名の昇順に並べ、各ファイルの SHA-256（16 進文字列）を
連結した文字列の SHA-256 とする。それ以外の `mode` では付けない。品質チェックの必須キーには
含めない（追加キーは拡張の経路として扱う）。

拡張キー `ground_truth` を定義する。屋内測位基準（indoor-localization-criterion-2026-12-04.md）の
§8・§9 の対応づけに基づき、その run の真値の取り方と真値側の誤差を併記する欄で、
`{ "method": ..., "position_error_m": ..., "yaw_error_deg": ... }` を持つ。
`method` は真値の取り方で、sim は `engine`（エンジンの真値）、実機は基準 §8 の方法から
`apriltag`（(i) AprilTag 固定配置）/ `tape_laser`（(ii) テープ／レーザー実測）/
`external_camera`（(iii) 外部カメラによる追跡）/ `colmap`（(iv) COLMAP 外部姿勢）の
いずれかとする。`position_error_m` と `yaw_error_deg` は真値側の誤差の代表値
（位置 [m]・向き [度]）で、初期実測等で実数を得た場合に書く。得ていない場合は null とする
（`engine` の場合は真値そのものであるため 0 を書く）。sim・実機でキーの形は変えず、
同じ集計で読める形にする（基準 §9）。品質チェックの必須キーには含めない
（追加キーは拡張の経路として扱う）ため、付けない記録もそのまま読める。

屋内測位基準の文書はこのリポジトリに含まれていない。合否判定に使う run の前に、上記の文書を別途入手し、適用する版を確認する。

拡張キー `camera` を定義する。その run の bag に記録した画像のトピック・frame・置き場と、
カメラ個体プロファイルへの参照を持つ欄で、単一オブジェクトとする（`ground_truth` と同じ形）。

```json
"camera": {
  "frame_id": "camera_frame",
  "base_frame": "base_link",
  "image_topic": "/camera/image_raw",
  "info_topic": "/camera/camera_info",
  "bag_path": "bag_camera",
  "truth_pose_topic": "/sim/truth",
  "unit_profile": null
}
```

| キー | 意味 | null |
|---|---|---|
| `frame_id` | 画像の `header.frame_id`。光学フレーム | 不可 |
| `base_frame` | カメラを取り付けた機体の frame。真値姿勢が表す frame | 不可 |
| `image_topic` / `info_topic` | 画像と内部パラメータのトピック（K/D の所在は `info_topic`） | 不可 |
| `bag_path` | 画像を記録した bag の、run ディレクトリからの相対パス。`bag_camera` または本体と同じ `bag`。形式は §1 どおり MCAP | 不可 |
| `truth_pose_topic` | `base_frame` の真値姿勢のトピック | 真値が無い（実機など） |
| `unit_profile` | カメラ個体プロファイルの `{ "model": ..., "unit": ..., "resolved_hash": ... }` | 使っていない（sim の仮想カメラは null） |

- キー `camera` が無い場合と `null` の場合は同じ意味で、「カメラの情報を持たない run」とする。
- `camera` を付けるのは、その run の bag に画像を記録した場合だけとする。
- `truth_pose_topic` を書く場合、そのトピックはその run の bag（`bag_path` か本体）に記録されていること。
- `unit_profile` は、カメラ基盤（server_for_esp32cam）の `docs/design/camera_profiles.md`・
  `camera_sessions.md` の形式（C-1 の解決ハッシュ＝正規化ダンプの SHA-256 先頭12桁）に合わせた参照である。
  この repo では解決・検証を行わず、値を素通しする。機体のプロファイルを指す `profile` とは別の欄である。
- sim の仮想カメラには個体プロファイルを作らず、`unit_profile` は null とする。
- 品質チェックの必須キーには含めない（追加キーは拡張の経路として扱う）。

## 4. 記録トピック表

周期は design.md §4 の公称値。品質チェックの「期待件数」「周期」はこの表から決める
（新しい数値は作らない）。`/rosout` と `/parameter_events` は記録対象にしない（R-01）。

### 4.1 共通

| トピック | 型 | 種別 | 備考 |
|---|---|---|---|
| `/tf` | tf2_msgs/msg/TFMessage | 周期 | 関節・odom 由来 |
| `/tf_static` | tf2_msgs/msg/TFMessage | イベント類 | 件数でなく存在を確認（R-10） |
| `/eval/event` | std_msgs/msg/String | イベント類 | シナリオの節目（ステップ切替等）。件数でなく存在を確認（R-10） |
| `/clock` | rosgraph_msgs/msg/Clock | 周期 | sim・replay のみ（R-05。mock・real は壁時計で出さない） |

### 4.2 SO-101（周期 50 Hz）

| トピック | 型 | 種別 |
|---|---|---|
| `/joint_commands` | sensor_msgs/msg/JointState | 周期（指令。シナリオの発生周期） |
| `/joint_states` | sensor_msgs/msg/JointState | 周期 50 Hz |

関節は6関節（shoulder_pan, shoulder_lift, elbow_flex, wrist_flex, wrist_roll, gripper）
の全てが存在すること（R-10）。

### 4.3 2 輪車両（周期 50 Hz、/scan は機器の周期）

| トピック | 型 | 種別 |
|---|---|---|
| `/cmd_vel` | geometry_msgs/msg/Twist | 周期（指令。シナリオの発生周期） |
| `/odom` | nav_msgs/msg/Odometry | 周期 50 Hz |
| `/imu` | sensor_msgs/msg/Imu | 周期 50 Hz |
| `/scan` | sensor_msgs/msg/LaserScan | 周期（機器の周期） |
| `/joint_states` | sensor_msgs/msg/JointState | 周期 50 Hz |
| `/sim/truth` | geometry_msgs/msg/PoseStamped | 任意（周期 20 Hz。sim のみ） |
| `/sonar/front` | sensor_msgs/msg/Range | 任意（周期 10 Hz） |

§4.3 の `/sim/truth` と `/sonar/front` は任意トピックとする。記録しなくても記録の不足には
ならず、§6 の品質チェック（R-10）の必須集合には含めない（期待件数・周期 gap・存在の
確認の対象にしない。公称周期は参考値とする）。付けない記録もそのまま読める形であり、
この点は拡張キー `ground_truth` の前例と同じである。

`/sim/truth` は sim のエンジン真値（frame `map`、平面 x/y/yaw）で、再生 run 同士の
終端位置のばらつきを推定である `/odom` でなく真値で測るため、および compare への
真値照合のために使う。実機にエンジン真値は無いため sim のみのトピックとし、実機の
真値は meta の拡張キー `ground_truth` の方法で持つ既存の形と役割を分ける。§4.6 の
`/sim/truth`（`camera.bag_path` 側、フレーム台帳の姿勢引き用）とは置き場と目的が違う
ため、`--camera` を付けた再生 run では両方の置き場に記録される形になる（品質の判定は
本体 `bag/` に対して行う。§6）。

`/sonar/front` は超音波（緊急停止用）の測距で、停止の振る舞いを記録から再評価するために
使う。現行の sim が出す超音波トピックはこの1本である。

### 4.4 倒立二輪（周期 100 Hz）

| トピック | 型 | 種別 |
|---|---|---|
| `/left_wheel_effort_controller/commands` | std_msgs/msg/Float64MultiArray | 周期（指令） |
| `/right_wheel_effort_controller/commands` | std_msgs/msg/Float64MultiArray | 周期（指令） |
| `/imu` | sensor_msgs/msg/Imu | 周期 100 Hz |
| `/joint_states` | sensor_msgs/msg/JointState | 周期 100 Hz |

### 4.5 ヒューマノイド（周期 50 Hz）

土台設計 §6.2・補足 §3・§6 に基づく記録項目。周期は土台設計 §4.2 の 50 Hz 初期案にそろえる。

| トピック | 型 | 種別 |
|---|---|---|
| `/cmd_vel` | geometry_msgs/msg/Twist | 周期（指令。シナリオの発生周期） |
| `/joint_commands` | sensor_msgs/msg/JointState | 周期（指令。シナリオの発生周期） |
| `/joint_states` | sensor_msgs/msg/JointState | 周期 50 Hz |
| `/imu` | sensor_msgs/msg/Imu | 周期 50 Hz |
| `/balance/com` | geometry_msgs/msg/PointStamped | 周期 50 Hz |
| `/balance/support_margin` | std_msgs/msg/Float64 | 周期 50 Hz |

関節は28関節（両脚12・腰2・両腕12・頭2）の全てが存在すること（R-10）。

バランスの状態量の定義（計算の正は `humanoid_hardware` の `balance.py`）:

- `/balance/com` は重心位置 [m]。H-1 の URDF の inertial から導出するモデル由来の量で、`frame_id` は `base_link`、座標は base_link フレームで表す。
- 支持多角形は、両足裏ポリゴン（`*_foot_link` の collision box の底面矩形。H-1 で置き場を定めた足裏の面）の隅点すべての凸包とする。支持多角形そのものは重心と `/tf`（足裏の位置）から再構成できる中間量とし、時系列の記録項目は重心位置と支持マージンとする（補足 §6）。
- `/balance/support_margin` は支持マージン [m]（重心投影と支持多角形の符号付き距離。内側で正）。mini-quadruped の `stability_check`（支持領域と重心投影の距離）の考え方を点支持から面支持へ拡張した参考指標であり、合否の物差しにはしない（土台設計 §4.5）。

転倒はイベントとして、共通の `/eval/event`（§4.1）に `fall` として残す（時刻はメッセージの stamp が持ち、エピソードをまたぐ記録では reset の取引の episode_id と対応づけられる形とする）。転倒の検出方法・閾値と検出時の実機挙動は設計上の判断事項のため、本書は記録の枠組みだけを定める（補足 §3・§8）。

### 4.6 任意：カメラ（diffdrive）

本節のトピックは §6 の期待件数・周期の対象外とする。

| トピック | 型 | 公称周期 | 置き場 |
|---|---|---|---|
| `/camera/image_raw` | sensor_msgs/msg/Image | 10 Hz（sim 設定値） | `camera.bag_path` |
| `/camera/camera_info` | sensor_msgs/msg/CameraInfo | 画像と同じ | `camera.bag_path` |
| `/sim/truth` | geometry_msgs/msg/PoseStamped | 20 Hz（sim 設定値） | `camera.bag_path`（sim のみ） |

- 記録は任意である。品質チェックの対象外で、期待件数・gap の判定に使わない。公称周期は参考値とする。
- sim・replay の diffdrive では、`bag_camera/` に分けて記録するのを標準とする。本体 `bag/` の中身を
  カメラを記録しない場合と同じに保ち、画像の取りこぼしや破損を本体の判定に混ぜないためである。
  `/tf`・`/tf_static`・`/clock` は本体 `bag/` に置く（`bag_camera/` には置かない）。
- 対象機種は diffdrive のみとする（`camera` キー（§3）の形は機種によらず使える）。SO-101 ほかは対象外とする。

## 5. 記録の手順（要点）

1. 記録を開始してからシナリオを実行し、シナリオ終了後に記録を止める（開始・終了の
   境目で指令・状態が欠ける形にしない）。
2. 記録側の取りこぼし（rosbag2 の drop 報告等）があれば、その run は記録側の失敗として
   扱う材料になる（R-10: 記録側の失敗は INVALID、対象の停止による欠落は FAIL）。
3. 実機（real）の記録では、開始前に R-19 の前提（ホスト・電源・独立した停止手段）を
   満たしていることを確認する。本書は実機の手順自体は定めない（real_hardware.md が正）。

## 6. 品質チェックとの接続

- 品質の判定は R-10 の bag 側基準をそのまま使う: 周期トピックは全期間で最大 gap
  ≤ max(3×周期, 100 ms)・重複 stamp 0・stamp 単調・全関節が存在・期待件数の 90% 以上。
  イベント類は存在の確認のみ。
- 「周期」と「期待件数」は §4 の公称周期と記録時間から決める。指令トピックの期待件数は
  シナリオ側の発生件数を正とする。
- stamp は各メッセージの header stamp を見る（header を持たない型は bag の記録時刻で見る）。
  ただし `/tf`（TFMessage）は単一の header を持たない代わりに各 transform が header stamp を
  持つため、相異なる transform stamp の系列で見る（2026-11-30 に是正。
  是正前は bag の記録時刻で見ており、レコーダの書き込み停滞を gap として拾っていた。
  基準値と合格線は変更しない。経緯は後続の改訂記録に従う）。
- §4.6 の任意トピックは品質の判定に使わず、判定は本体 `bag/` に対して行う。画像を
  本体 bag に統合している場合も、画像トピックは対象外とする。ただし過去の run の記録の読み方は変えない。

## 7. フレーム台帳

画像の各フレームを、index・時刻（stamp）・カメラ姿勢・画像ハッシュで対応づける派生物である。
run の bag から事後に作る。

### 7.1 置き場

事後の生成物を run ディレクトリの中に書くと §2 の不変に反するため、台帳は run ディレクトリの外に置く。

```
eval/
  <run_id>/                      # 不変。読むだけ
    bag/  bag_camera/  meta.json  scenario.yaml
  camera_ledger/<run_id>/        # 派生物。消しても作り直せる
    camera_ledger.json
    frames/000000.png ...        # フレームを書き出した場合だけ
```

派生物の側には `meta.json` と `compare.json` を置かない（`tools/sim2real/index_runs.py` が run や
比較と誤認しないようにするため）。

### 7.2 形式

`camera_ledger.json` は次の構造とする（数値は形を示す例で、実測値ではない）。

```json
{
  "format": "camera-ledger",
  "version": 1,
  "source": {
    "run_id": "20261205T010000Z_s01",
    "bag_sha256": "<本体 bag/ のハッシュ。§3 source_run と同じ方式>",
    "camera_bag_path": "bag_camera",
    "camera_bag_sha256": "<同じ方式>"
  },
  "tool": {"path": "tools/sim2real/camera_ledger.py", "git": {"sha": "...", "dirty": false}},
  "camera": {
    "frame_id": "camera_frame",
    "image_topic": "/camera/image_raw",
    "width": 640, "height": 480, "encoding": "rgb8",
    "distortion_model": "plumb_bob",
    "d": [0, 0, 0, 0, 0],
    "k": [530.47, 0, 320, 0, 530.47, 240, 0, 0, 1],
    "unit_profile": null
  },
  "pose": {
    "source": "sim_truth_planar",
    "world_frame": "map",
    "child_frame": "camera_frame",
    "base_frame": "base_link",
    "base_to_camera": {"position": [0.09, 0.0, 0.08], "orientation_xyzw": [-0.5, 0.5, -0.5, 0.5]},
    "max_gap_s": 0.1
  },
  "summary": {
    "frames": 600, "frames_without_pose": 0, "frames_without_camera_info": 0,
    "duplicate_stamps_dropped": 0, "duplicate_stamps_conflicting": 0,
    "max_stamp_gap_s": 0.1
  },
  "frames": [
    {
      "index": 0,
      "stamp": {"sec": 12, "nanosec": 500000000},
      "data_sha256": "<Image.data の SHA-256>",
      "file": "frames/000000.png",
      "pose": {"position": [0.09, 0.0, 0.08], "orientation_xyzw": [-0.5, 0.5, -0.5, 0.5]},
      "pose_status": "exact"
    }
  ]
}
```

`frames` の 1 要素の項目は次のとおり。

| キー | 内容 |
|---|---|
| `index` | 0 始まりの連番。stamp の昇順。連番画像のファイル名、動画にする場合の入力フレーム番号と一致させる |
| `stamp` | 画像の header stamp。浮動小数にせず整数の組で持つ |
| `data_sha256` | 生の画素のハッシュ。書き出し画像や生成入力との同一性の確認に使う |
| `file` | 書き出した場合の相対パス。書き出さなければ null |
| `pose` | `world_frame` から見た `camera_frame`（光学フレーム）の姿勢。単位は m とクォータニオン。取れなければ null |
| `pose_status` | `exact`（同じ stamp の標本）／`interpolated`（補間）／取れない理由の `no_static_transform`・`no_pose_topic`・`out_of_range`（前後の標本が無い、または間隔が `max_gap_s` 超） |

### 7.3 姿勢の出所と限界

姿勢の出所と座標系は台帳全体で 1 つとし、`pose` に置く（フレームごとに混ぜない）。

| `source` | 中身 | `world_frame` | 性質と限界 |
|---|---|---|---|
| `sim_truth_planar` | `/sim/truth` と `/tf_static` の `base_frame -> camera_frame` の合成 | `map`（sim の部屋中心） | 車体の x, y, yaw は真値。取り付けは URDF の設計値。z は base_link の高さが 0（床ではない）。roll・pitch を含まない |
| `tf` | `/tf` と `/tf_static` の連鎖 | 既定 `odom` | 推定値であり、ドリフトする |

同じ `map` という名前でも、sim 真値の `map` と推定系（AMCL・RTAB-Map）が TF に出す `map` は
別物なので、必ず `source` と組で読む。

### 7.4 欠損の扱い

- 姿勢が取れない場合もフレームは落とさない。`pose: null` と理由（`pose_status`）を残し、
  index と stamp の対応を保つ。
- 別の出所への自動の切り替えと、外挿はしない。

### 7.5 含まないもの

物体配置は本記録仕様では固定していない。台帳には含まない。
