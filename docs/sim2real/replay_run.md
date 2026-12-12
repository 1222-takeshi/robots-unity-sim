# 記録した指令の sim への再生

[記録仕様 v1](recording_spec.md) に従って取った run の指令入力だけを Unity シミュレータへ再生し、シミュレータが新たに生んだ出力を別の run として記録する。合否は判定しない。対象は DiffDrive（`robot` = `diffdrive`）だけで、ほかの robot は断る。

## 前提

- sim（Unity プレイヤー、ROS-TCP-Endpoint、`ddr_bringup` の `sim.launch.py`）が動いている。
- ROS 2（`ros2 bag record` / `play`、MCAP）を使える環境で実行する。
- 元の run ディレクトリに `meta.json` と bag がある。`scenario.yaml` は任意。
- `/cmd_vel` をほかに出すノード（シナリオ実行、teleop など）は止めておく。

## 使い方

```sh
python3 tools/sim2real/replay_run.py <source_run_dir> [--out-dir <dir>] [--topics <topic>...] \
    [--qos-override <file>] [--ready-timeout 60] [--settle-s 3] [--camera]
```

| 引数 | 内容 |
| --- | --- |
| `source_run_dir` | 元の run ディレクトリ |
| `--out-dir` | 新しい run の置き場の親。省略時は `source_run_dir` の親 |
| `--topics` | bag から再生する入力トピック。省略時は `/cmd_vel` |
| `--qos-override` | 記録と再生の両方に `--qos-profile-overrides-path` で渡すファイル |
| `--ready-timeout` | sim の準備完了を待つ時間 [s]（壁時計） |
| `--settle-s` | 再生終了後に記録を続ける時間 [s]（シミュ時刻） |
| `--camera` | カメラと真値も `bag_camera/` に分けて記録し、`meta.json` に `camera` を書く |

終了コードは 0 が記録できた、1 が記録できなかった（理由は標準エラー）。引数の書式の誤りは 2。

## 振る舞い

- **再生するのは指令だけ**。bag の `/odom` などの出力は流さず、出力は sim が新たに生む。`/clock` は `--topics` に指定しても断る。
- **`--clock` は付けない**。時刻源は動いている Unity の `/clock` で、player が `/clock` を出すと時刻源が 2 つになる。player は `--rate 1.0` で進むので、sim が実時間より遅い／速い場合、sim 時刻で見た指令の間隔は元の記録とずれる。
- **拒否**。robot が diffdrive でない、要求トピックが bag にない、出力先が既にある・元の run の中にある場合は、何も始めずに終了コード 1。
- **run は不変**。元の run は読むだけで、既存の run には上書きも追記もしない。
- 順序は、記録の開始 → 記録側の購読の確認 → sim の準備完了（`/clock` が進む、`/odom` が来る、`/cmd_vel` の購読が 2 以上）→ `/eval/event` に `replay_start` → 再生（`--start-paused` で起動し、publisher を確認して再開）→ `--settle-s` → `replay_end` → 記録の停止。
- `ros2 bag record` は publisher の無いトピックを購読しないため、このツールは入力トピックの publisher を記録の開始前に作り（何も出さない）、再生の開始前に破棄する。
- 記録側の購読の確認は購読数で見るので、記録側以外の購読（sim 側のノード、このツール自身の `/clock`・`/odom`）も数に入る。記録の欠けは品質チェックで確かめる。
- 途中で失敗した場合は `meta.json` を書かない。run ディレクトリ（`bag/`、`bag_record.log`。`--camera` 指定時は `bag_camera/`、`bag_camera_record.log` も）は残る。`meta.json` のない run は入力に使わない。
- **`--camera` を指定すると**、2 つ目のレコーダで記録仕様 §4.6 の 3 トピック（`/camera/image_raw`、`/camera/camera_info`、`/sim/truth`）を `bag_camera/` に分けて記録する。`--qos-override` は両方のレコーダに渡す。両方の購読がそろってから再生を始め、どちらかが途中で終了したら失敗にする。記録後に 3 トピックのいずれかが 0 件の場合も失敗にする（meta の camera が指すトピックが bag に無い、という食い違いを残さないため）。
- **元の run の `camera` は引き継がない**（その run の bag に何を記録したかの記述のため）。`--camera` を指定した場合だけ、`meta.json` の `camera` に DiffDrive の sim の値を書く。

## 出力

`<親>/<run_id>/` に次を作る。`run_id` は開始時刻（UTC、`YYYYMMDDTHHMMSSZ`）＋シナリオ名の小文字。

| ファイル | 内容 |
| --- | --- |
| `bag/` | MCAP 一式。記録仕様 §4.1 と §4.3 のトピック |
| `bag_record.log` | `ros2 bag record` のログ |
| `bag_camera/` | `--camera` 指定時のみ。MCAP 一式。記録仕様 §4.6 のトピック |
| `bag_camera_record.log` | `--camera` 指定時のみ。`bag_camera/` を記録した `ros2 bag record` のログ |
| `scenario.yaml` | 元の本文に `replay` 節（`source_run_id`、`input_topics`、`tool`）を足したもの |
| `meta.json` | 記録仕様 §3 の項目と `source_run`（`--camera` 指定時は `camera` も） |

`meta.json` の `mode` は `replay`、`clock_source` は `sim`（Unity の `/clock`）。`seed`、`profile`、`hashes` は元の値を引き継ぎ、`hashes.scenario` だけ新しい `scenario.yaml` の SHA-256 にする。引き継いだ値は、再生に使った sim の構成を調べ直したものではない。`git` はこのツールがあるリポジトリの状態。`source_run` は `{"run_id": 元の run_id, "bag_sha256": 元の bag のハッシュ}`。

成功すると、新しい run のパスと記録した bag のトピック別件数を 1 行で出す。

## 検証の一周

1. **記録**: sim を動かし、記録仕様 §5 の手順で元の run（bag、`meta.json`、`scenario.yaml`）を取る。
2. **再生**: sim を元の記録の開始時と同じ初期状態にしてから、`replay_run.py <元の run>` を実行する。
3. **品質チェック**: 新しい run を記録仕様 §6 の基準で確かめる（周期トピックの gap・stamp・件数、`/tf_static` と `/eval/event` の存在、`meta.json` の項目）。指令の件数は元の bag の件数と見比べる。
4. **照合**: [compare_runs.py](compare_runs.md) で元の run と新しい run を比べる。

```sh
python3 tools/sim2real/compare_runs.py <元の run> <新しい run>
```

照合の値は記録であり、合否基準ではない。`compare_runs.py` は各 run の先頭の `/odom` を時刻 0 にするため、記録開始から指令が流れ始めるまでの長さが 2 つの run で違うと、その時間差もずれに含まれる。
