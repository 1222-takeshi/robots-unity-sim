# 結果サマリ変換器

基盤側の評価記録から、結果サマリ様式（[`result_summary_format.md`](result_summary_format.md)、様式 version 1）のサマリ JSON を生成する。判定は行わず、既存の記録の写しを様式へ対応づけるだけである。1-P1a の正式ツール化であり、PoC で使った試作スクリプト（保守されていない）の置き換えである。

## 使い方

```sh
python3 tools/sim2real/make_result_summary.py <root> [<root> ...] [--out <出力ファイル>]
```

`--out` を省略すると標準出力へ書く。出力は `index_runs.py` の索引（run の台帳）と並べて扱える形であり、両者は `run_id` でつながる。

## 入力と対応づけ

`root` 以下を走査し、次の記録を対象とする。

| 対象 | 検出 | 生成するエントリー |
|---|---|---|
| 比較記録 | `compare.json` のあるディレクトリ | kind `replay_compare`。エントリーの run は照合の組の `run_b` 側 |
| 測位集計の結果 | eval_localization の `result.json`（`criterion.document` と `main_pass` を持ち、`unit` がオブジェクトである JSON） | kind `localization` |

- run の同定（`run_id`、`robot`、`mode`、`started_at`、被検証対象の版、個体プロファイル）は `index_runs.py` が meta.json から抽出済みの形を使い、シナリオ名は run ディレクトリの `scenario.yaml` から取る。`repo` は記録の出所として `robots-unity-sim` を補う。
- 対応づけは様式 §3 に従う。`replay_compare` は判定を持たないため `unjudged` とし、`stamp_axis.comparable` が偽の場合のみ `invalid` とする。`stamp_axis` を持たない過去の compare.json は `comparable` を不明（null）のまま運ぶ。`localization` は `main_pass` を status とし、`scope: "main"` を付け、全体の合否が保留であることは元の `overall_status` の写しを `verdict.reasons` に保持する。基準への参照（`criterion_ref`）は元の結果 JSON の `criterion` の写しである。
- `localization` の結果と run の対応づけは、結果ファイルが run ディレクトリの中にある場合はその run、そうでなければ判定単位の名前（`unit.label`）が `run_id` と一致する run とする。対応づけられない結果は警告を出して対象から外す。
- 終了コードは、元の記録に `exit_code` が記録されている場合のみ写す（現行の compare.json と result.json には記録されないため、通常は null）。

対象外：kind `recording_quality` の具体化（R-10 の品質記録の実例が得られた時点で様式の版管理の手続きにより別途扱う）、2輪側の結果ファイルを対象とする変換（diff-drive-robot 側の担当）。

## 出力

`format: result-summary`、`version: 1`、`status: confirmed` の JSON。エントリーは（run_id、kind、原典のパス）で整列し決定的に並ぶ。ヘッダの `generated_at` のみ生成時刻で変わる。

## 確認

- 単体テスト `tools/sim2real/test_make_result_summary.py`（ROS 不要）で、1-P1a PoC が基盤側の実記録（`20261128T060453Z_s01` 系）から生成したエントリー（叩き台文書の付録B）との golden 突き合わせ、`stamp_axis.comparable` の真偽による `invalid`／`unjudged` の切り分け、localization の対応づけ（内包・unit 名一致・対応づけ不能の除外）と status の写し、CLI の出力を確認する。tools/sim2real の他のテストと同じく CI の収集範囲外のため、手元で実行する。
