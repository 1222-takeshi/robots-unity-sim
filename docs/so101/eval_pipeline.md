# SO101 評価パイプライン

1. 人が評価条件、タスク集、合格基準を事前登録し、登録ファイルと必要に応じてフロア定義を確定する。
2. 人が学習の実施を承認し、学習を起動する。計画を `check` で確認し、人が評価の実施を承認してから `run` する。
3. パイプラインは学習の完了を確認し、再現性比較、正式評価、安全確認、対照・中間・英語参考の記録、失敗分析の下書き生成を行う。
4. 人が正式評価の合否と分析を読み取り、次ラウンドで変える点を選ぶ。前ラウンド差分や次ラウンドの骨子が必要な場合は `failure_analysis` CLI で生成する。

## 計画 JSON

| 項目 | 指定する値 |
|---|---|
| `schema_version`, `round_id`, `output_dir` | スキーマは `2`（版 1 は下記 3 条件を持たないため受け付けない。既定値は補わない）。ラウンド名と出力先を指定 |
| `runtime` | 評価用の `python`、パッケージを含む `src_dir`、環境変数 `env` |
| `training`, `checkpoints` | 学習の `run_dir` と `expected_steps`。最終番号 `final` と中間番号の配列 `intermediate` は文字列で指定 |
| `registry`, `dataset` | タスク台帳のパス、データセットの `root` と `repo_id` |
| `formal_registration`, `floor_criteria` | 事前登録ファイルと任意のフロア定義の `path`、`sha256`。相対パスは `output_dir` 基準 |
| `conditions` | `action_mode`、`language`、`template`、`seed`、`close_gate_radius`（無効なら `null`）、`gate_discard_chunk`（真偽値。真なら半径必須）、`image_size`（正の整数）、`device`。全項目を既定なしで明示し、事前登録とは独立に記入。評価コマンドへは破棄フラグを真の場合だけ付け、画像サイズとデバイスを毎回渡すため、登録と食い違う正式評価は入口で止まる |
| `stages` | 各段の `id`、`kind`、依存先 ID の配列 `needs`・`after`、段固有の項目 |

登録ファイル、タスク台帳、フロア定義は入力専用。フロア定義は
`{"default_min": 15, "overrides": {"blue->yellow": 10}}` の形式で、分析の下限表示に使う。

- `train_complete` に続けて、台帳の `task_set` を指定した `repro` と `formal_eval` をつなぐ。分析に使う正式評価の ID は `formal`。
- `safety_check` は `target` と `needs` に正式評価を指定する。出力は `safety_record.json`、問題があれば `ANOMALY.txt`。
- `record_eval` は `task_set` または `derive_tasks` の ID を `tasks_from` に指定する。対照の ID は `contrast`、英語参考は `english_ref`。中間評価は `foreach: "intermediate"` で展開し、条件変更は `override` で指定する。
- `derive_tasks` は元タスク集 `source_set`、行の抽出条件 `filter`、抽出後の `expected_count` を指定する。英語参考はこの段を `needs` に指定する。
- `analysis` は `layers` に `L1`・`L2`・`L3` と台帳のタスク集 ID の対応を記入する。正式評価と安全確認を `needs` に、対照・中間・英語参考を `after` に指定すると、`analysis.json` と `failure_analysis_draft.md` を出力する。

正式と参考の出力は分離する。`formal` は正式評価だけが使い、正式評価は対照・英語参考・中間・再現の固定名を使わない。段の生成物と評価ログは、状態・ログ・ロックや出力先内の入力（登録・台帳・フロア定義）とも名前を取り合えず、大文字小文字だけの違いも衝突として `check` で止まる。今回の実行で書くログは、完了・失敗・未完了（実行中のまま残ったものを含む）の段の出力と、`--retry` で退避された出力と同じファイルを指せず、実行時に止まる。`--detach` は起動前に保存済みの状態を読んで同じ照合をし、状態が無ければ照合を省き、読めなければ起動しない。今回書くログ同士が同じ通常ファイルを指す場合も実行時に止まる（完了済みの段のログと、`/dev/null` などの通常ファイルでないものは対象外）。ログは実行記録 `pipeline_run.json` も指せず、`check` で止まる。データセット・学習ディレクトリ・コードの場所（`dataset.root`・`training.run_dir`・`runtime.src_dir`。環境変数 `SO101_OBJECT_DEFINITION_REPO` または自モジュールの位置から解決できれば、オブジェクト定義リポジトリも）が出力先の書き込み先と同じ実体や参照経路になる構成も `check` で止まる。`--retry` の退避先が既にある場合は上書きせず止まる。結果の検証では段の役割と結果の `purpose` を照合し、参考結果に登録・公式結果・正式資格が付いていれば受け付けない。評価 CLI を直接使う場合も、参考評価への登録の指定、入力ファイルへの `--out`、既存ファイルへの正式評価の上書きは入口で止まる。

`needs` は成功が必須。失敗は推移的に波及し、実行できない段は `pending` のまま理由が記録される。`after` は依存先の処理順を指定し、依存先が失敗しても実行できる。両方の依存関係に従って実行可能な段を続け、失敗や依存先の失敗による未実行があれば終了コードは非 0 になる。

## 実行と再開

`runtime.src_dir` を `PYTHONPATH` に指定し、評価用 Python で実行する。

```sh
python -m so101_rl_env.eval_pipeline check  --plan plan.json
python -m so101_rl_env.eval_pipeline run    --plan plan.json
python -m so101_rl_env.eval_pipeline status --plan plan.json
python -m so101_rl_env.eval_pipeline run    --plan plan.json --retry intermediate_010000
python -m so101_rl_env.eval_pipeline run    --plan plan.json --detach
```

`check` は計画を検証し、段の順序と予定コマンドを表示する。`run` は段の状態を
`pipeline_state.json` に、開始・終了を `pipeline_status.log` に記録する。`status` は保存済みの状態と理由を表示する。

再開には同じ計画を使う。計画や入力のハッシュが違う場合、完了済み出力の検証に失敗した場合、未実行段に既存出力がある場合は停止する。`done` の段は検証後に飛ばす。中断時の `running` は次回起動時に `failed`（`interrupted`）へ更新して停止する。

失敗段は `--retry <段ID>` を指定した場合だけ再実行し、旧出力は `.failed-<時刻>` 付きの名前に退避する。複数段は `--retry` を繰り返し指定する。読み取り可能な `result.json` がある正式評価は `--retry` でも再実行しない。

`run --detach` は、同じ `run` を接続の切断に耐える形で起動してすぐ戻る。監視役を新しいセッションで起こして標準入力を閉じ、出力は出力先の `pipeline_detached.log` へ追記するため、SSH が切れても実行は途中で終わらない。監視役が実行の間ずっと起動ロックを持つので、デタッチ実行の二重起動と、パイプライン自身のロックが保持されている間の起動は、何も起動せずに拒否される。実行と監視役の PID、開始・終了時刻、終了コード（シグナル終了の負値を含む）は `pipeline_run.json` に機械可読で残り、`status` はロックから見た現在の様子（`running` / `finished` /、監視役が終了を書く前に消えた `supervisor_gone`）と段の状態を並べて表示する。計画は起動前に検証し、読んだ内容のハッシュを起動先へ渡すため、途中で計画ファイルが置き換わっても別の出力先や条件では実行されない。`--detach` の終了コード 0 は起動できたことだけを意味し、評価の成功ではない。通常の `run` とまったく同時に起動した場合はパイプライン自身のロックが一方だけを通し、負けた側は記録とログに失敗として残る。段の状態記録と再開の規則は通常の `run` と同じで、タイムアウトや並行数はここでは決めない。シャードへの分割と再開は含まない。
