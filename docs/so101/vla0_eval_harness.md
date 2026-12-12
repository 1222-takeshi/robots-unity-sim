# SO-101 VLA-0 の画像方策評価入口

本書では、SmolVLA を PickPlace シミュレーションで動かし、
バッチ評価基盤に結果を記録できるようにした。
成功判定には ACT の評価と同じ `act_common.judge_rollout` を使う。

## バッチ評価への接続

既存のバッチ仕様の行に `entry: "image"` を指定する。たとえば登録済みの
固定タスク集合を使う場合は、`task_set_id: "fixed"` と
`purpose: "fixed_diagnostic"` を指定する。計画作成時にハッシュを記録する
ため、`checkpoint` にはローカルのチェックポイントディレクトリを指定する。
`original_checkpoint` と `n_action_steps` は JSON の `null` にする。

`eval_batch evaluate` の `--python` には GPU 用 venv の Python
（`~/so101_lerobot_gpu_venv/bin/python`）を指定する。`eval_batch` は
`so101_rl_env.eval_vla` を子プロセスとして起動する。子プロセスの出力は
`raw.json` に保存され、計画とタスク台帳に照らして照合した結果が
`eval_records` のスキーマで `eval_record.json` に記録される。

`eval_compare summarize` では、ACT と画像方策の成功数、試行数、成功率を
共通の形式で確認できる。画像方策のトレースも、ACT の診断行と同じ
`failure_summary` でファネルを集計する。`eval_compare compare` で入口が
異なるバッチを比較すると、従来どおり群の差分は参考扱いになる。

## ACT 固有の評価手順

`eval_act` と `diag_act` は ACT 用の入口で、画像方策は `eval_vla` を使う。
ACT の開ループ確認（中間確認）の物差しは画像方策に適用しない。
正式公開資格と `official_outcome` も ACT の手順に属するため、この入口は
`--purpose formal` を拒否し、`pass` と `official_outcome` に `null` を記録する。
出力の `summary.formal` は既存形式に合わせた項目で、`--max-tasks` を
指定せず全件を実行したかを示す。正式公開資格は `formal_qualification` に記録する。

`run_manifest.verify_readiness` は評価用コピーの `config.json` に
`device: "cpu"` を要求する。これは ACT の固定評価を CPU で実施するための
条件であり、画像方策は GPU を使う。画像方策の行では
`original_checkpoint` を `null` にして readiness 照合を省く。VLA の
正式評価を設計する段階で、readiness の扱いを改めて事前登録で定める。

## 疎通確認の前提

- MuJoCo EGL で固定の単一視点を描画し、その RGB 画像を全カメラ入力に
  複製する。複数視点での撮影は後段で扱う。
- 状態は環境の関節角を rad のまま渡す。事前学習時との単位の差は後段の
  微調整で吸収する前提とし、疎通確認では扱わない。
- 既定の `--action-mode absolute` では、出力された絶対関節角を現在の
  関節角からの増分に変換して環境に渡す。増分を出す方策には
  `--action-mode delta` を指定する。
- `--dataset-root` と `--dataset-repo-id` は記録スキーマ互換のために
  受け取る。前処理はチェックポイントに同梱された統計を使用する。
- 未学習の配布 base での疎通確認では成功率を問わない。少数タスクで確認
  する場合は、`eval_vla` を直接起動して `--max-tasks` を指定できる。
  直接起動時の `--checkpoint` には Hub のモデル ID も指定できる。
