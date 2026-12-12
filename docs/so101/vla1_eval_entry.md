# VLA-1 の評価入口

画像あり ACT の評価には `eval_act --use-images` を使う。`eval_act` は
`ACTPolicy` を読み込み、データセット統計で正規化する。段階Dと同じ
記録スキーマ、`--purpose formal` による固定評価、readiness 方式を
そのまま使える。結果は `eval_records`・`eval_compare` で土台と比較し、
`failure_summary` で集計できる。

`eval_vla` は `SmolVLAPolicy` 専用で ACT チェックポイントを読めず、
`formal` を拒否する設計のため、事前登録で求める正式な固定評価の
入口には使えない。正規化にはチェックポイント同梱の統計を使い、
`eval_act` が行うデータセット統計の取得、15次元環境状態とタスク
状態特徴の導出も備えていない。

## 開発用200件と固定評価50件

段階Dと同じく、開発用200件は原本のチェックポイント（CUDA）で
実行し、固定評価50件は readiness コピー（CPU）で実行する。
readiness 方式は画像ありでも同じ手順で適用する。評価用に
チェックポイントのディレクトリをコピーし、コピー内で元の
`config.json` を `config.json.as_received` として保存する。
コピー側の `config.json` は `device` だけを `cpu` に変更する。

以下はリポジトリのルートから実行する1本目の例。両方とも
MuJoCo の入った GPU ワークステーションの venv を使う。

```bash
run_dir=~/so101_il_runs/act_pickplace_vla1_img1
dataset_root=~/so101_il_datasets/pick_place_sim_v10_img
python_bin=~/so101_lerobot_gpu_venv/bin/python
export PYTHONPATH=ros2_ws/src/so101_rl_env

"$python_bin" -m so101_rl_env.eval_act \
  --checkpoint "$run_dir/checkpoints/step-102000" \
  --dataset-root "$dataset_root" --dataset-repo-id pick_place_sim_v10_img \
  --use-images --task-state-features --purpose development \
  --tasks ~/so101_il_datasets/dev_tasks_seed20262001.json \
  --out "$run_dir/eval_development.json"
```

```bash
readiness_checkpoint="$run_dir/readiness/step-102000"
mkdir -p "$(dirname "$readiness_checkpoint")"
cp -aT "$run_dir/checkpoints/step-102000" "$readiness_checkpoint"
cp "$readiness_checkpoint/config.json" "$readiness_checkpoint/config.json.as_received"
"$python_bin" - "$readiness_checkpoint/config.json" <<'PY'
import json
from pathlib import Path
import sys

path = Path(sys.argv[1])
config = json.loads(path.read_text())
config["device"] = "cpu"
path.write_text(json.dumps(config, indent=2) + "\n")
PY

"$python_bin" -m so101_rl_env.eval_act \
  --checkpoint "$readiness_checkpoint" \
  --dataset-root "$dataset_root" --dataset-repo-id pick_place_sim_v10_img \
  --use-images --task-state-features --purpose formal \
  --tasks ~/so101_il_datasets/eval_tasks_seed20261128.json \
  --registry ~/so101_il_registry/task_sets.json --registry-set fixed \
  --out "$run_dir/eval_fixed.json"
```

## 中間確認（開ループ確認）の画像供給

段階Dと同様に、v2 実演の先頭から25件ごとに1件を選んだ40件を
使う。正規化統計は画像統計を含む `pick_place_sim_v10_img` から取得
する。非画像列は `pick_place_sim_v10` と同一。

各フレームで、従来の診断スクリプトと同じように記録された関節状態
から順運動学で手先位置を求める。関節状態・対象物状態・手先位置を
`render_episode.frame_from_demo_record` に渡して `Frame` を組み立て、
`EpisodeRenderer(size=256)` で描画する。データセット生成
と同じ決定的描画を使い、`policy_image_array` で方策入力に変換する。

`err_arm` の区間中央値が、寄せ 0.060、寄せ最終＋掴み 0.040、
掴んだ後 0.0130 のうち対応する登録済みしきい値を一つでも超えた
場合は潰れと判定する。
