# 推論の種の再現確認手順

## 目的

固定評価の前に、同一条件で eval_vla を2回実行し、結果が一致することを観察用タスク集で確認する。評価タスク集は試走に使わない。

## 前提

- 実行環境は `~/so101_lerobot_gpu_venv`。`MUJOCO_GL=egl` とオフライン指定を使う（`docs/so101/vla3_training_procedure.md` の eval_vla 起動手順に合わせる）。
- 観察用タスク集は台帳 `vla3_observation`（`~/so101_il_datasets/vla3_observation_tasks_seed20261206.json`）。
- `--seed` は必ず指定する。未指定だと `summary.provenance.observation_mode.inference_seed` が null になり、判定は `seed_unrecorded` で不合格になる。

## 手順

2回の実行は `--out` 以外をすべて同じにする。

```bash
source "$HOME/so101_lerobot_gpu_venv/bin/activate"
export HF_HUB_OFFLINE=1 TRANSFORMERS_OFFLINE=1 HF_HUB_DISABLE_TELEMETRY=1
export PYTHONPATH="$PWD/ros2_ws/src/so101_rl_env${PYTHONPATH:+:$PYTHONPATH}"
export MUJOCO_GL=egl
dataset="$HOME/so101_il_datasets/pick_place_sim_vla2_img"
runs="$HOME/so101_il_runs"
tasks="$HOME/so101_il_datasets/vla3_observation_tasks_seed20261206.json"
checkpoint="$runs/vla3_stage1/checkpoints/last/pretrained_model"
mkdir -p "$runs/seed_repro"

for n in 1 2; do
  python -m so101_rl_env.eval_vla \
    --checkpoint "$checkpoint" --tasks "$tasks" \
    --registry "$HOME/so101_il_registry/task_sets.json" --registry-set vla3_observation \
    --purpose fixed_diagnostic --action-mode delta --language ja --template base \
    --dataset-root "$dataset" --dataset-repo-id pick_place_sim_vla2_img \
    --seed 0 \
    --out "$runs/seed_repro/eval_vla_observation_run$n.json"
done
```

## 判定

```bash
python -m so101_rl_env.repro_check \
  "$runs/seed_repro/eval_vla_observation_run1.json" \
  "$runs/seed_repro/eval_vla_observation_run2.json" \
  | tee "$runs/seed_repro/repro_check.txt"
```

- 終了コード 0 が合格の目安。全タスクで成否・失敗段階・ステップ数が一致し、タスク集とチェックポイントが同一で、推論の種が両方に記録され一致している。
- 最終位置とトレース（dist, dist_xy, dz, grip）の完全一致も確認したい場合は `--strict` を付ける。
- 不一致の理由: `seed_unrecorded`、`seed_mismatch`、`tasks_mismatch`、`checkpoint_mismatch`、`task_set_mismatch`。タスク単位の不一致は index・項目・2回の値として一覧表示される。
- 一致しない場合は評価に進まない。2回の引数、タスク集とチェックポイントの実体、GPU・ドライバ・ライブラリの版、他プロセスによる負荷など、条件の差と環境の差を確認する。

## 記録

2回の出力 JSON と repro_check の出力を、評価の作業記録と一緒に残す。
