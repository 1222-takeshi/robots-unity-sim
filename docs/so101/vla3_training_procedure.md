# VLA-3 起動手順

対象は GPU ワークステーションの LeRobot 0.7.0。条件の正本は VLA-3 の事前登録。実施時は開始前に、同じ GPU を使う他のプロセスの稼働状況と `/proc/meminfo` の `MemAvailable` を記録する。

## ローカルモデルと起動時の記録

リポジトリのルートで Bash を使用する。両段とも配布 base の同じリビジョンから開始する。複製が準備できるまで後続のコマンドへ進まない。

```bash
source "$HOME/so101_lerobot_gpu_venv/bin/activate"
export HF_HUB_OFFLINE=1 TRANSFORMERS_OFFLINE=1 HF_HUB_DISABLE_TELEMETRY=1
base_revision=5e8d12a6e2975b0e5e5fce7c8caf47c371d257b6
vlm_revision=4cde9d208e19519c36917aa170fffc7e381aa0ad
base="$HOME/.cache/huggingface/hub/models--lerobot--smolvla_base/snapshots/$base_revision"
vlm="$HOME/.cache/huggingface/hub/models--HuggingFaceTB--SmolVLM2-500M-Video-Instruct/snapshots/$vlm_revision"
dataset="$HOME/so101_il_datasets/pick_place_sim_vla2_img"
runs="$HOME/so101_il_runs"
mkdir -p "$runs"
policy="$(mktemp -d "$runs/smolvla_base_${base_revision}.XXXXXX")"
cp -aL --reflink=auto "$base/." "$policy/"
python - "$policy/policy_preprocessor.json" "$vlm" <<'PY'
import json
from pathlib import Path
import sys

path = Path(sys.argv[1])
config = json.loads(path.read_text())
tokenizer, = (s for s in config["steps"] if s.get("registry_name") == "tokenizer_processor")
tokenizer["config"]["tokenizer_name"] = sys.argv[2]
path.write_text(json.dumps(config, indent=2) + "\n")
PY

run_training() (
    set -eu
    output=$1
    shift
    test ! -e "$output"
    record="$output.launch"
    mkdir "$record"
    printf '%q ' "$@" > "$record/command.sh"
    printf '\n' >> "$record/command.sh"
    printf 'base_revision=%s\nbase_snapshot=%s\npolicy_path=%s\nvlm_revision=%s\nvlm_snapshot=%s\n' \
        "$base_revision" "$base" "$policy" "$vlm_revision" "$vlm" > "$record/models.txt"
    sha256sum "$base/model.safetensors" "$policy/model.safetensors" \
        "$policy/policy_preprocessor.json" > "$record/model_files.sha256"
    git rev-parse HEAD > "$record/git_commit.txt"
    python -m pip freeze > "$record/pip_freeze.txt"
    python - "$HOME/so101_il_registry/datasets.json" "$dataset" > "$record/dataset_content_sha256.txt" <<'PY'
import json
from pathlib import Path
import sys

entry = json.loads(Path(sys.argv[1]).read_text())["datasets"]["pick_place_sim_vla2_img"]
assert Path(entry["root"]).resolve() == Path(sys.argv[2]).resolve()
assert entry["content_sha256"] == "9f162899ce73d5a0efb5c48058fbe32e94e9e5d0ce4531b9fe5cd14d66b9e4c4"
print(entry["content_sha256"])
PY
    grep '^MemAvailable:' /proc/meminfo > "$record/mem_available_before.txt"
    status=0
    "$@" > "$record/train.log" 2>&1 || status=$?
    printf '%s\n' "$status" > "$record/exit_code.txt"
    if [ -d "$output" ]; then
        mv "$record" "$output/launch"
    fi
    exit "$status"
)
```

`--policy.path` は元スナップショットのローカル複製を指す。元スナップショットを直接指定しても CLI は設定と重みを読み込める。`--policy.vlm_model_name` はモデル側の参照先を変える。保存済み前処理は別にロードされ、`lerobot_train.py` の上書きにトークナイザは含まれない。したがって複製内の `policy_preprocessor.json` にある `tokenizer_processor.config.tokenizer_name` を同じローカル VLM スナップショットに上書きする。複製は起動記録の参照先として保持する。

LeRobot は新規起動時に出力ディレクトリが存在すると停止する。条件は起動前に隣接する `.launch` に書き、プロセス終了後に出力配下の `launch/` に収める。出力作成前に停止した場合は隣接ディレクトリにログと終了コードが残る。学習中は別端末で `train.log` と `MemAvailable` を記録する。

## 第1段

```bash
run_training "$runs/vla3_stage1" lerobot-train \
  --output_dir="$runs/vla3_stage1" \
  --dataset.repo_id=pick_place_sim_vla2_img --dataset.root="$dataset" --dataset.video_backend=pyav \
  --dataset.episodes='[0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16,17,18,19,20,21,22,23,24,25,26,27,28,29,30,31,32,33,34,35,36,37,38,39,40,42,45,46,49,50,52,62]' \
  --policy.path="$policy" --policy.vlm_model_name="$vlm" --policy.device=cuda \
  --policy.dtype=bfloat16 --accelerator.mixed_precision=bf16 --policy.empty_cameras=2 \
  --policy.freeze_vision_encoder=true --policy.train_expert_only=true --policy.train_state_proj=true \
  --policy.push_to_hub=false --policy.load_vlm_weights=true --trackio.enable=false \
  --use_policy_training_preset=false \
  --optimizer.type=adamw --optimizer.lr=0.0001 --optimizer.betas='[0.9,0.95]' \
  --optimizer.weight_decay=1e-10 --optimizer.grad_clip_norm=10 \
  --scheduler.type=cosine_decay_with_warmup --scheduler.peak_lr=0.0001 --scheduler.decay_lr=2.5e-6 \
  --scheduler.num_warmup_steps=1000 --scheduler.num_decay_steps=30000 \
  --steps=300 --batch_size=8 --save_freq=300 --log_freq=10 --seed=1000 --num_workers=4
```

## 第2段

第1段の保存・再読込・シミュ推論と登録条件を確認してから開始する。バッチ32が収まらない場合は16、8の順で試し、使った値を記録する。

```bash
run_training "$runs/vla3_stage2" lerobot-train \
  --output_dir="$runs/vla3_stage2" \
  --dataset.repo_id=pick_place_sim_vla2_img --dataset.root="$dataset" --dataset.video_backend=pyav \
  --policy.path="$policy" --policy.vlm_model_name="$vlm" --policy.device=cuda \
  --policy.dtype=bfloat16 --accelerator.mixed_precision=bf16 --policy.empty_cameras=2 \
  --policy.freeze_vision_encoder=true --policy.train_expert_only=true --policy.train_state_proj=true \
  --policy.push_to_hub=false --policy.load_vlm_weights=true --trackio.enable=false \
  --use_policy_training_preset=false \
  --optimizer.type=adamw --optimizer.lr=0.0001 --optimizer.betas='[0.9,0.95]' \
  --optimizer.weight_decay=1e-10 --optimizer.grad_clip_norm=10 \
  --scheduler.type=cosine_decay_with_warmup --scheduler.peak_lr=0.0001 --scheduler.decay_lr=2.5e-6 \
  --scheduler.num_warmup_steps=1000 --scheduler.num_decay_steps=30000 \
  --steps=5000 --batch_size=32 --save_freq=1000 --log_freq=50 --seed=1000 --num_workers=4
```

- `dataset.episodes` はエピソード番号のリスト。第2段では省略して全600件を使う。画像の復号は両段とも PyAV。
- `policy.empty_cameras=2` で欠けた視点をマスク付きで埋める。保存設定には配布 base 由来の camera2/3 に加え、LeRobot が追加する empty_camera_0/1 の宣言も載る。実行時には camera1 の実画像と、マスクされた空画像2枚が使われる。base の入力定義に `observation.object_state` はなく、`chunk_size` と `n_action_steps` はともに50。凍結フラグは視覚言語モデルを凍結し、行動の専門部と状態射影を学習する設定。
- `policy.dtype` は設定上の dtype。`accelerator.mixed_precision=bf16` は学習ループの autocast を有効にする。第1段で実際の計算精度、パラメータの dtype と学習対象パラメータ数を確認する。
- `optimizer.*` と `scheduler.*` を使うときは `use_policy_training_preset=false` を指定する。スケジューラが 1,000 / 30,000 の設定を自動縮小し、ウォームアップと減衰は第1段で10 / 300、第2段で166 / 5,000になる。
- `save_freq` と `log_freq` はステップ単位。`num_workers` はデータ読み込みのプロセス数。`seed` は学習の乱数種。保存間隔ごとのチェックポイントと学習状態を保持する。
- 保存した入力設定と前後処理を確認する。状態・行動の正規化統計は `meta/stats.json` の全量統計と比較し、トークナイザが固定した参照先または同梱されたトークナイザを使うことを確認する。学習・推論のトークン列を抜き取って元の文と照合する。
- 損失・勾配ノルム・学習率と、起動直後を除いた `step_s`、`updt_s`、`data_s`、`gpu_mem_gb`、`MemAvailable`、総所要時間、チェックポイント容量を記録する。損失の区間平均は第1段で先頭と末尾の各50ステップ、第2段で各500ステップ。

## 第1段のバッチ32計測

300ステップの保存完了後、第1段と同じ抽出・モデル・精度で短い別ランを行う。第1段コマンドの2か所の出力先を `$runs/vla3_stage1_batch32_probe` に変え、`--steps=50 --batch_size=32 --save_freq=50` を指定する。計測はメモリ確認用として記録し、登録した第1段・第2段のチェックポイントと損失集計から外す。ピーク CUDA メモリ、学習前・実行中の `MemAvailable`、ステップ時間、他プロセスの稼働状況、OOM が出た場合のログを計測記録に残す。

## 保存後のシミュ推論

```bash
export PYTHONPATH="$PWD/ros2_ws/src/so101_rl_env${PYTHONPATH:+:$PYTHONPATH}"
export MUJOCO_GL=egl
tasks="$HOME/so101_il_datasets/vla3_observation_tasks_seed20261206.json"
checkpoint="$runs/vla3_stage1/checkpoints/last/pretrained_model"
python -m so101_rl_env.eval_vla \
  --checkpoint "$checkpoint" --tasks "$tasks" \
  --registry "$HOME/so101_il_registry/task_sets.json" --registry-set vla3_observation \
  --purpose fixed_diagnostic --action-mode delta --language ja --template base \
  --dataset-root "$dataset" --dataset-repo-id pick_place_sim_vla2_img \
  --out "$runs/vla3_stage1/eval_vla_observation.json"
```

第2段でも対応する出力先のチェックポイントを指定する。推論の種を固定する場合は `--seed` を指定し、使った値を記録する。置き場を変える実行では `zone_color` を変えた派生タスクファイルを用意する。固定観察用の台帳行は元の8行の照合に使う。凡例の `placed_zone` は最終位置から XY 平面で最も近い置き場の色。掴み・解放・完遂の判断には既存の結果とトレースを併用する。
