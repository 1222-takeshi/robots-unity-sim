"""模倣学習 ACT の学習（GPU ワークステーション・lerobot 専用 venv で実行する）。

使い方:
  PYTHONPATH=ros2_ws/src/so101_rl_env \\
    ~/so101_lerobot_venv/bin/python -m so101_rl_env.train_act \\
      --dataset-root ~/so101_il_datasets/pick_place_sim_v8 \\
      --output-dir ~/so101_il_runs/act_pickplace_v11 \\

引数の既定値は第11ラウンド段階Bの事前登録（docs/so101/
事前登録記録）に合わせた（データセット pick_place_sim_v8
＝v6 の実演 2,350 件に段階Bの新規収集 650 件を加えたもので、
観測は v7 と同じく相対ベクトル追加の 10 次元、総ステップ数
92,000（事前登録の計算規則＝総フレーム数 604,431 × 4.9 ÷ 32
= 92,553.2 を 2,000 単位で丸めた値）、学習率 1e-4、グリッパ
次元の損失重み 10、区間ごとのフレーム重み（寄せ最終＋掴み
区間は 5、掴んだ後区間は 3）、分類ヘッドの重み 1.0、出力先
act_pickplace_v11）。
第1ラウンド（学習率 1e-5、重みなし、20,000 ステップ、出力先
act_pickplace_v1）、第2ラウンド（学習率 1e-4、グリッパ重み 10、
20,000 ステップ、出力先 act_pickplace_v2）、第3ラウンド
（学習率 1e-4、グリッパ重み 10、区間重み（寄せ 3・掴んだ後 2）、
40,000 ステップ、データセット pick_place_sim_v1、出力先
act_pickplace_v3）、第4ラウンド（区間重み（寄せ 5・掴んだ後 2）、
データセット pick_place_sim_v2、出力先 act_pickplace_v4）、
第5ラウンド（区間重み（寄せ 5・掴んだ後 3）、データセット
pick_place_sim_v3、出力先 act_pickplace_v5）、第6ラウンド
（区間重み（寄せ 5・掴んだ後 3）、データセット
pick_place_sim_v2、40,000 ステップ、出力先 act_pickplace_v6）、
第7ラウンド（区間重み（寄せ 5・掴んだ後 3）、データセット
pick_place_sim_v4、50,000 ステップ、出力先 act_pickplace_v7）、
第8ラウンド（区間重み（寄せ 5・掴んだ後 3）、データセット
pick_place_sim_v5、62,000 ステップ、出力先 act_pickplace_v8）、
第9ラウンド（区間重み（寄せ 5・掴んだ後 3）、データセット
pick_place_sim_v6、78,000 ステップ、出力先 act_pickplace_v9）、
第10ラウンド（区間重み（寄せ 5・掴んだ後 3）、データセット
pick_place_sim_v7、78,000 ステップ、出力先 act_pickplace_v10）
の設定は同文書に記録がある。
      --steps 92000 --batch-size 32

入力特徴は act_common.py の対応付けどおり:
- observation.state（関節状態 6）
- observation.environment_state（対象物の位置 3＋色 one-hot 4。
  データセット側の名前は observation.object_state で、入り口で
  付け替える）
  環境状態の次元はデータセットの observation.object_state に従う
  （通常 7、相対ベクトル入りは 10）
- action（関節目標の 1 ステップ増分 6）を chunk_size ステップ分予測する

カメラ画像は使わない（第 1 版の設計どおり）。実行デバイスは
--device で選ぶ（既定は cpu。第3ラウンドの実行場所の切り替え
＝Colab の GPU / GPU ワークステーションの CPU に対応するためのもので、学習の
設定そのものは変えない）。

チェックポイントは <output-dir>/checkpoints/step-XXXXXX/ に
lerobot 形式（方策と前処理・後処理）で保存し、学習の経過は
<output-dir>/train_log.json に残す。

第11ラウンド段階Bからは、グリッパの閉開始の分類ヘッド
（close_head.py）を ACT と同じループで同時学習できる。
--close-head-weight（既定 1.0）が正のとき、データセットの
グリッパ列から組み立てたラベル（act_common.
build_close_label_table）に対する BCE を全体の損失へ加え、
チェックポイントへ close_head.pt を追加保存する。重み 0 で
無効化でき、その場合は従来の学習と同一になる。設計は
事前登録記録（ミラーには含めない） の第11ラウンド段階Bの事前登録
どおり。

第19ラウンド段階Bからは、--absolute-actions で行動を絶対
関節角（観測関節状態＋増分＝目標関節角そのもの）へ変換して
学習できる。変換は入り口のラッパ（RenamedDataset）と統計の
付け替えだけで行い、データセット本体は変更しない。フレー
ム重み・区間・分類ラベルの組み立ては元の増分列から行う。
設計は 事前登録記録（ミラーには含めない） の第19ラウンド段階Bの
事前登録どおり。

第19ラウンド段階Dからは、--task-state-features で環境状態
の末尾へタスク状態特徴（置き場への相対ベクトル3・保持
フラグ1・掴んでからの経過1の5次元）を追加して学習できる。
特徴は記録された列から決定的に再導出し（act_common.
build_task_state_table）、入り口のラッパと統計の付け替え
だけで対応する。データセット本体は変更しない。設計は
事前登録記録（ミラーには含めない） の第19ラウンド段階Dの事前登録
どおり。
"""

import argparse
import json
import math
import os
import sys
import time
from datetime import datetime, timezone
from pathlib import Path

import numpy as np
import torch
import torch.nn.functional as F
from torch.utils.data import DataLoader, Dataset

from . import act_common, eval_provenance, run_manifest
from .act_common import (ACTION_DIM, ACTION_KEY, DATASET_OBJECT_KEY,
                         GRIPPER_DIM, POLICY_ENV_KEY, SEGMENT_APPROACH,
                         SEGMENT_POSTGRASP, STATE_KEY, STATE_DIM,
                         PLACE_RELATIVE_DIM, TASK_STATE_DIM, absolute_action_stats,
                         absolute_action_table, absolute_chunk_rows,
                         action_dim_weights, build_close_label_table,
                         build_frame_weight_table,
                         build_task_state_table, chunk_slice,
                         close_label_pos_weight, dataset_object_shape,
                         episode_last_rows, image_feature_keys,
                         image_policy_shape, image_stats,
                         load_episode_records, renamed_stats,
                         task_state_env_stats)
from .close_head import (CloseHeadNet, head_features, save_close_head)

FPS = 50  # データセットの刻み（実機ドライバの制御周期と同じ）


class RenamedDataset(Dataset):
    """LeRobotDataset の対象物観測の名前を ACT 用に付け替えるラッパ。

    absolute_table（データセット全体の絶対行動）と
    episode_last_row（エピソード番号 → 最終行）を渡すと、行動
    チャンクを絶対関節角へ変換してから返す（第19ラウンド段階B
    の絶対関節角化）。データセット本体は変更しない。

    task_state_table（データセット全体のタスク状態特徴）を
    渡すと、環境状態の末尾へそのフレームの5次元を連結してから
    返す（第19ラウンド段階D）。データセット本体は変更しない。
    """

    def __init__(self, base, absolute_table=None, episode_last_row=None,
                 task_state_table=None):
        self.base = base
        self.absolute_table = absolute_table
        self.episode_last_row = episode_last_row
        self.task_state_table = task_state_table

    def __len__(self):
        return len(self.base)

    def __getitem__(self, idx):
        item = self.base[idx]
        item[POLICY_ENV_KEY] = item.pop(DATASET_OBJECT_KEY)
        if self.task_state_table is not None:
            extra = torch.as_tensor(
                self.task_state_table[int(item['index'])],
                dtype=torch.float32)
            item[POLICY_ENV_KEY] = torch.cat(
                [item[POLICY_ENV_KEY], extra])
        if self.absolute_table is not None:
            rows = absolute_chunk_rows(
                int(item['index']), len(item[ACTION_KEY]),
                self.episode_last_row[int(item['episode_index'])])
            item[ACTION_KEY] = torch.as_tensor(
                self.absolute_table[rows], dtype=torch.float32)
        return item


def compute_act_loss(policy, batch, dim_weights, gripper_dim,
                     frame_weights=None, segment_ids=None):
    """ACT の損失を、L1 に次元ごと・フレームごとの重みを付けて計算する。

    lerobot の ACTPolicy.forward と同じ計算を、L1 の平均の取り方
    だけ act_common.weighted_l1 と同じ式の重み付き平均に変えた
    もの。モデル本体（policy.model）と KL 損失の計算は純正の
    まま。dim_weights は (action_dim,) の torch テンソルで、
    重みがすべて 1 のとき純正の損失と一致する。画像特徴を使う
    構成では純正の forward と同じ順で画像をリストにまとめ、
    モデル本体へ渡す。

    frame_weights は (batch, chunk, action_dim) のフレーム重み
    （act_common.build_frame_weight_table で組み立てる）で、
    dim_weights と掛け合わせて使う。第3ラウンドの事前登録の
    対策A・B。None のときはフレーム重みなし（第2ラウンドまでと
    同じ計算になる）。

    戻り値は (loss, loss_dict)。loss_dict には重み付き L1
    （l1_loss）、KL（kld_loss）に加えて、無重みの次元群別 L1
    （l1_arm_loss: グリッパ以外の次元、l1_gripper_loss:
    グリッパ次元）を入れ、重み付けの効き方をログで追えるように
    する。segment_ids（(batch, chunk) の区間識別子）があれば、
    区間別の L1（l1_approach_loss: 寄せ最終＋掴み区間、
    l1_postgrasp_loss: 掴んだ後区間。いずれもアーム次元の
    無重みの平均絶対誤差。対象フレームが無い場合は None）も
    入れる。
    """
    import torch
    import torch.nn.functional as F

    if policy.config.image_features:
        from lerobot.utils.constants import OBS_IMAGES

        batch = dict(batch)
        batch[OBS_IMAGES] = [batch[key] for key in policy.config.image_features]

    actions_hat, (mu_hat, log_sigma_x2_hat) = policy.model(batch)
    abs_err = F.l1_loss(batch[ACTION_KEY], actions_hat,
                        reduction='none')
    valid_mask = ~batch['action_is_pad'].unsqueeze(-1)
    weights = dim_weights.to(dtype=abs_err.dtype,
                             device=abs_err.device)
    if frame_weights is not None:
        weights = weights * frame_weights.to(
            dtype=abs_err.dtype, device=abs_err.device)
    denom = (valid_mask * weights).sum().clamp_min(1)
    l1_loss = (abs_err * valid_mask * weights).sum() / denom

    mask_f = valid_mask.to(abs_err.dtype)
    num_valid = mask_f.sum().clamp_min(1)
    arm_dims = [d for d in range(abs_err.shape[-1]) if d != gripper_dim]
    l1_arm = (abs_err[..., arm_dims] * mask_f).sum() / (
        num_valid * len(arm_dims))
    l1_gripper = (abs_err[..., gripper_dim:gripper_dim + 1]
                  * mask_f).sum() / num_valid

    loss_dict = {'l1_loss': l1_loss.item(),
                 'l1_arm_loss': float(l1_arm.item()),
                 'l1_gripper_loss': float(l1_gripper.item())}
    if segment_ids is not None:
        seg = segment_ids.to(device=abs_err.device)
        for seg_id, key in ((SEGMENT_APPROACH, 'l1_approach_loss'),
                            (SEGMENT_POSTGRASP, 'l1_postgrasp_loss')):
            seg_mask = mask_f * (seg.unsqueeze(-1) == seg_id).to(
                abs_err.dtype)
            count = seg_mask.sum() * len(arm_dims)
            if float(count.item()) > 0:
                loss_dict[key] = float(
                    (abs_err[..., arm_dims] * seg_mask).sum().item()
                    / count.item())
            else:
                loss_dict[key] = None
    loss = l1_loss
    if policy.config.use_vae and log_sigma_x2_hat is not None:
        mean_kld = (-0.5 * (1 + log_sigma_x2_hat - mu_hat.pow(2)
                            - (log_sigma_x2_hat).exp())).sum(-1).mean()
        loss_dict['kld_loss'] = mean_kld.item()
        loss = l1_loss + mean_kld * policy.config.kl_weight
    return loss, loss_dict


def build_config(args, env_shape, image_shapes=None):
    from lerobot.configs.types import FeatureType, PolicyFeature
    from lerobot.policies.act.configuration_act import ACTConfig

    input_features = {
        STATE_KEY: PolicyFeature(type=FeatureType.STATE, shape=(6,)),
        POLICY_ENV_KEY: PolicyFeature(type=FeatureType.ENV, shape=env_shape),
    }
    if image_shapes:
        input_features.update({
            key: PolicyFeature(type=FeatureType.VISUAL, shape=shape)
            for key, shape in image_shapes.items()
        })
    return ACTConfig(
        input_features=input_features,
        output_features={
            ACTION_KEY: PolicyFeature(type=FeatureType.ACTION, shape=(6,)),
        },
        chunk_size=args.chunk_size,
        n_action_steps=args.n_action_steps,
        # 画像ありでは ACT 標準の事前学習済み重みを使う。
        pretrained_backbone_weights=(
            "ResNet18_Weights.IMAGENET1K_V1" if image_shapes else None),
        optimizer_lr=args.lr,
        optimizer_weight_decay=args.weight_decay,
        kl_weight=args.kl_weight,
        device=args.device,
    )


def save_checkpoint(policy, preprocessor, postprocessor, out_dir,
                    head=None, theta_on=0.6, theta_off=0.4):
    os.makedirs(out_dir, exist_ok=True)
    policy.save_pretrained(out_dir)
    preprocessor.save_pretrained(out_dir)
    postprocessor.save_pretrained(out_dir)
    if head is not None:
        save_close_head(os.path.join(out_dir, 'close_head.pt'), head,
                        theta_on=theta_on, theta_off=theta_off)


def write_start_manifest(args, base_ds, image_keys=()):
    started_utc = datetime.now(timezone.utc).isoformat()
    try:
        import lerobot
    except ImportError:
        lerobot = None

    root = Path(args.dataset_root).expanduser().resolve()
    content_sha256 = run_manifest.dataset_content_sha256(root)
    effective_args = vars(args).copy()
    loss_config = {
        key: effective_args[key]
        for key in ('gripper_weight', 'approach_weight', 'postgrasp_weight',
                    'approach_frames', 'postgrasp_tail', 'kl_weight',
                    'close_head_weight')
    }
    train_config = {
        key: effective_args[key]
        for key in ('steps', 'batch_size', 'chunk_size', 'n_action_steps', 'lr',
                    'weight_decay', 'warmup_steps', 'grad_clip_norm',
                    'absolute_actions', 'task_state_features',
                    'drop_place_relative', 'use_images')
    }
    train_config.update(loss_config, dataset_content_sha256=content_sha256)
    object_dim = dataset_object_shape(base_ds)[0]
    manifest = run_manifest.build_run_manifest(
        run_id=os.path.basename(args.output_dir.rstrip('/')),
        round_name=None,
        stage=None,
        run_kind=args.run_kind,
        registration_ref=args.registration_ref,
        train_seed=args.seed,
        train_state='running',
        started_utc=started_utc,
        dataset={
            'root': str(root),
            'repo_id': args.dataset_repo_id,
            'content_sha256': content_sha256,
            'version_label': root.name,
            'total_episodes': getattr(base_ds, 'num_episodes', None),
            'total_frames': getattr(base_ds, 'num_frames', None),
        },
        effective_args=effective_args,
        train_config=train_config,
        loss_config=loss_config,
        representation={
            'object_dim': object_dim,
            'include_relative': object_dim >= 10,
            'task_state_features': args.task_state_features,
            'drop_place_relative': args.drop_place_relative,
            'absolute_actions': args.absolute_actions,
            'action_dim': ACTION_DIM,
            'image_keys': list(image_keys),
        },
        close_head={
            'enabled': args.close_head_weight > 0,
            'weight': args.close_head_weight,
            'hidden_dim': args.close_head_hidden_dim,
            'theta_on': args.close_head_theta_on,
            'theta_off': args.close_head_theta_off,
        },
        runtime={
            'device': args.device,
            'python_version': sys.version,
            'venv_prefix': sys.prefix,
            'dependencies': {
                'torch': torch.__version__,
                'numpy': np.__version__,
                'lerobot': getattr(lerobot, '__version__', None),
            },
        },
        source={
            'code_fingerprints': eval_provenance.code_fingerprints(
                [__file__, act_common.__file__]),
        },
    )
    os.makedirs(args.output_dir, exist_ok=True)
    path = os.path.join(args.output_dir, 'run_manifest.json')
    run_manifest.write_manifest(path, manifest)
    return path


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--dataset-root',
                        default=os.path.expanduser(
                            '~/so101_il_datasets/pick_place_sim_v8'))
    parser.add_argument('--dataset-repo-id', default='pick_place_sim_v8')
    parser.add_argument('--output-dir',
                        default=os.path.expanduser(
                            '~/so101_il_runs/act_pickplace_v11'))
    parser.add_argument('--run-kind', choices=('full', 'trial', 'derived'),
                        default='full')
    parser.add_argument('--registration-ref', default=None)
    parser.add_argument('--steps', type=int, default=92000)
    parser.add_argument('--batch-size', type=int, default=32)
    parser.add_argument('--chunk-size', type=int, default=100)
    parser.add_argument('--n-action-steps', type=int, default=50)
    parser.add_argument('--lr', type=float, default=1e-4)
    parser.add_argument('--gripper-weight', type=float, default=10.0,
                        help='L1 損失でのグリッパ次元の重み（他次元は 1）')
    parser.add_argument('--gripper-dim', type=int, default=GRIPPER_DIM)
    parser.add_argument('--approach-frames', type=int, default=50,
                        help='寄せ最終＋掴み区間の長さ（閉指令の開始から'
                             'さかのぼるフレーム数）')
    parser.add_argument('--approach-weight', type=float, default=5.0,
                        help='寄せ最終＋掴み区間のアーム次元への'
                             'フレーム重み（対策A）')
    parser.add_argument('--postgrasp-weight', type=float, default=3.0,
                        help='掴んだ後区間の全次元へのフレーム重み'
                             '（対策B）')
    parser.add_argument('--postgrasp-tail', type=int, default=30,
                        help='掴んだ後区間に含める、開指令の開始以降の'
                             'フレーム数')
    parser.add_argument('--use-images', action='store_true',
                        help='データセットの画像特徴を ACT の観測へ追加する')
    parser.add_argument('--absolute-actions', action='store_true',
                        help='行動を絶対関節角（観測関節状態＋増分）へ'
                             '変換して学習する（第19ラウンド段階Bの'
                             '絶対関節角化。既定は無効で従来の学習と'
                             '同一）')
    parser.add_argument('--task-state-features', action='store_true',
                        help='環境状態の末尾へタスク状態特徴（置き場'
                             'への相対ベクトル3・保持フラグ1・掴んで'
                             'からの経過1の5次元）を追加して学習する'
                             '（第19ラウンド段階D。既定は無効で従来の'
                             '学習と同一）')
    parser.add_argument('--drop-place-relative', action='store_true',
                        help='タスク状態特徴から置き場への相対ベクトルを除く')
    parser.add_argument('--close-head-weight', type=float, default=1.0,
                        help='分類ヘッドの BCE 損失の重み（0 で無効化し、'
                             '従来の学習と同一になる）')
    parser.add_argument('--close-head-hidden-dim', type=int, default=256,
                        help='分類ヘッドの隠れ層の次元')
    parser.add_argument('--close-head-theta-on', type=float, default=0.6,
                        help='実行時に閉へ切り替える確率のしきい値'
                             '（チェックポイントへ保存する方策定義）')
    parser.add_argument('--close-head-theta-off', type=float, default=0.4,
                        help='実行時に開へ切り替える確率のしきい値'
                             '（チェックポイントへ保存する方策定義）')
    parser.add_argument('--device', default='cpu',
                        help='実行デバイス（cpu / cuda。学習の設定では'
                             'なく実行環境の選択）')
    parser.add_argument('--weight-decay', type=float, default=1e-4)
    parser.add_argument('--kl-weight', type=float, default=10.0)
    parser.add_argument('--warmup-steps', type=int, default=1000)
    parser.add_argument('--grad-clip-norm', type=float, default=10.0)
    parser.add_argument('--seed', type=int, default=20261130)
    parser.add_argument('--log-every', type=int, default=100)
    parser.add_argument('--save-every', type=int, default=2000)
    parser.add_argument('--num-workers', type=int, default=0)
    args = parser.parse_args(argv)
    if args.drop_place_relative and not args.task_state_features:
        raise SystemExit(
            '--drop-place-relative は --task-state-features と併用してください')

    torch.manual_seed(args.seed)
    np.random.seed(args.seed)

    from lerobot.datasets.lerobot_dataset import LeRobotDataset
    from lerobot.policies.act.modeling_act import ACTPolicy
    from lerobot.policies.act.processor_act import \
        make_act_pre_post_processors

    delta_timestamps = {
        ACTION_KEY: [i / FPS for i in range(args.chunk_size)],
    }
    base_ds = LeRobotDataset(args.dataset_repo_id, root=args.dataset_root,
                             delta_timestamps=delta_timestamps)
    hf = base_ds.hf_dataset
    stats = renamed_stats(base_ds)
    image_shapes = {}
    if args.use_images:
        features = base_ds.meta.features
        image_keys = image_feature_keys(features)
        if not image_keys:
            raise SystemExit(
                '--use-images が指定されましたが、データセットに '
                'observation.images.* の image / video 特徴がありません')
        image_shapes = {
            key: image_policy_shape(features[key]) for key in image_keys
        }
        stats.update(image_stats(base_ds))

    manifest_path = None
    try:
        manifest_path = write_start_manifest(args, base_ds, image_keys=image_shapes)
    except Exception as exc:
        print(f'Warning: failed to write initial run_manifest.json: {exc}')

    # 第19ラウンド段階Bの絶対関節角化。絶対行動テーブルと統計を
    # 組み立て、ラッパと統計の付け替えだけで変換する（データ
    # セット本体は変更しない）。フレーム重み・区間・分類ラベル
    # の組み立ては、従来どおり元の増分列から行う。
    absolute_table = None
    episode_last_row = None
    if args.absolute_actions:
        absolute_table = absolute_action_table(
            hf[STATE_KEY], hf[ACTION_KEY]).astype(np.float32)
        episode_last_row = episode_last_rows(hf['episode_index'])
        stats[ACTION_KEY] = absolute_action_stats(base_ds)

    # 第19ラウンド段階Dのタスク状態特徴。記録された列から再導出
    # した特徴テーブルと、拡張した環境状態の統計を
    # 組み立て、ラッパと統計の付け替えだけで対応する（データ
    # セット本体は変更しない）。
    task_state_table = None
    if args.task_state_features:
        task_state_table = build_task_state_table(
            hf['episode_index'], hf['frame_index'],
            np.asarray(hf[STATE_KEY], dtype=float)[:, args.gripper_dim],
            np.asarray(hf[DATASET_OBJECT_KEY], dtype=float),
            drop_place=args.drop_place_relative,
            episodes=load_episode_records(base_ds),
        ).astype(np.float32)
        stats[POLICY_ENV_KEY] = task_state_env_stats(
            base_ds, drop_place=args.drop_place_relative)
    dataset = RenamedDataset(base_ds, absolute_table=absolute_table,
                             episode_last_row=episode_last_row,
                             task_state_table=task_state_table)

    # 第3ラウンドのフレーム重み（対策A・B）。データセットの列から
    # 全フレーム分の重みと区間を組み立てる（データセット本体は
    # 変更しない）。
    ep_col = np.asarray(hf['episode_index'])
    frame_weights_np, segment_ids_np = build_frame_weight_table(
        ep_col, np.asarray(hf['frame_index']),
        np.asarray(hf[ACTION_KEY], dtype=float)[:, args.gripper_dim],
        np.asarray(hf[STATE_KEY], dtype=float)[:, args.gripper_dim],
        ACTION_DIM, args.gripper_dim,
        approach_frames=args.approach_frames,
        approach_weight=args.approach_weight,
        postgrasp_weight=args.postgrasp_weight,
        postgrasp_tail=args.postgrasp_tail)
    # エピソードの開始位置（バッチに 'index' が無い場合に、開始位置を
    # 復元するために使う）
    episode_offsets = {}
    for pos, e in enumerate(ep_col.tolist()):
        episode_offsets.setdefault(int(e), pos)

    # 第11ラウンド段階Bの分類ヘッド用ラベル（閉開始の分類）。
    # 重み 0 のときは組み立てず、従来の学習と同一にする。
    close_labels_np = None
    close_pos_weight = None
    if args.close_head_weight > 0:
        close_labels_np = build_close_label_table(
            ep_col, np.asarray(hf['frame_index']),
            np.asarray(hf[ACTION_KEY], dtype=float)[:, args.gripper_dim],
            np.asarray(hf[STATE_KEY], dtype=float)[:, args.gripper_dim])
        close_pos_weight = close_label_pos_weight(close_labels_np)

    def chunk_starts(batch):
        if 'index' in batch:
            return [int(v) for v in
                    np.asarray(batch['index']).reshape(-1).tolist()]
        eps = np.asarray(batch['episode_index']).reshape(-1)
        fis = np.asarray(batch['frame_index']).reshape(-1)
        return [episode_offsets[int(e)] + int(f)
                for e, f in zip(eps.tolist(), fis.tolist())]

    dim_weights = torch.as_tensor(
        action_dim_weights(ACTION_DIM, args.gripper_dim,
                           args.gripper_weight), dtype=torch.float32)

    env_dim = dataset_object_shape(base_ds)[0]
    if args.task_state_features:
        env_dim += TASK_STATE_DIM - (
            PLACE_RELATIVE_DIM if args.drop_place_relative else 0)
    config = build_config(args, (env_dim,), image_shapes=image_shapes)
    policy = ACTPolicy(config)
    policy.train()
    policy.to(args.device)
    preprocessor, postprocessor = make_act_pre_post_processors(
        config, dataset_stats=stats)

    head = None
    if close_labels_np is not None:
        head = CloseHeadNet(STATE_DIM + env_dim,
                            args.chunk_size,
                            args.close_head_hidden_dim)
        head.train()
        head.to(args.device)

    # 画像を使わない構成ではバックボーンのパラメータ群が空になるため、
    # 空の群は除いてから最適化器を作る。
    optim_params = [g for g in policy.get_optim_params()
                    if len(g['params']) > 0]
    if head is not None:
        optim_params = optim_params + [
            {'params': list(head.parameters())}]
    optimizer = torch.optim.AdamW(optim_params, lr=args.lr,
                                  weight_decay=args.weight_decay)
    warmup = min(args.warmup_steps, max(1, args.steps // 10))

    def lr_lambda(step):
        if step < warmup:
            return (step + 1) / warmup
        progress = (step - warmup) / max(1, args.steps - warmup)
        return 0.5 * (1.0 + math.cos(math.pi * min(1.0, progress)))

    scheduler = torch.optim.lr_scheduler.LambdaLR(optimizer, lr_lambda)

    generator = torch.Generator().manual_seed(args.seed)
    loader = DataLoader(dataset, batch_size=args.batch_size, shuffle=True,
                        num_workers=args.num_workers, generator=generator,
                        drop_last=True)

    ckpt_root = os.path.join(args.output_dir, 'checkpoints')
    os.makedirs(ckpt_root, exist_ok=True)
    # ランの登録情報は manifest に記録し、学習ログの引数項目は従来どおりにする。
    log = {'args': {k: str(v) if k.endswith('_dir') or k.endswith('_root')
                    else v for k, v in vars(args).items()
                    if k not in ('run_kind', 'registration_ref')},
           'dataset_frames': len(base_ds),
           'dataset_episodes': base_ds.meta.total_episodes,
           'segment_frame_counts': {
               str(int(s)): int((segment_ids_np == s).sum())
               for s in (SEGMENT_APPROACH, SEGMENT_POSTGRASP)},
           'close_head': (
               {'weight': args.close_head_weight,
                'pos_weight': close_pos_weight,
                'pos_frames': int((close_labels_np > 0.5).sum()),
                'neg_frames': int((close_labels_np <= 0.5).sum()),
                'input_dim': STATE_DIM + env_dim,
                'hidden_dim': args.close_head_hidden_dim,
                'theta_on': args.close_head_theta_on,
                'theta_off': args.close_head_theta_off}
               if head is not None else None),
           'warmup_steps_effective': warmup,
           'history': []}

    step = 0
    window = []
    start = time.time()
    done = False
    while not done:
        for batch in loader:
            starts = chunk_starts(batch)
            frame_weights = torch.as_tensor(
                np.stack([chunk_slice(frame_weights_np, s,
                                       args.chunk_size, 1.0)
                          for s in starts]), dtype=torch.float32)
            segment_ids = torch.as_tensor(
                np.stack([chunk_slice(segment_ids_np, s,
                                       args.chunk_size, 0)
                          for s in starts]), dtype=torch.long)
            batch = preprocessor(batch)
            loss, loss_dict = compute_act_loss(
                policy, batch, dim_weights, args.gripper_dim,
                frame_weights=frame_weights, segment_ids=segment_ids)
            if head is not None:
                labels = torch.as_tensor(
                    np.stack([chunk_slice(close_labels_np, s,
                                           args.chunk_size, 0.0)
                              for s in starts]), dtype=torch.float32,
                    device=args.device)
                logits = head(head_features(batch))
                valid = ~batch['action_is_pad']
                bce = F.binary_cross_entropy_with_logits(
                    logits, labels,
                    pos_weight=torch.as_tensor(
                        close_pos_weight, dtype=torch.float32,
                        device=args.device),
                    reduction='none')
                mask_f = valid.to(bce.dtype)
                bce_loss = ((bce * mask_f).sum()
                            / mask_f.sum().clamp_min(1))
                loss = loss + args.close_head_weight * bce_loss
                with torch.no_grad():
                    probs = torch.sigmoid(logits)
                    pos_sel = valid & (labels > 0.5)
                    neg_sel = valid & (labels <= 0.5)
                    loss_dict['close_head_loss'] = float(
                        bce_loss.item())
                    loss_dict['close_head_p_pos'] = (
                        float(probs[pos_sel].mean().item())
                        if bool(pos_sel.any()) else None)
                    loss_dict['close_head_p_neg'] = (
                        float(probs[neg_sel].mean().item())
                        if bool(neg_sel.any()) else None)
            optimizer.zero_grad()
            loss.backward()
            clip_params = list(policy.parameters())
            if head is not None:
                clip_params += list(head.parameters())
            torch.nn.utils.clip_grad_norm_(clip_params,
                                           args.grad_clip_norm)
            optimizer.step()
            scheduler.step()
            step += 1
            window.append(loss.item())
            if step % args.log_every == 0 or step == 1:
                entry = {'step': step,
                         'loss': float(np.mean(window)),
                         'l1_loss': loss_dict.get('l1_loss'),
                         'l1_arm_loss': loss_dict.get('l1_arm_loss'),
                         'l1_gripper_loss': loss_dict.get(
                             'l1_gripper_loss'),
                         'l1_approach_loss': loss_dict.get(
                             'l1_approach_loss'),
                         'l1_postgrasp_loss': loss_dict.get(
                             'l1_postgrasp_loss'),
                         'kld_loss': loss_dict.get('kld_loss'),
                         'close_head_loss': loss_dict.get(
                             'close_head_loss'),
                         'close_head_p_pos': loss_dict.get(
                             'close_head_p_pos'),
                         'close_head_p_neg': loss_dict.get(
                             'close_head_p_neg'),
                         'lr': scheduler.get_last_lr()[0],
                         'elapsed_s': round(time.time() - start, 1)}
                log['history'].append(entry)
                print(json.dumps(entry), flush=True)
                window = []
            if args.save_every > 0 and step % args.save_every == 0:
                save_checkpoint(policy, preprocessor, postprocessor,
                                os.path.join(ckpt_root, f'step-{step:06d}'),
                                head=head,
                                theta_on=args.close_head_theta_on,
                                theta_off=args.close_head_theta_off)
            if step >= args.steps:
                done = True
                break

    final_dir = os.path.join(ckpt_root, f'step-{step:06d}')
    if not os.path.isdir(final_dir):
        save_checkpoint(policy, preprocessor, postprocessor, final_dir,
                        head=head, theta_on=args.close_head_theta_on,
                        theta_off=args.close_head_theta_off)
    log['total_steps'] = step
    log['wall_time_s'] = round(time.time() - start, 1)
    log['final_checkpoint'] = final_dir
    with open(os.path.join(args.output_dir, 'train_log.json'), 'w') as f:
        json.dump(log, f, indent=2)
    if manifest_path is not None:
        try:
            manifest = run_manifest.load_manifest(manifest_path)
            manifest['checkpoint_refs'] = [log['final_checkpoint']]
            manifest = run_manifest.finalize_run_manifest(
                manifest, ended_utc=datetime.now(timezone.utc).isoformat(),
                train_state='completed', train_log=log,
                train_log_ref='train_log.json')
            run_manifest.write_manifest(manifest_path, manifest)
        except Exception as exc:
            print(f'Warning: failed to finalize run_manifest.json: {exc}')
    print(json.dumps({'done': True, 'total_steps': step,
                      'wall_time_s': log['wall_time_s'],
                      'final_checkpoint': final_dir}))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
