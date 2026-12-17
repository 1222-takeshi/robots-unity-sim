# robots-unity-sim（日本語）

English: [../README.md](../README.md) · ライセンス: [MIT](../LICENSE)（自作コードのみ。第三者資材は [THIRD_PARTY_NOTICES.md](../THIRD_PARTY_NOTICES.md)）

小型ロボット向けのシミュレーション作業用リポジトリです。物理・描画は **Unity 6**、制御側は Docker 内の **ROS 2**（Humble / Jazzy）で、ROS-TCP-Connector / ROS-TCP-Endpoint でつなぎます。周辺の ROS 2 パッケージ、記録・再生・評価のツールも含みます。個人の趣味のプロジェクトで、インターフェースは予告なく変わります。

## 構成

| パス | 内容 |
|---|---|
| `unity/` | Unity 6 プロジェクト（エディタ `6000.0.85f1`）。`Assets/Robots/` に SO101（6 軸アーム）、DiffDrive（2 輪車両）、InvertedPendulum（倒立二輪）、Quadruped、WheelDuck |
| `unity/Packages/com.robots.sim-common/` | 共通のローカルパッケージ（`/sim/reset` など） |
| `ros2_ws/src/` | ROS 2 パッケージ（SO-101 の記述・MoveIt 設定・ドライバ・強化学習／模倣学習環境、4 脚・ヒューマノイド、記録／再生／評価 `sim2real_*`） |
| `docker/` | ROS 2 Humble / Jazzy のイメージ（linux/arm64）と `compose.yaml` |
| `tools/` | 補助スクリプト（`tools/mac/` は macOS 用、`tools/sim2real/` は記録・再生・評価、`tools/ci/` は CI 用） |
| `docs/` | 設計・仕様・手順（[F1 セットアップ](F1_README.md)、[SO-101](so101/)、[sim-to-real](sim2real/)） |
| `profiles/`, `object_definitions/` | 個体プロファイルと対象物の定義 |

ROS 2 パッケージとプロファイル

- `humanoid_description`, `humanoid_gait`, `humanoid_hardware`
- `quadruped_description`, `quadruped_gait`, `quadruped_hardware`
- `sim2real_bringup`, `sim2real_drivers`, `sim_common_bringup`
- `so101_description`, `so101_eval`, `so101_hardware`, `so101_joint_commander`, `so101_moveit_config`, `so101_rl_env`, `so101_trajectory_bridge`, `so101_unity_bringup`
- `profiles/diffdrive/default.yaml`, `profiles/humanoid/default.yaml`, `profiles/quadruped/default.yaml`, `profiles/so101/candidate-stiffness40000.yaml`, `profiles/so101/default.yaml`

## 確認できていること／いないこと

結果の合否は、実行前に固定した基準で記録しています（未達は未達のまま残しています）。

- **シミュレーションで測定済み:** Apple Silicon 上の Unity ↔ ROS 2 疎通（往復時間・メッセージ周期。[F1_README.md](F1_README.md)）、2 輪車両の記録 → 再生 → 照合。
- **mock のみで確認:** SO-101 の MoveIt 2 の計画・実行は `mode:=mock`（STS3215 のレジスタ再現）経由で、Unity 経由ではありません。Unity 上での見た目の実行は未確認です（[moveit_verification.md](so101/moveit_verification.md)）。
  隔離した mock 環境では、SO-101 MoveIt の検証ツールに `--stop-contract` を明示すると、[軌道の受け口](so101/moveit_interface.md)へ軌道を直接送信します。このオプションには有限の正の `--result-wait-s` が必須です。
- **強化学習・模倣学習:** シミュレーションのみの小規模な実験です。不合格の結果も記録しています（例: 到達課題の最初の PPO は 90% の合格線に対し 77%。[rl_training.md](so101/rl_training.md)）。
- **4 脚・ヒューマノイド:** 単体テストと Unity エディタのテストのみ。実機はありません。
- **実機は未確認:** SO-101 の `mode:=real` は**実機で動かしていません**。残りの確認項目は [real_hardware.md](so101/real_hardware.md) にあります。
- Unity の EditMode テストはありますが、有効な Unity ライセンスが必要なため CI では回していません。ここでの動作は未確認です。

## 必要なもの

- Unity Hub と Unity **6000.0.85f1**（`unity/ProjectSettings/ProjectVersion.txt`）。`tools/mac/` の Unity 用スクリプトは Apple Silicon の macOS 向けです。
- Docker（Compose v2）。イメージは `linux/arm64` 固定で、x86_64 ホストでは QEMU か Dockerfile の変更が要ります。
- ROS 2 はコンテナ内にあるため、ホストへの導入は不要です。
- 単体テスト用に Python 3.12 と `pytest`・`pyyaml`・`numpy`。

## クイックスタート

```bash
git clone <このリポジトリ> robots-unity-sim && cd robots-unity-sim

# 1. ROS 2 側（Humble は :10000、Jazzy は :10001、ループバックのみ）
docker compose -f docker/compose.yaml build
docker compose -f docker/compose.yaml up -d
docker compose -f docker/compose.yaml exec ros-jazzy ros-env ros2 topic list

# 2. Unity 側: Unity Hub で `unity/` を開く（6000.0.85f1）。
#    Robotics > ROS Settings で Protocol=ROS2、ROS IP=127.0.0.1、Port=10001（Jazzy）または 10000（Humble）。
#    Assets/Scenes/F1/F1Test_Jazzy.unity や Assets/Robots/DiffDrive/Scenes/DiffDrive.unity を開いて Play。
```

疎通確認の手順と合格基準は [F1_README.md](F1_README.md)、SO-101 の詳細（トピック、MoveIt、mock/real）は [so101/runtime.md](so101/runtime.md) と [so101/real_hardware.md](so101/real_hardware.md) を参照してください。

## 単体テスト（ROS も Unity も不要）

手順は英語版 README の「Running the unit tests」と同じです（git のチェックアウト内で実行してください）。GitHub Actions（`.github/workflows/ci.yml`、ホスト型ランナーのみ）でも同じものを回しています。

## 既知の問題

- `tools/sim2real/test_object_definition_compat.py` の `test_current_path_colors_match_render_palette` は、既知の失敗があるため CI から除外しています（英語版 README の deselect を参照）。
- 一部のドキュメントとコードのコメントは、このリポジトリに含まれない設計メモ・実験記録・別リポジトリ（`diff-drive-robot`、`inverted_pendulum`、`mini-quadruped`）を参照しています。
- `docs/` の多くは作業メモで、整えた手引きではありません。

## 第三者の資材

SO-101 の URDF・メッシュ（Apache-2.0）と Poly Haven のモデル・HDRI（CC0）の出典は [THIRD_PARTY_NOTICES.md](../THIRD_PARTY_NOTICES.md) を参照してください。
