# SO-101 VLA-0：SmolVLA の依存解決と疎通確認の記録

この文書は、段階4（VLA）準備の VLA-0 として、GPU 用 venv へ
SmolVLA の依存を導入し、配布 base の取得と最小推論（順伝播）までを
通したときの手順と結果を記録したものである。学習・評価の本実施は
含まない。実施は別途行う。

関連する記録（freeze の差分・確認スクリプト）はこの公開リポジトリには含めない。

## 対象環境

- GPU ワークステーション（NVIDIA GB10、統合メモリ 128 GB）
- venv: `~/so101_lerobot_gpu_venv`
  - 導入前: torch 2.14.1+cu130、torchvision 0.29.1+cu130、
    lerobot 0.7.0、huggingface_hub 2.5.0、safetensors 0.8.0
  - transformers / accelerate / num2words は未導入だった

## 依存導入の手順

LeRobot 0.7.0 の `smolvla` extra の要求は、配布メタデータで
`transformers>=5.22.0,<5.23.0`、`num2words>=0.5.14,<0.6.0`、
`accelerate>=1.14.0,<2.0.0` と確認した。

既存環境を壊さないため、保護対象の lerobot / torch / torchvision を
導入前の版で明示的に固定し、あわせて `--dry-run` で解決結果を
先に確認してから導入した。

```bash
~/so101_lerobot_gpu_venv/bin/pip install \
  'transformers>=5.22,<5.23' 'accelerate>=1.14,<2' \
  'num2words>=0.5.14,<0.6' \
  'lerobot==0.7.0' 'torch==2.14.1+cu130' 'torchvision==0.29.1+cu130'
```

結果として既存パッケージの変更・削除は 0 件で、追加は次の 18 件。

```text
Pygments==2.21.0
accelerate==1.16.0
annotated-doc==0.0.7
annotated-types==0.8.0
docopt==0.6.2
markdown-it-py==4.3.0
mdurl==0.1.2
num2words==0.5.14
psutil==7.2.2
pydantic==2.14.4
pydantic_core==2.50.5
regex==2026.12.2
rich==15.0.0
shellingham==1.5.4
tokenizers==0.23.3
transformers==5.22.2
typer==0.29.3
typing-inspection==0.4.5
```

注意:

- GPU ワークステーション から PyPI と Hugging Face Hub への既定接続で TCP 接続待ちが
  発生した。名前解決を IPv4 に限定すると通る。Hub のダウンロードでは
  Xet を無効化した（`HF_HUB_DISABLE_XET=1`）。
- `pip check` は `nvidia-cusparselt-cu13==0.8.1` のプラットフォーム
  非対応を報告するが、導入前から存在し版も同じもので、今回の導入に
  よるものではない。

## 配布 base の取得（リビジョン固定）

`HfApi.model_info` で main のコミットを確認し、そのリビジョンを
明示して `snapshot_download` で取得した。公開ファイルのため認証なしで
取得できた。バックボーンは base の設定が参照する
`HuggingFaceTB/SmolVLM2-500M-Video-Instruct` で、読み込み時に
固定スナップショットを指定した。

| モデル | コミット |
| --- | --- |
| `lerobot/smolvla_base` | `5e8d12a6e2975b0e5e5fce7c8caf47c371d257b6` |
| `HuggingFaceTB/SmolVLM2-500M-Video-Instruct` | `4cde9d208e19519c36917aa170fffc7e381aa0ad` |

## 疎通確認の結果

確認スクリプト（GPU ワークステーションの `check_smolvla_minimal.py`）で
次を確認し、再実行でも同じ結果を再現した。

- `SmolVLAPolicy` の import: 成功
- 最小推論: base の設定どおりカメラ3視点（各 3×256×256 のゼロ画像）、
  状態 6 次元、タスク文「赤色のブロックを赤色の置き場へ運ぶ」を入力し、
  CUDA 上・eval モード・`torch.no_grad()` で `predict_action_chunk` を
  1 回実行。出力形状は `[1, 50, 6]` で、全値が有限だった。
  前後処理は base 同梱の設定と正規化統計を LeRobot 標準ローダーで
  読み込んだ。

| 項目 | 実測 |
| --- | --- |
| ロード時間（ダウンロードを除く） | 約 1.9 秒 |
| 推論 1 回（前後処理と CUDA 同期を含む） | 約 0.6〜0.9 秒 |
| 推論直前の PyTorch CUDA 割り当て | 926,235,136 bytes |
| 推論区間の PyTorch CUDA 割り当てピーク | 995,289,088 bytes（約 949 MiB） |
| システム MemAvailable の変化（推論前後） | 約 −3.5 GB（他プロセスやページキャッシュの影響を含む） |

Transformers は LeRobot 内部の `torch_dtype` 引数について非推奨警告を
出すが、ロードは成功した。

## 既存環境への影響確認

導入前後で次を確認し、いずれも従来どおりだった。

- `ACTPolicy` の import: 成功
- ACT のダミーバッチ順伝播（CUDA、バッチサイズ 1、ResNet バックボーン
  付き、ランダム初期化）: 損失が有限値
- プロジェクト側の `so101_rl_env.act_common`、`train_act`、`eval_act`
  の import: 成功

## 未確認事項

実カメラ・実状態での動作、日本語指示の意味理解、学習・評価の成績は
未確認で、後続の段階（VLA-1 以降）で扱う。
