# com.robots.sim-common

ロボットに依存しない共通サービス。いまは F3a の `/sim/reset` だけ（仕様と使い方は `docs/sim_common/sim_reset.md`）。

- `Runtime/SimResetCore.cs` — seq の冪等判定（Unity に依存しない純粋なロジック。EditMode 試験あり）
- `Runtime/SimResetService.cs` — `/sim/reset_request` を受けて登録済みのリセット処理を順に実行し、`/sim/reset_done` を返す
- `Runtime/SimResetTarget.cs` — ロボットごとのリセット処理を差し込む基底クラス

ROS-TCP-Connector (v0.7.0) が必要（プロジェクトの `Packages/manifest.json` で入れる）。
