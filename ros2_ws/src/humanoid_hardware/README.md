# humanoid_hardware

ヒューマノイドのハードウェア層パッケージの土台。
ヒューマノイド用シミュレーション土台の成果物で、設計は設計メモ
「4脚用・ヒューマノイド用シミュレーション土台の設計」（2026-12-04）§6 と
補足メモ「ヒューマノイド層の設計補足メモ」（2026-12-04）§3 にある。

現段階の構成（作業 H-2、作業 H-3）:

- `humanoid_hardware/profile.py`: `profiles/humanoid/default.yaml`（型式既定）
  の schema（コード既定値・層解決・検証）と、解決済み有効値の正規化ダンプ／
  ハッシュ（resolved_hash）。計算方式は既存機種（sim2real_drivers、
  so101_hardware、quadruped_hardware）の profile.py と同一で、ゴールデンは
  `test/test_profile.py` に固定する。
- `humanoid_hardware/balance.py`: バランスの状態量（重心位置・支持多角形・
  支持マージン）の定義と計算（H-3）。重心は URDF の inertial から、
  支持多角形は両足裏ポリゴン（foot_link の collision box の底面）の凸包から
  導出する。支持マージンは mini-quadruped の `stability_check` の符号規約
  （内側で正）を面支持へ拡張した参考指標で、合否の物差しにはしない。
  記録への接続は `docs/sim2real/recording_spec.md` §4.5。検証は
  `test/test_balance.py`（既知の姿勢での解析値との照合）。

値の位置づけ:

- 実機プロジェクトはまだないため、値はすべて設計値であり実測値ではない。
  幾何と質量配分は H-1 の URDF（humanoid_description）の設計値が出典で、
  質量は URDF の inertial を正とし、プロファイル側はその写しとして
  差し替え可能な形に置く（補足 §3）。テストでは URDF の inertial 合計と
  プロファイルの質量合計の一致も確認する。
- 較正値（関節ごとの direction / offset / min・max）はプロファイルに入れず、
  対の較正ファイル側に分ける原則を維持する（土台設計 §4.3）。較正ファイルの
  置き場はドライバ側の後続作業で用意する。
- 個体プロファイルは実機の較正値が揃う段階のもので、本パッケージでは
  まだ作らない。

ドライバ・mock・較正は後続作業で足す（quadruped_hardware の層分けに倣う）。
パラメータの正の置き場（プロファイルを正とするか、モデル側を正とするか）は
設計上の判断事項のため、本パッケージの雛形はどちらの案でも必要になる「写し」
として起こしてある。
