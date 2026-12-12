# quadruped_description

4脚ロボット（mini-quadruped の幾何）の URDF を ROS 2 Jazzy で使うためのパッケージ。
4脚用シミュレーション土台の最初の成果物（作業 Q-1）。
設計は `docs` 側ではなく、設計メモ「4脚用・ヒューマノイド用シミュレーション土台の設計」（2026-12-04）の §4.1 にある。

- `urdf/quadruped.urdf`: 脚テンプレート（2リンク＋配置）を4脚に展開した URDF。
- 起動: `ros2 launch quadruped_description display.launch.py`（robot_state_publisher だけ。/joint_states は歩容ノード側から来る）
- 検査: `test/test_urdf_geometry.py`（URDF の軸間距離検査。下記）

## 幾何の出典

値はすべて mini-quadruped リポジトリの一次情報で固定する（このパッケージで新たに決めた幾何値はない）。

| 項目 | 値 | 出典 |
|---|---|---|
| 上リンク長 L1（股軸→膝軸） | 0.050 m | `software/leg_ik.hpp`（FIXED） |
| 下リンク長 L2（膝軸→足先） | 0.060 m | `software/leg_ik.hpp`（FIXED） |
| 股ピッチ軸の配置 | x = ±0.045 m、y = ±0.036 m | `docs/FRAME_DESIGN.md`（設計目標） |
| 股軸の高さ | z = −0.050 m | `cad/assembly_check.py` の HIP_Z |
| デッキ寸法 | 0.116 × 0.078 m、積層 0.034 m（3＋28＋3） | `docs/FRAME_DESIGN.md` / `cad/make_parts.py` |
| リンク板の寸法 | 上: 幅 0.016・厚 0.005・軸の上 +0.008／下 −0.058、下: 幅 0.014・厚 0.005・+0.008／−0.074、足パッド付き | `cad/make_parts.py` の `_link` |
| リンク面のオフセット | 股軸面から外側へ 0.010 m | `cad/assembly_check.py` の LINK_Y_OFF |

基準フレームは CAD の組立検査と同じ（x 前方、y 左、z 上、原点は上面デッキ中心）とし、`base_link` をその原点に置く。

## 脚テンプレートと関節の規約

- 脚は「股ピッチ＋膝の2リンク＋取り付け位置」のテンプレートとし、4脚分を配置（股原点と外側オフセットの符号）だけで展開する。関節名は `<脚>_hip_pitch` / `<脚>_knee`（脚は fl / fr / rl / rr）。大型四脚（3自由度／脚）へは関節の追加（`<脚>_hip_abduction`）で吸収する想定で、本 URDF の構造は変えない。
- 関節角の向き: URDF の関節角 q は、mini-quadruped の `leg_ik.hpp` の角度 (a1, a2) に対して q_hip_pitch = −a1、q_knee = −a2 とする（CAD の `assembly_check.py` が部品配置で +y 軸まわりに −a1 回すのと同じ向き）。したがって膝は q_knee ≤ 0 の側に曲がる（elbow_sign = +1、膝は後ろ向き。FRAME_DESIGN で FIXED）。
- 膝の limit を [−π, 0] としているのはこの規約による。股ピッチは [−π/2, π/2]。
- limit の effort / velocity はモデルの名目値: effort 0.18 N·m は FRAME_DESIGN の MG90S ストールトルク 1.8 kg·cm（4.8 V、ASSUMED）の換算、velocity 8.7 rad/s は MG90S 級の公称値（ASSUMED 扱い）。**実機の運用上の位置 limit・方向・オフセットの正は較正ファイル側**（設計メモ §4.3、SO-101 の §6.3 の原則どおり）で、本 URDF の limit はモデルの包絡として置く。
- 慣性値は質量配分（FRAME_DESIGN の質量予算: 全体 300〜360 g、サーボ 13.4 g/個）からの見積もりで、形状は一様密度の箱近似。質量の確定は型式設計側（プロファイル Q-2）で行う。
- `imu_link` は `base_link` 原点に置いた暫定位置。実機の取り付け位置は mini-quadruped の `docs/POSTURE.md` で実測して記録する前提。

## 検査

mini-quadruped の CAD 側 `cad/check_dimensions.py` が見ている検査項目のうち、「リンク軸間距離が L1 / L2 と一致すること」を URDF にも掛ける:

- `test/test_urdf_geometry.py`: URDF をパースし、ゼロ姿勢の FK で hip→knee の距離 = L1、knee→足先 = L2 を全脚で確認する。あわせて股配置（±0.045 / ±0.036 / −0.050）と、リンク形状が軸間距離を覆うこと（check_dimensions.py の span 検査に相当）を見る。
- 実行: パッケージディレクトリで `python3 -m pytest -q`、または colcon test（`ament_cmake_pytest` で登録済み）。
- 歩行が成立するかどうかは新しい物差しになるため、本パッケージの確認には含めない。

干渉検査（作業 Q-8）: CAD 側 `cad/assembly_check.py` の残りの検査項目（足先配置と、歩容範囲での脚・リンク・デッキの干渉）を URDF へ掛ける道具は `tools/sim2real/check_quadruped_interference.py`。歩容範囲は歩容ノード（quadruped_gait）と同じ読み元・軌跡・IK で生成し、幾何は本 URDF を正とする。実行はリポジトリ直下で `python3 tools/sim2real/check_quadruped_interference.py`（終了コード 0 = 合格）。実行記録は `eval/quadruped_q8_interference_check.txt` に残す（ローカル記録、git 管理外）。
