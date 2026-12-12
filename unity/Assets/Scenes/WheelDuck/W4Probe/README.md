# W4Probe（掴み方式の探査ベンチ）

ホイールダック風統合シナリオの不足分 W4（Unity 物理で SO-101 の掴みが
どの方式で成立するかの切り分け）で使った最小ベンチ。統合シーン本体では
なく、探査を再現するための資産である。

- シーン：`Assets/Scenes/WheelDuck/WheelDuck_W4Probe.unity`
  （統合シーンと同じ高さ関係：アーム台座上面 = デッキ上面 0.0536 m、床面 y=0）
- 構築と実行：`Assets/Editor/WheelDuckW4Probe/W4ProbeSceneBuilder.cs`
  （メニュー `WheelDuck/Build W4 Probe And Run`。シーンを組み立てて Play へ
  入り、ランナーが結果 JSON と done ファイルを書いたら終了する）
- 実行役：`W4ProbeRunner.cs`
  （方式 A 摩擦のみ／A2 顎パッド／B1 近接時の FixedJoint 接続／
  B2 キネマティック追従／C ハイブリッドを、対象物 5 種で回す。
  掴み成立の読みは模倣学習側の既存定義＝対象物中心が TCP から
  0.03 m 以内を流用したもので、合否テストではない）

探査の結論は B1（近接時の FixedJoint 接続）の採用で、統合シーン側の
掴みは W2＋W3 で B1 により接続済み。方式別の実測と不採用の理由は
W4 探査の結果メモ（2026-12-04）に残る。
