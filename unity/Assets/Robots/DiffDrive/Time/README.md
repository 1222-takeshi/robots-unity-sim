# DiffDrive simulation clock

`DiffDriveClockPublisher` は、Unity のシミュレーション時刻を `/clock`
（`rosgraph_msgs/Clock`）として ROS-TCP-Connector 経由で出す。

## 時刻の約束

| 項目 | 扱い |
|---|---|
| 時刻源 | `Time.fixedTimeAsDouble` |
| 開始値 | 通常の Play / アプリ開始時点で 0。原点は壁時計でも UNIX 時刻でもない |
| 周期 | `FixedUpdate` のたび。プロジェクトの Fixed Timestep は 0.005 s のため公称 200 Hz |
| 単調性 | `DiffDriveClockCore` が前回値未満を返さない |
| `/sim/reset` | **巻き戻さない**。`docs/sim_common/sim_reset.md` の約束どおり、リセット後も同じ時刻軸が続く |
| 無効化 → 再有効化 | 巻き戻さない。コンポーネントが生きている間、状態は保持される |
| Play / アプリの再開始 | 新しいコンポーネントと新しい物理時刻で 0 から始まる |
| 停止中 | コンポーネントが無効、または Unity が止まっている間は `/clock` も止まる |

描画フレームに複数の物理ステップがまとめて実行されることがあるため、ROS 側での到着間隔は
一定とは限らない。見るべき性質は、値が `Time.fixedTimeAsDouble` と同じ軸で単調に増えること。

## 使い方と確認

- シーン内に `DiffDriveClockPublisher` は 1 つだけ置く。F1 の負荷試験など、別の `/clock`
  publisher を同時に有効にしない。
- ROS 側は `/clock` を使う構成のときだけ `use_sim_time:=true` にする。publisher が無い /
  無効な状態で `use_sim_time:=true` にすると、ROS ノードの時計が 0 のまま進まない。
- Unity 側で物理時刻を header.stamp に使うコンポーネント（例: stampSource=PhysicsTime）と
  同じ軸になる。

実接続では次を確認する。

- `ros2 topic info -v /clock` で publisher 側 QoS を見る。公開契約の目標は
  reliable / volatile / keep_last depth 10。Unity 側は queue size 10 / latch false で登録するが、
  DDS 側 QoS は ROS-TCP-Endpoint の実装に依存するため採取して確かめる
- `ros2 topic echo /clock` で開始直後が 0 付近で、単調に増えるか見る
- `/sim/reset` の前後で時刻が戻らないか見る
- `use_sim_time:=true` のノードで `now()` が Unity の物理時刻に追随するか見る
