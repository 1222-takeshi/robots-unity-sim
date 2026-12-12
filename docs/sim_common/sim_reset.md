# /sim/reset（F3a）

全ロボット共通の「シミュレーションを初期状態に戻す」手順。トピック方式で、要求と応答を `seq` で対応づける。
Unity 側は `unity/Packages/com.robots.sim-common`、ROS 側は `ros2_ws/src/sim_common_bringup`。

## 1. API

| 項目 | 値 |
|---|---|
| 要求トピック | `/sim/reset_request`（呼ぶ側が publish、Unity が subscribe） |
| 応答トピック | `/sim/reset_done`（Unity が publish、呼ぶ側が subscribe） |
| メッセージ型 | 両方とも `std_msgs/msg/Header`（標準型で足りるので独自型は作らない） |
| QoS | reliable / volatile / keep_last。depth は要求・応答とも 10（1 以上であればよい） |

### 型の使い方（決定）

| 欄 | 要求 | 応答 |
|---|---|---|
| `frame_id` | 10 進の `seq`（uint32。先頭 0・符号・空白・小数は不正） | 要求と同じ `seq` |
| `stamp` | 呼ぶ側のクロックの現在時刻（参考。Unity は使わない） | **sim 時刻**: リセット後の最初の物理ステップの時刻（`Time.fixedTimeAsDouble + Time.fixedDeltaTime`） |

`Header` の `frame_id` に `seq` を入れるのは、`seq` と時刻を 1 つの標準型で運ぶため（ROS 2 の `Header` には `seq` 欄がない）。
独自の `.msg` を作ると Unity 側でメッセージ生成が要り、ロボットごとの ROS ワークスペースにも型が要る。

## 2. 手順（プロトコル）

1. 呼ぶ側が `seq` を決めて `/sim/reset_request` に送る。
2. 呼ぶ側は **2 秒（壁時計）** 待つ。応答がなければ **同じ `seq`** で再送する（上限は呼ぶ側で決める。ヘルパの既定は 5 回）。
3. Unity は `seq` ごとに冪等に扱う。
   - 新しい `seq`: 登録済みのリセット処理を順に実行し、終わったら `/sim/reset_done` に（同じ `seq`、sim 時刻の `stamp`）を送る。
   - 処理中の `seq`（再送）: 何もしない。終わったら 1 回応答が出る。
   - 完了済みの `seq`（再送）: リセットは **再実行しない**。記録した `stamp` で応答だけ出し直す（直近 64 件を覚える）。
   - 不正な `frame_id`: 警告を出して捨てる（応答なし）。
   - リセット処理が例外を投げた `seq`: 応答なし。呼ぶ側の再送で再実行される。
4. 呼ぶ側は、応答の `seq` が自分の `seq` と違うもの（前の要求の遅れた応答・再応答）を捨てる。
5. 呼ぶ側は、リセット後は **応答の `stamp` より前の `stamp` を持つデータを捨てる**（リセット前に作られて遅れて届いたセンサー値など）。等しい `stamp` は捨てない。

### 呼ぶ側の注意

- `seq` は呼び出しごとに +1 する。**初期値は乱数にする**（ヘルパの既定）。再起動した呼び出し側が 1 から始めると、Unity が覚えている完了済みの `seq` と衝突し、古い応答が返る。
- 要求は volatile なので、Unity が起動・接続する前に送ると消える。`wait_for_sim()` で Unity 側の購読・発行が見えるまで待つか、2 秒ごとの再送に任せる。
- ROS-TCP-Endpoint は Unity が `__subscribe` / `__publish` を送ってから ROS 側の購読者・発行者を作る。そのため 2 秒の再送が実際に効く場面がある。

## 3. 時刻（/clock と use_sim_time）

- `reset_done.stamp` は Unity の物理時刻（`Time.fixedTimeAsDouble`、Play 開始で 0、リセットでは **戻らない**）。センサーなどの `header.stamp` が同じ時刻源（SO-101 の `stampSource = PhysicsTime`、将来の `/clock`）であるときだけ、手順 5 の比較が成り立つ。WallClock の stamp とは比べられない。
- 呼ぶ側のタイムアウトは **壁時計**（`time.monotonic()`）。`use_sim_time:=true` で `/clock` が来ていなくても止まらない（ノードの時計は 0 のまま進まないが、ヘルパはそれに依存しない）。
- 要求の `stamp` はノードのクロックで付く。`use_sim_time:=true` なら `/clock` の時刻、`/clock` がなければ 0。Unity は見ないので影響しない。
- 現状 Unity は `/clock` を出していない（F1LoadTest のダミーのみ）。`/clock` を出すとき（F3）は `Time.fixedTimeAsDouble` と同じ値にすること。そうすると `use_sim_time:=true` のノードの `now()` と `reset_done.stamp` が同じ軸になる。

## 4. 使い方

### 4.1 Unity（ロボット側）

シーンに `SimResetService` を 1 つ置き、リセットしたい GameObject に `SimResetTarget` を継承したコンポーネントを付ける。

```csharp
using System.Collections;
using Robots.SimCommon;
using UnityEngine;

public class PendulumReset : SimResetTarget
{
    public Transform cart;
    public Vector3 home;
    public override IEnumerator OnReset()
    {
        // 位置・速度を戻す（ArticulationBody なら TeleportRoot と速度ゼロ化など）
        cart.position = home;
        yield return new WaitForFixedUpdate(); // 数フレームかかってもよい
    }
}
```

トピック名を変えたいときは `SimResetService` の `requestTopic` / `doneTopic`（既定は上の表）。

### 4.2 ROS（呼ぶ側）

CLI:

```bash
ros2 run sim_common_bringup sim_reset                  # 成功: JSON 1 行を出して終了コード 0
ros2 run sim_common_bringup sim_reset --timeout 2 --attempts 5 --ros-args -p use_sim_time:=true
# 終了コード 2 = 応答なし、3 = Unity 側が見えない
```

Python（倒立台車の制御ノードなど）:

```python
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from sim_common_bringup.sim_reset import SimResetClient, SimResetTimeout

class Pendulum(Node):
    def __init__(self):
        super().__init__('pendulum')
        self.reset_client = SimResetClient(self, timeout_s=2.0, max_attempts=5)
        self.create_subscription(Imu, '/imu', self.on_imu, 10)

    def on_imu(self, msg):
        if self.reset_client.is_stale(msg.header.stamp):   # リセット前のデータ
            return
        ...

    def reset_sim(self):
        # このノードを別のスレッド/executor が回しているなら spin=False
        result = self.reset_client.reset(spin=False)       # SimResetTimeout が出ることがある
        self.get_logger().info(f'reset seq={result.seq} stamp={result.stamp.sec}.{result.stamp.nanosec:09d} attempts={result.attempts}')
```

倒立台車は Humble 側（`ROS_DOMAIN_ID=10`、Unity の接続先 `127.0.0.1:10000`）。Unity 側を作る前に呼ぶ側を試すときは `ros2 run sim_common_bringup fake_sim_reset`（Unity と同じ規則の代役。`--ros-args -p drop_first:=1 -p delay_s:=2.5` で要求の消失・遅いリセットを模擬できる）。

## 5. 試験と合否基準

**この節の基準は試験を実行する前に決めた。結果を見て変えない。** 結果は PR 本文とレポートに書く。

### 5.1 ROS 内の試験（Humble / Jazzy の各コンテナ）

`pytest ros2_ws/src/sim_common_bringup/test/test_sim_reset_client.py`（相手は `fake_sim_reset`）。合格 = **全件 passed、failed・error が 0**（Humble と Jazzy の両方）。

| 試験 | 確かめること |
|---|---|
| `test_parse_seq` / `test_qos_depth_must_be_positive` / `test_stale_filter` / `test_seq_rollover_skips_to_one` | seq の読み書き、depth>=1、`stamp` が応答より前なら捨て等しければ残す、uint32 を超えたら 1 に戻る |
| `test_success_single_attempt` | 成功: 送信 1 回、seq 一致、Unity 相当の実行 1 回 |
| `test_timeout_then_resend_same_seq` | 最初の要求が消える → 0.5 s で同じ seq を再送 → attempts==2、実行 1 回 |
| `test_slow_reset_resend_is_ignored_while_in_progress` | 遅いリセット中の再送は無視され、実行 1 回で応答が届く |
| `test_no_response_raises_timeout_after_max_attempts` | 応答なしなら max_attempts 回送って `SimResetTimeout`（壁時計で約 timeout×回数） |
| `test_same_seq_twice_replays_same_stamp_without_reexecuting` | 同じ seq をさらに 2 回送る → 同じ seq・同じ stamp の応答が計 3 件、実行 1 回、再応答 2 回 |
| `test_late_answer_of_previous_seq_is_ignored` | 前の seq の再応答を次の reset が拾わない |
| `test_use_sim_time_*` | `use_sim_time:=true` で `/clock` なし → 時計 0 のままでも timeout は壁時計で動き、相手がいれば成功する。`/clock` があれば要求の stamp が `/clock` に従う |

### 5.2 Unity との E2E（Humble / Jazzy の各コンテナ × Unity 6000.0.85f1 batchmode）

Unity: `-batchmode -runTests -testPlatform PlayMode`（`SimResetE2ETests`、実際の ROS-TCP-Connector → ROS-TCP-Endpoint → ROS 2）。
Unity の各リセット処理にかける秒数は `SIMRESET_DELAYS=0,2.5,0`（実行 1・2・3 回目）。呼ぶ側は `test/e2e_driver.py`（`SimResetClient`、タイムアウト 2.0 s）。
合格 = 下の **すべて** を Humble と Jazzy の両方で満たす。

| 試験 | 合格条件 |
|---|---|
| S1 成功 | `reset()` が `attempts==1` で返り、応答の seq が要求と一致し、stamp > 0 |
| S2 タイムアウトして再送 | 実行 2 回目（2.5 s かかる）で `attempts>=2`、`elapsed_s >= 2.0`、応答の seq が要求と一致。Unity 側の `ignored >= 1`（処理中の再送が無視された） |
| S3 同じ seq を 2 回 | 3 回目の reset の seq をさらに 2 回送ると、同じ seq で stamp が最初の応答と **完全に同じ** 応答が 2 件返る。Unity 側の `replay >= 2` |
| S4 不正な frame_id（補助） | `"abc"` を送っても応答は 0 件、Unity 側の `rejected == 1` |
| 冪等（全体） | Unity の `executed == 3` かつ target の実行回数 `targetCount == 3`（要求・再送・再応答の合計は 3 を超えるが、実行は seq ごとに 1 回） |
| 完了 | Unity のテストが Passed、`finished == true` |

Unity の EditMode 試験（`SimResetCoreTests`）は **全件 Passed、Failed 0**。

Unity の batchmode が使えず E2E を実行できない場合は、その旨と理由を結果に書いたうえで、`fake_unity_client.py` 相当の擬似クライアントで 5.2 の S1〜S3 を行う（その場合の合否は「Unity 実機は未検証」と併記する）。

### 5.3 実行手順

`tools/sim_common/run_f3a_tests.sh`（`humble` / `jazzy`）。コンテナは専用に起動する（既存の `rus-ros-*` や runner のコンテナには触らない）。

### 5.4 実測結果（2026-11-02、基準は 5.1〜5.2 のまま）

| 試験 | Humble | Jazzy |
|---|---|---|
| 5.1 pytest（12 件） | 12 passed | 12 passed |
| Unity EditMode `SimResetCoreTests`（18 件） | 18 passed（Unity 6000.0.85f1） | 同左（Unity 側は distro に依存しない） |
| S1 成功 | attempts=1、elapsed 0.013 s、stamp 0.160 s | attempts=1、elapsed 0.017 s、stamp 0.190 s |
| S2 タイムアウトして再送 | attempts=2、elapsed 2.519 s | attempts=2、elapsed 2.514 s |
| S3 同じ seq を 2 回 | 同じ stamp の応答 2 件 | 同上 |
| S4 不正な frame_id | 応答 0 件、rejected=1 | 同上 |
| Unity 側の集計 | executed=3, targetCount=3, replay=2, ignored=1, rejected=1, Passed | 同左 |

Humble は Endpoint を 127.0.0.1:10100（ROS_DOMAIN_ID=110）、Jazzy は 127.0.0.1:10101（ROS_DOMAIN_ID=120）の専用コンテナで動かした。
