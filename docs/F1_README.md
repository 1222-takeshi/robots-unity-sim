# F1: Unity 6 + ROS-TCP-Connector ↔ Docker 内の ROS-TCP-Endpoint（Humble / Jazzy）

Mac（Apple silicon）の Unity 6 と、Docker Desktop 上の ROS 2 Humble / Jazzy（arm64）を ROS-TCP-Connector / ROS-TCP-Endpoint でつなぎ、疎通・RTT・負荷・再起動を確かめるための一式です。

## 固定した版
| もの | 版 |
|---|---|
| Unity | 6000.0.85f1（6000.0 LTS） |
| ROS-TCP-Endpoint | タグ `ROS2v0.7.0` = `main-ros2` の `54c1a64b6d`（Dockerfile でコミットを照合）。分岐②: `hijimasa/ROS-TCP-Endpoint` `6c683a32eb0454435391aa341b7cca2f4f5ae280` |
| ROS-TCP-Connector / Visualizations | `#v0.7.0`（`c27f00c6cf`）。分岐②: `hijimasa/ROS-TCP-Connector` `d85ed998cf7aaa8cf32b1a9e24097c04db9ff629` |
| URDF Importer | `#v0.5.2`（`90f353e435`） |
| ベースイメージ | `ros:humble-ros-base` / `ros:jazzy-ros-base` を digest で固定（各 Dockerfile） |
| Docker | Docker Desktop（Engine 20.10.22、Compose v2.15.1 で確認） |

## コンテナ
| サービス | Endpoint | Foxglove | ROS_DOMAIN_ID | ネットワーク | executor の既定 |
|---|---|---|---|---|---|
| ros-humble | 127.0.0.1:10000 | 127.0.0.1:8765 | 10 | humble_net | **st**（`HUMBLE_ENDPOINT_EXECUTOR`） |
| ros-jazzy | 127.0.0.1:10001 | 127.0.0.1:8766 | 20 | jazzy_net | **st**（`JAZZY_ENDPOINT_EXECUTOR`） |

- ポートは 127.0.0.1 だけで公開する。Humble と Jazzy はネットワークも ROS_DOMAIN_ID も分け、互いに通信させない。
- リポジトリのルートを `/robots-unity-sim`、`eval/` を `/eval` にマウントする。
- `docker/compose.fork.yaml`: 分岐②（hijimasa のフォークの Endpoint）。Unity 側の Connector も必ず同じフォークにそろえる。
- `docker/compose.ddr.yaml`: diff-drive-robot の `ros2_ws/src` を ros-jazzy の `/ddr_ws/src` にマウントする（`tools/mac/lib.sh` がパスのあるときだけ足す）。

### Endpoint の executor（`ENDPOINT_EXECUTOR` = mt / st / events）
- `docker/common/endpoint_exec.py` が、Endpoint のソースを変えずに executor だけを差し替えて起動する。mt は上流と同じ起動方法（`ros2 run ros_tcp_endpoint default_server_endpoint`）。mt / st / events 以外の値ではエラーで止まる。
- **Humble も Jazzy も st が既定**。Jazzy の rclpy 7.1.x の MultiThreadedExecutor は ROS→Unity が約 60Hz で頭打ちになる（rclpy #1452。修正 #1547 は Jazzy に未反映）。Humble の mt も、Mac では RTT の欠落と遅れが出た。
- Mac（2026-10-24）、擬似クライアント、RTT 3000 往復（上流の Connector と同じ書き方 split。括弧内は NoDelay あり）:

| 条件 | 欠落 | p50 | p95 | p99 |
|---|---|---|---|---|
| Jazzy mt | 約 80% | — | 約 1.3 s | — |
| Jazzy st | 0%（0%） | 2.36 ms（2.35 ms） | 3.08 ms（3.04 ms） | 3.56 ms（3.71 ms） |
| Humble mt（Jazzy 停止） | 7.1%（4.9%） | 28.3 ms（20.3 ms） | 101.8 ms（100.5 ms） | 146.8 ms（139.5 ms） |
| Humble st（Jazzy 停止） | 0%（0%） | 2.00 ms（1.95 ms） | 2.94 ms（2.95 ms） | 3.64 ms（3.59 ms） |
| Humble st（Jazzy も起動） | 0%（0%） | 1.94 ms（1.87 ms） | 3.23 ms（2.80 ms） | 3.95 ms（3.53 ms） |

- 上流のまま（mt）に戻すには、`HUMBLE_ENDPOINT_EXECUTOR=mt` か `JAZZY_ENDPOINT_EXECUTOR=mt` を付けてコンテナを作り直す（例 `docker compose -f docker/compose.yaml up -d --force-recreate ros-jazzy`）。`restart` では環境変数は変わらない。
- **st の注意（サービス）**: F1 と F3 のインターフェースはトピックだけではない。F3 の `/sim/reset` は Unity 側が実装するサービス（ROS→Unity のサービス呼び出し）になる。Endpoint はその応答をタイムアウトなしで待つ（`ros_tcp_endpoint/tcp_sender.py` の `send_unity_service_request`）。st では executor のスレッドが 1 本なので（Humble・Jazzy とも）、待っているあいだ ROS→Unity の転送がすべて止まり、応答が来ない場合（Unity の Stop や再接続）は Endpoint が戻らなくなるおそれがある。F3 では、`/sim/reset` をトピックにする、サービスを使うノードだけ別の executor にする、Endpoint にタイムアウトを付ける、のどれかにし、st で `/sim/reset` を連続で呼んでも `/cmd_vel` の転送が止まらないことを試験する。

## ファイル
| パス | 内容 |
|---|---|
| `docker/ros-humble/Dockerfile`, `docker/ros-jazzy/Dockerfile` | arm64。Endpoint を colcon ビルド、foxglove_bridge、teleop_twist_keyboard、xacro、robot_state_publisher、topic_tools。Jazzy は python3-serial、python3-yaml、tf2-tools、joint-state-publisher、liburdfdom-tools も |
| `docker/compose.yaml` | ros-humble / ros-jazzy。専用ネットワーク、接続しない healthcheck |
| `docker/common/entrypoint.sh` | foxglove_bridge と Endpoint を起動し、どちらかが落ちたらコンテナを終了 |
| `docker/common/endpoint_exec.py` | executor を差し替えて Endpoint を起動 |
| `docker/common/ros-env`, `healthcheck.sh` | `docker compose exec` 用の環境読み込み／`/proc/net/tcp` で LISTEN だけを見る healthcheck |
| `unity/Assets/Scripts/F1/*.cs` | `UnityPingPublisher`（/unity_ping 1Hz）、`CmdVelSubscriber`（/cmd_vel、10 秒窓の件数）、`F1Config`（接続先、起動引数）、`F1RttProbe`、`F1LoadTest`、`F1Time` |
| `unity/Assets/Editor/F1/F1ProjectSetup.cs` | batchmode/メニュー: Configure（ROS2 define、Input=Both、runInBackground、Fixed Timestep 0.005）、BuildScenes、BuildMacPlayer |
| `tools/fake_unity_client.py` | 擬似 Unity クライアント（Endpoint の TCP プロトコルを実装。ping/cmd_vel/RTT、Connector の書き方と NoDelay を再現） |
| `tools/ros_topic_stats.py` | トピックの件数・周期を JSON で出す（AC-F1-4） |
| `tools/mac/*.sh`, `*.py`, `manifest.f1*.json` | Mac 用のスクリプト（下の手順） |
| `eval/` | 試験結果（git の対象外。`README.md` と `.gitkeep` だけ追跡） |

## 手順（Mac）
前提: Docker Desktop が起動している。Unity Hub に Unity 6000.0.85f1（Apple silicon、Mac Build Support）が入り、Personal ライセンスが有効。結果は `eval/<run_id>/` に出る（`eval/.current_run`）。

| # | コマンド／操作 | 内容 |
|---|---|---|
| 1-2 | `tools/mac/00_check.sh` | 読み取りだけ: arm64、macOS、Docker の版とメモリ、ディスク、git、Unity Hub/エディタ、python3 |
| 1-3 | `tools/mac/05_install_hub.sh` | Unity Hub がないときだけ（`brew install --cask unity-hub`） |
| 1-6 | `tools/mac/10_docker.sh` | build → up → healthy 待ち → arm64・ポート・distro 間の隔離・rosbag → 擬似クライアントで ping/cmd_vel/RTT（Unity なしで ROS 側を確かめる）→ `15_pico_port_check.sh` → 再起動 |
| 2-0 | `tools/mac/18_batchmode_license.sh` | Personal ライセンスで batchmode が使えるか（エディタは閉じておく） |
| 2-1 | `tools/mac/20_unity_project.sh` | プロジェクト作成 → manifest に固定版をマージ → Configure → BuildScenes。コンパイルエラー（AC-F1-6）、Input=Both、Fixed Timestep 0.005（違えば FAIL）を確かめる |
| 2-2 | Unity Hub で `unity/` を開く | Console の赤いエラーが 0 件か（Obsolete 警告は件数だけ記録） |
| 2-3 | Unity の設定を確認 | Robotics > ROS Settings の Protocol が ROS2、ROS IP 127.0.0.1。Interaction Mode = No Throttling。Active Input Handling = Both |
| 2-4 | `tools/mac/30_f1_humble.sh --prepare` → `F1Test_Humble` を Play → `tools/mac/30_f1_humble.sh` → Stop | AC-F1-1〜6（Humble）。`--prepare` は毎回コンテナを作り直し、executor が st でなければ FAIL。Play 中はほかの操作をしない |
| 2-5 | `tools/mac/31_f1_jazzy.sh --prepare` → `F1Test_Jazzy` を Play → `tools/mac/31_f1_jazzy.sh` → Stop | AC-F1-1〜4、6（Jazzy、再起動は省く）。`--prepare` は毎回コンテナを作り直し、executor が st でなければ FAIL |
| 2-5b | （任意）`JAZZY_ENDPOINT_EXECUTOR=mt F1_JAZZY_EXPECT_EXECUTOR=mt tools/mac/31_f1_jazzy.sh --prepare` → Play → `F1_TAG=30_f1_jazzy_mt F1_JAZZY_EXPECT_EXECUTOR=mt tools/mac/31_f1_jazzy.sh --skip-load` | mt との比較。判定には使わない。終わったら `31_f1_jazzy.sh --prepare` で st に戻す |
| 2-6 | `tools/mac/40_collect.sh` | ログ、版（Unity、manifest、packages-lock、Endpoint のコミット、イメージ、executor）を集め、`f1_result_summary.md` に判定を出す |
| 2-8 | （任意）`tools/mac/50_player.sh` | batchmode でプレーヤーをビルドし、GUI なしで AC-F1-1/2 |
| 2-9 | `git add unity/Assets unity/Packages unity/ProjectSettings` → コミット → push | `F1_VERDICT: PASS` を確かめてから。`unity/Assets` の全ファイルとフォルダの `.meta` も一緒にコミットし、Library・Temp・Logs・UserSettings・obj・Builds は入れない |

- 試し直すたびに Endpoint を再起動する（`--prepare`。Endpoint）。
- **run_id の方針**: `eval/<run_id>/` の summary は追記式なので、1 つの run_id は 1 回の通し試験（20 → 30 → 31 → 40）だけに使う。やり直すときは新しい run_id にする（`F1_RUN_ID=$(date +%Y%m%d-%H%M)_simbase_f1` を付けるか、`rm eval/.current_run`）。`40_collect.sh` は集計済みの run_id では上書きせずに止まり、`30_f1.sh` も AC の結果が既にある run_id では止まる。`F1_VERDICT: PASS` は、Humble と Jazzy の AC-F1-1/2/6、`fixed_timestep`（0.005）、実行中コンテナの executor がどちらも st、がそろったときだけ出る。
- **Play 中に擬似クライアントや nc で同じポート（10000/10001）に接続しない**。2本目の接続で Endpoint の送信先が切り替わり、Unity に `/cmd_vel` が届かなくなる。

## 作業ツリー
- Unity エディタで開くのは `~/workspace/robots-unity-sim`（main の作業ツリー）だけにする。Unity の Library とプロジェクトのロックを 1 か所にするため。
- ほかのブランチのファイルを編集するときは `git worktree add ~/workspace/robots-unity-sim-<名前> -b <ブランチ> origin/main` を使う（Unity では開かない）。
- 大きなファイルの push が HTTP 400 で失敗したら `git -c http.postBuffer=524288000 push ...` で push し直す。

## 合否基準（Humble と Jazzy の両方が合格したら F1 完了）
| AC | 判定 | 合格基準 | 分岐の判定に使うか |
|---|---|---|---|
| AC-F1-1 | `ros2 topic echo /unity_ping --once` を最大5回 | 10 秒以内に受信、連番が増える | 使う |
| AC-F1-2 | `ros2 topic pub -r 10 /cmd_vel ...` を 15 秒 | x=0.100、z=0.500。10 秒間の受信 95 件以上 | 使う |
| AC-F1-3 | relay `/f1/rtt_ping → /f1/rtt_pong` を 70 秒 | p50 ≤ 5ms、p95 ≤ 10ms（暫定） | 使わない（記録。Unity の Connector は NoDelay なしなので、Nagle の影響で落ちる可能性がある。実測して記録する） |
| AC-F1-4 | `/clock` 200Hz、`/imu`・`/joint_states` 100Hz、ROS→Unity 2本 100Hz を 60 秒 | 周期 ±5%、欠落 ≤ 0.5% | 使わない（記録） |
| AC-F1-5 | Play 中に `docker compose restart ros-humble` | 10 秒以内に通信が戻る | 使わない（記録） |
| AC-F1-6 | batchmode のログ（2-1）と試験中の Unity のログ | Obsolete 警告以外のコンパイルエラー 0 件 | 使う |

`40_collect.sh` は、Humble と Jazzy の `30_f1_<distro>.summary.txt` に AC-F1-1/2/6 の PASS 行がそろい、`20_unity_project.summary.txt` に AC-F1-6 の PASS 行があるときだけ `F1_VERDICT: PASS` と書く。ファイルや行が欠けていれば未実施として FAIL にする。

## 失敗したときの分岐（①→⑤の順。判定は AC-F1-1/2/6）
| 段 | 切り替え方 |
|---|---|
| ① 上流（既定） | Endpoint と Connector のソースは上流のまま、executor は st（`HUMBLE_ENDPOINT_EXECUTOR` / `JAZZY_ENDPOINT_EXECUTOR` の既定。mt に戻す方法は「Endpoint の executor」） |
| ② hijimasa のフォーク | `export F1_VARIANT=fork` → `10_docker.sh`（compose.fork.yaml で再ビルド）→ `20_unity_project.sh`（manifest.f1.fork.json）→ 2-2〜2-5 |
| ③ 取り込んで修正 | `Library/PackageCache` の Connector を `Packages/` にコピーして直す（例 `TcpClient.NoDelay`）。Endpoint 側なら Dockerfile でパッチ |
| ④ Unity 2022.3 LTS | `UNITY=<2022.3 のパス>` で `20_unity_project.sh` を別フォルダに |
| ⑤ 方式の変更 | — |

- F3 以降は NoDelay 対策の入った Connector を使う。上流の Connector は `TcpClient.NoDelay` を設定しない。Linux x86_64 の mt で測った擬似クライアントの値は、NoDelay なしで Humble p95 約 47 ms、NoDelay ありで約 2.5 ms。Mac の st の擬似クライアントでは、NoDelay なしでも p95 約 3 ms（上の表）。Unity の Connector での値は AC-F1-3 で測る。
- Humble と Jazzy で結果が違えば、成功した側で先へ進み、失敗した側だけ次の段へ。

## batchmode が使えない場合（2-1 を GUI で行う）
1. Unity Hub > Projects > New project（3D）で、場所 `~/workspace/robots-unity-sim`、名前 `unity`（フォルダがあれば一時名で作り、`ProjectSettings/` と `Packages/` を `unity/` に移す）。
2. `python3 tools/mac/merge_manifest.py unity/Packages/manifest.json tools/mac/manifest.f1.json`（フォークなら `manifest.f1.fork.json`）。
3. エディタでメニュー **Robots > F1 > 1. Configure project** → **2. Build F1 test scenes**。以降は 2-2 から。

## 接続先の切り替え
- 既定はシーンの F1Config の `target`（Humble=10000 / Jazzy=10001）。Play 開始時に `ROSConnection` の IP とポートを上書きする。
- 一時的に変えるときは F1Config の `rosPortOverride`（0 以外で優先）と `rosIP`。
- プレーヤーでは起動引数: `-rosIP 127.0.0.1 -rosPort 10001 -f1Distro jazzy -f1QuitAfter 300 -f1EvalDir <eval/run_id>`。

## 検証の状況
- Linux x86_64 の検証環境（Docker なし）: Endpoint（Humble/Jazzy、上流とフォーク）と擬似クライアントの双方向疎通、`/cmd_vel` 10Hz で 10 秒窓 95 件以上、RTT（Humble: 上流の書き方 p95 46.5ms、NoDelay で p95 2.5ms）、2本目の接続による乗っ取り、C# スクリプトの型チェック、compose の構文。
- Mac: `10_docker.sh` は合格（Humble・Jazzy とも F1pre-1/2 PASS）。Jazzy の st は上の数値。
- Unity での確認（コンパイル、batchmode、プレーヤー）は F1 の試験で行う。
