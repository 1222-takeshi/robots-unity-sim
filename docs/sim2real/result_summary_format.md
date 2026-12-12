# 結果サマリ様式

2輪 PSim／LSim の第1段階「1-P1a（結果サマリ様式の統一と集計・比較の共通化）」で使う、評価結果の横断集計のための共通様式を定める。判定コアは各リポジトリに残し、共通化は入出力様式のみとする（S0 決定記録の論点3）。本書が様式の正本であり、記録仕様 v1 と同じ `docs/sim2real` 配下に置く。

- 確定：2026-12-06。基盤側の叩き台（version 0）をもとに、叩き台の未決事項6件を2輪側の 1-P1a 設計（diff-drive-robot 側）と読み合わせて決めた「1-P1a 結果サマリ様式『次のすり合わせ』決定記録」（2026-12-06。以下「決定記録」）の決定を反映した確定形である。
- 本様式は判定基準の変更・新設を含まない。判定は各ツールが既存の登録済み基準・物差しで出した結果の写しであり、様式側は合否の閾値を持たない。登録済み要件（R-08／R-10／R-20 等）の意味は変えない。
- 版管理は様式 JSON の `version` フィールド（整数）で行う。版は変更のたびに上げることを原則とし、少なくとも互換を壊す変更（項目・語彙の意味の変更、必須項目の追加等）では必ず上げる。既存の版で生成されたサマリの読み替えは変換器側で吸収し、過去のサマリは書き換えない。変更の手順は「どちらかの 担当 の提案 → 関係者の合意 → 決定記録への追記」とする。version 0 は叩き台（PoC で使用）、version 1 が本書による最初の確定版である。

## 1. 様式の全体形

結果サマリは「評価エントリー」の集まりとする。1エントリーは「1つの run に対する1つの評価（ツール実行）」に対応する。run そのものには判定を持たせない。理由は §8 の PoC で確認したとおり、同じ run の中に到達＝合格と地図化＝不合格のような異なる判定が同居しうるためであり、run 単位に潰すと表現できない。

既存の `index_runs.py`（run の台帳。判定は行わない）とは役割を分ける。台帳が「どの run があるか」を持ち、本様式が「各評価の結果がどうだったか」を持つ。両者は run_id でつながる。

```json
{
  "format": "result-summary",
  "version": 1,
  "status": "confirmed",
  "generated_at": "<生成時刻（ISO 8601）>",
  "generator": {"name": "<生成ツール名>", "version": "<版>"},
  "entries": [ { "run": {...}, "evaluation": {...}, "verdict": {...},
                 "metrics": {...}, "exit_code": null, "artifacts": [...] } ]
}
```

## 2. 項目定義

必須は最小限に絞る。2輪側の既存の結果ファイル（`arrival_result.json`、`eval_result.json` 等）からは、ツールの変更なしに変換器だけで全必須項目が埋まることを §8 で確認した。

### 2.1 run（対象の同定）

| 項目 | 必須 | 内容 |
|---|---|---|
| `run_id` | 必須 | run の識別子。記録仕様 v1 の run は meta の `run_id`。2輪側は当面ディレクトリ名（RUN_DIR 名）で代替し、マニフェスト整備後に `run_id`／`scenario.name`／`subject.git_sha`／`started_at` をマニフェストから供給する |
| `robot` | 必須 | 対象ロボット（例：`diffdrive`） |
| `repo` | 必須 | 記録の出所リポジトリ（`robots-unity-sim`／`diff-drive-robot`） |
| `mode` | 任意 | `sim`／`replay`／`real`／`mock` 等。記録側が明示している場合のみ書く（推測で埋めない） |
| `started_at` | 任意 | run の開始時刻（ISO 8601） |
| `scenario.name` | 必須（シナリオ実行の結果の場合） | シナリオ名（基盤側は scenario.yaml の `name`、2輪側は `setup.scenario` または scenario.txt） |
| `scenario.ref`／`scenario.hash` | 任意 | シナリオ定義への参照とそのハッシュ（基盤側 meta の `hashes.scenario` が前例） |
| `subject.git_sha` | 任意 | 被検証対象の版 |
| `subject.profile_unit`／`subject.profile_hash` | 任意 | 個体プロファイルの単位と解決ハッシュ（記録仕様 v1 の meta が前例） |
| `path` | 必須 | run ディレクトリへの参照（集計時点の置き場所） |

`robot`／`repo` は記録の出所から決まるため、マニフェストへの追加項目はなく、変換時に補う。

### 2.2 evaluation（評価の同定）

| 項目 | 必須 | 内容 |
|---|---|---|
| `kind` | 必須 | 評価の種類。`arrival`（到達）／`mapping`（地図化）／`odometry`（オドメトリ集計）／`localization`（測位集計）／`replay_compare`（再生照合）／`recording_quality`（記録品質）／`tf_check` 等。語彙の追加は様式の版で管理する |
| `tool.name`／`tool.repo` | 必須 | 判定したツールの名前と置き場所。判定コアは各リポジトリに残るため、様式はツールを特定できることだけを求める |
| `tool.version` | 任意 | 判定したツールの版。被検証対象の版（`run.subject.git_sha`）とは別のものとして区別する。既存の結果ファイルにツールの版が無い場合は省略する。マニフェスト整備後の記録では `phase_results` の版から埋める |
| `phase` | 任意 | フェーズの説明（例：到達は地図化と同一セッション、等。元の記録にあれば写す） |
| `pair.run_a`／`pair.run_b` | 比較系のみ必須 | 照合の組（`replay_compare` 等） |

kind `recording_quality` は語彙に予約するが、その metrics は未検証であり、具体化の扱いは §5・§9 に従う。

### 2.3 verdict（判定の記録）

| 項目 | 必須 | 内容 |
|---|---|---|
| `status` | 必須 | 共通の状態語彙への対応づけ結果（§3）。元の判定そのものではなく写しである |
| `scope` | 任意 | 判定の及ぶ範囲。例：測位集計の `main`（主基準のみで全体は保留）のような区別が必要な場合に書く |
| `source.file`／`source.field` | 必須 | 判定の出所（どのファイルのどのフィールドか）。集計結果を元の記録へ辿れることが必須条件 |
| `criterion_ref.document` | 任意 | その判定が依拠する登録済み基準・登録文書への参照（例：屋内測位基準の文書名）。**様式は基準の値を定義しない**。値が必要な場合は `embedded_values` に元の記録にあった物差しの値をそのまま写す（写しであり、様式側の定義ではない）。当面は null を許容し、マニフェスト整備後に登録文書名をマニフェスト経由で供給してよい（供給元の追加であり、様式の変更を要しない） |
| `criterion_ref.embedded_values` | 任意 | 元の結果ファイルに記録されていた物差しの値（例：verify_arrival の `criteria`） |
| `reasons` | 任意 | 元の記録にある理由の写し |

### 2.4 その他

| 項目 | 必須 | 内容 |
|---|---|---|
| `metrics` | 任意 | 評価の主要数値。kind ごとの推奨名を §5 に置く。名前は単位込み（例：`final_position_deviation_m`）で、値の意味は元のツールの定義に従う |
| `exit_code` | 任意 | ツールの終了コード（両トラック共通の規約 0＝合格、1＝不合格、2＝使用法・入力・環境のエラー）。補助情報であり、判定の正は結果 JSON の状態とする（終了コードを判定の両義の解消には使わない。例：verify_arrival の終了コード2は「使用法・環境エラー」と「計測無効」の両方を指す）。記録は、結果を出した実行の側（各トラックの run スクリプト／実行者）が行い、変換器が本項目へ写す。結果ファイルを持たないツール（check_tf／check_qos）は、第1段階では終了コードのみで対応づける（§3）。この対応づけは、終了コードの記録が始まった時点から適用する |
| `artifacts` | 必須 | 元の結果ファイルへの参照（1件以上）。サマリ単体で完結させず、必ず原典へ辿れる形にする |

## 3. 状態語彙と対応づけ

共通の状態語彙は次の5つとする（2輪側の棚卸しが挙げた「合格／不合格／計測無効／未判定／環境エラー」の必要性に対応する）。

| 共通 status | 意味 |
|---|---|
| `pass` | 元の判定が合格 |
| `fail` | 元の判定が不合格 |
| `invalid` | 計測無効（不合格とは分け、再実行を促す区分） |
| `unjudged` | 未判定（物差しが外部にある、または判定を持たない記録） |
| `error` | 環境・実行エラー（終了コード 2 に対応）、または結果 JSON の欠落（§7） |

既存ツールからの対応づけ：

| 出所 | 元の形 | 対応づけ |
|---|---|---|
| verify_arrival／verify_nav2（2輪） | `overall.ok`（真偽）、`overall.invalid`（件数） | `overall.invalid` が1以上 → `invalid`（`overall.ok` の値によらない）。`overall.ok` が真 かつ `overall.invalid` が 0 → `pass`。`overall.ok` が偽 かつ `overall.invalid` が 0 → `fail`。結果 JSON が無い、または `overall` が無い → `error`。`invalid` の件数は、status の決め方によらず `metrics.invalid` に必ず写す |
| eval_mapping／eval_odom（2輪） | `overall_pass`（真／偽／null） | 真→`pass`、偽→`fail`、null→`unjudged` |
| eval_localization（基盤） | `main_pass`（真偽）、`overall_pass` は副基準の数値未決定のため null（保留） | `main_pass` を `status` とし、`scope: "main"` を付け、全体が保留であることは元の `overall_status` の写しを `verdict` の備考として保持する |
| compare_runs（基盤） | 判定を持たない（差分の記録値のみ） | `unjudged`。ただし `stamp_axis.comparable` が偽（単一 stamp で照合不可）の場合は `invalid` |
| check_tf／check_qos（2輪） | 結果ファイルなし（標準出力と終了コードのみ） | 第1段階では終了コードのみで対応づける：0→`pass`、1→`fail`、2→`error`。終了コードの記録（§2.4）が始まった時点から適用し、それまでは集計対象にしない |

verify 系の対応づけは、案A（invalid 優先）の確定形である。2輪側の実コードでの確認により、計測無効の試行を含む run は verify_arrival の総合判定で `overall.ok` が偽かつ終了コード2になるため、「`overall.ok` が真 かつ `overall.invalid` が1以上」という組み合わせは生じない。仮に将来その組み合わせの記録が出た場合も、invalid を優先する上記の規則で一意に決まる。対応づけは元の判定そのものを変えるものではなく、共通 status への写しの規則である。プレイヤーのビルド条件（2輪側マニフェストの `player.scenario`／`player.commit` 等）は様式には載せず、マニフェスト側の記録に残し、サマリからは `run.path` 経由で辿れることで足りる。

## 4. 判定の持ち方（基準への参照）

- 様式は新しい合否基準を作らない。判定は各ツールが既存の登録済み基準・物差しで出した結果の写しであり、様式側は閾値を持たない。
- 基準への参照の前例は基盤側の `eval_localization.py` にある：結果 JSON に `criterion.document`（基準文書名）と基準値の写しを持ち、合格線が未決定の副基準は `threshold: null`、`pass: null`、全体は「保留」と記録する。本様式の `criterion_ref` はこの形に揃える。
- 登録済み要件（R-08／R-10／R-20 等）の意味は変えない。例えば再生照合（compare_runs）の結果に R-08 の物差し（固定刻み harness で3回ビット一致、DDS 再生で出力件数が参照の 99〜101%）を当てるかどうかは要件の運用の話であり、本様式は照合の記録値を `unjudged` として運ぶだけである。

## 5. kind ごとの推奨 metrics

| kind | 推奨名（元のツールの値の写し） |
|---|---|
| `arrival` | `successes`、`trials`、`contacts`、`invalid`、`min_successes_recorded`、（制約確認試行がある場合）`constraint_established` |
| `mapping` | `checks`（チェック項目ごとの真偽、そのまま）、`wall_reproduction`（壁ごとの再現率の内訳）、`wall_reproduction_min`（その最小値）、`targets`（対象ごとの再現率の内訳。各対象の `occupied`／`total`／`rate`）、`targets_rate_min`（対象ごとの `rate` の最小値） |
| `odometry` | `errors` の主要統計（位置・向きの max／RMS／final） |
| `localization` | `stops_count`、停止点の位置誤差 p95／最大、向き誤差 p95、`drift_growth_max_m_per_m`（副基準は測定値の記録まで） |
| `replay_compare` | `comparable`、`samples_compared`、`final_position_deviation_m`、`final_yaw_deviation_rad` |
| `recording_quality` | （未具体化）R-10 の品質記録の項目。quality*.json を含む run 記録の実例が得られた時点で、版管理の手続きにより具体化する。それまでは未検証の kind として扱い、様式確定の前提にしない |

`mapping` の再現率の最小値（`wall_reproduction_min`、`targets_rate_min`）は、内訳として写した元のツールの値から変換器が求める値であり、様式側の新しい物差しではない。再現率の内訳の名前は元のツール（eval_mapping）の値の名前に沿う：壁ごとの再現率は結果 JSON の `wall_reproduction`、対象ごとの再現率は `targets` の各対象の `rate` である。

## 6. 既存記録との対応表

| 既存形式 | 本様式での置き場 | 変換に要るもの |
|---|---|---|
| 2輪 `arrival_result.json` の `criteria` | `verdict.criterion_ref.embedded_values` | 変換器のみ（ツール変更なし） |
| 同 `setup.scenario`／scenario.txt | `run.scenario.name` | 同上 |
| 同 `setup.phase` | `evaluation.phase` | 同上 |
| 同 `overall`（ok／successes／trials／contacts／min_successes／invalid／reasons） | `verdict.status`（§3 の対応づけ）＋ `metrics` ＋ `verdict.reasons` | 同上 |
| 同 `constraint`（シナリオA） | `metrics.constraint_established`（詳細は原典参照） | 同上 |
| 2輪 `eval_result.json`（eval_mapping の `--out`）の `scenario`／`checks`／`overall_pass` | `run.scenario.name`／`metrics.checks`／`verdict.status` | 変換器のみ。ただしファイルが残るのは `--out` を付けた場合だけであり、集計対象の run では §7 の固定に従う |
| 2輪 eval_odom の結果 JSON（`--out` 時） | kind `odometry` として同型 | 同上 |
| 2輪 verify_nav2 の結果 JSON | verify_arrival と同系の対応づけ | 同上（棚上げ中のため対象に含めるかは2輪側の未決事項7に従属） |
| 2輪 check_tf／check_qos の標準出力 | 対応づけ先なし（結果ファイルがない） | 終了コードの記録が前提（§2.4・§3） |
| 2輪 RUN_DIR の同定情報（シナリオ・版・日時） | `run` の各項目 | 現状は分散しており揃わない。マニフェスト整備後にマニフェストから供給する（§2.1） |
| 基盤側 meta.json（記録仕様 v1） | `run` の同定（run_id／robot／mode／started_at／profile／git） | 既存の `index_runs.py` が抽出済みの形をそのまま使える |
| 基盤側 compare.json | kind `replay_compare` のエントリー | 変換器のみ |
| 基盤側 eval_localization の結果 JSON | kind `localization` のエントリー | 結果ファイルが残ることが前提。集計対象の run では §7 の固定に従う |

橋渡し（S0 論点2の決定）：bag で記録した run の評価出力も、本様式に落とすことで CSV 方式と同じ結果表に並ぶ。§8 の PoC では基盤側の compare 記録と2輪側の CSV 方式の結果を、同じ様式のエントリーとして並べられることを確認した。基盤側の compare 記録は kind `replay_compare` のエントリーとし、判定を持たないものは `unjudged`、`stamp_axis.comparable` が偽のものは `invalid` とする。比較系では `pair.run_a`／`pair.run_b` を必須とする。

## 7. 集計時の読み方（正本の決め方・欠落フェーズ・結果ファイルの固定）

### 正本の決め方

同一 run に同種の結果ファイルが複数ある場合、正本は次の優先順位で決める。

1. ランマニフェストの `phase_results` が指すファイル。
2. 固定名のファイル：固定命名規約の名前（到達＝`arrival_result.json`、地図化＝`mapping_result.json`、オドメトリ＝`odom_result.json`）、またはその run で固定名として実績のある名前そのもののファイル（例：`eval_result.json`）。連番等の派生名のファイル（例：`eval_result2.json`）より、固定名そのもののファイルを優先する。
3. 上記のいずれでも決まらない場合は正本を定めない。

正本以外の同種ファイルもエントリーとして残す（記録を落とさない）。ただし横断集計の数（合格数・対象 run 数等）には正本だけを数え、重複であることは `verdict.source.file` と `artifacts` から区別できる形にする。正本を定めない場合は、全件をエントリーとして残し、いずれも集計の数には入れない。本決め方は集計時の読み方の規則であり、過去の記録そのものは書き換えない。

### 結果ファイルを残す運用の固定範囲

固定の範囲は「横断集計の対象とする run・評価」とし、その具体形は「登録済みの計測フロー（正式検証・シナリオ計測）で実施する run の全フェーズ」とする。集計対象外のその場限りの試行・切り分け用の実行は縛らない。過去の run には遡及しない。

- 2輪側：対象は eval_mapping／eval_odom とし、実行時に `--out` を RUN_DIR 直下の固定名（`mapping_result.json`／`odom_result.json`）で指定することを運用規約として必須化する（コード変更ではなく運用規約）。verify 系は現行でも常時結果ファイルが残るため固定の対象外とする（様式への対応づけの対象ではある）。check_tf／check_qos は結果ファイル自体がないため固定の対象外とし、終了コードの記録（§2.4）の対象には含める。
- 基盤側：集計対象の run では、eval_localization 等の評価ツールが結果 JSON をファイルに残す運用を必須とする（`--out` の指定を run の手順に含める）。

### 欠落フェーズの扱い

- マニフェスト整備前は、結果 JSON が欠落したフェーズのエントリーは作らない（様式が `verdict.source.file` を必須とし、原典のないエントリーは作れないため）。
- マニフェスト整備後は、`phase_results` に記録されたフェーズについて結果 JSON が欠落している場合、`phase_results` を出所（`verdict.source`）とする `status`＝`error`（理由：結果 JSON の欠落）のエントリーを生成できる。`error` は不合格と混同しない区分として、集計でも分けて扱う。

## 8. PoC 試行の記録（叩き台 version 0 での試行）

様式の叩き台（version 0）への変換器（PoC 専用の試作スクリプト。正式ツールではない）を作り、手元の実記録へ適用した記録である。生成したサマリ JSON の全文は叩き台文書の付録にある。

| 対象 | 記録 | 生成エントリー |
|---|---|---|
| 基盤側 run | `20261128T060453Z_s01`、`20261128T060453Z_s01_offset` の meta.json＋scenario.yaml と、比較記録2件の compare.json | `replay_compare` 2件（いずれも `unjudged`。終端位置ずれ 0.0 m／0.1118 m は記録値の写し） |
| 2輪側 run（シナリオA＝obstacles） | `arrival_result.json`＋`eval_result.json`＋`eval_result2.json` | `arrival` 1件（`pass`、9／9、接触0）、`mapping` 2件（いずれも `fail`） |
| 2輪側 run（シナリオB＝house） | `arrival_result.json`＋`eval_result.json` | `arrival` 1件（`pass`、27／27、接触0）、`mapping` 1件（`pass`） |

要点：

- 2輪側は既存の結果ファイルだけで変換でき、判定ツールの変更は不要だった。「小さい追加」は変換器の追加で収まる見通しが立った。
- 基盤側は meta（run の同定・被検証対象の版・プロファイル）と scenario.yaml（シナリオ名）と compare.json から生成できた。run の同定情報は基盤側の方が揃っている。
- 同じ run の中で `arrival`＝`pass` と `mapping`＝`fail` が同居する実例（シナリオA の run）が確認でき、エントリー単位の設計（§1）の根拠になった。
- bag 方式（基盤側）と CSV 方式（2輪側）の結果が同じ様式に並ぶことを確認した。

PoC で見つけた不足（様式で不足する項目・実記録に無い項目）は次の7件であり、いずれも §9 の決定記録で扱いが決まっている：(1) 同一 run に同種の結果ファイルが複数ある場合の正本の決め方、(2) 過去の compare.json に `stamp_axis` がなく `comparable` が取れない（現行の compare_runs は出すため今後の記録では埋まる。過去記録は不明のまま運ぶことを様式側で許容する）、(3) 2輪側の run の同定情報（`started_at`、被検証対象の版、`mode`）が結果ファイル群に無い（マニフェスト整備後に供給する形で決まった。様式の任意項目はこの現状でも埋まる形にしてある）、(4) 結果ファイル自体が残っていない評価がある（§7 の固定で扱う）、(5) 記録品質（R-10）の結果が run ディレクトリに無く kind `recording_quality` を実例で検証できなかった（§5・§9 の扱い）、(6) 終了コードが結果ファイルに残らない（§2.4 の記録で扱う）、(7) `criterion_ref.document` が2輪側で特定できない（当面 null を許容し、値を写す `embedded_values` で追跡性を確保する。§2.3）。

## 9. 決定の経緯と残りの扱い

- 本様式の確定は、決定記録（2026-12-06）による。決定記録で決まった事項は：verify 系の invalid の扱い（案A。本書 §3）、同種の結果ファイルの正本の決め方（§7）、終了コードの記録の担当（§2.4）、kind `recording_quality` の具体化の時期（本節）、結果ファイルを残す運用の固定範囲（§7）、様式の置き場所と版管理（本書の冒頭）。あわせて、叩き台待ちだった4点（様式の項目名・構造、状態語彙の英語表記、横断集計が要求するラン識別キー、bag 記録 run の評価出力の落とし方）が叩き台どおりで確定した（2輪側設計の `not_judged` 表記は `unjudged` に、`criteria_ref` は `criterion_ref` に揃える）。
- kind `recording_quality` の具体化は、R-10 の品質記録（quality*.json）を含む run 記録の実例が基盤側で得られた時点で、本書 §5 の表へ版管理の手続きにより追加する。R-10 そのものの意味は変えない。
- 変換器の正式ツール化は、本様式の確定後に別途判断する（本書の範囲外）。
- 記録側の /clock の扱いは本様式の対象外であり、変更しない（S0 以来の未決のまま、記録仕様の改訂手順で扱う。本様式の決定はこの未決に依存しない）。
- 2輪側は対応づけ表の写しを自側の設計文書（diff-drive-robot `docs/psim-lsim-1p1a-design.md`）に保持し、正本と食い違う場合は本書を優先する。
