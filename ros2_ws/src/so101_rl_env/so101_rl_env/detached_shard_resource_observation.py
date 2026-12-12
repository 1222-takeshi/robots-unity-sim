"""計画順の再開照合を、実行記録と状態ファイルから得た資源観測と突き合わせる。"""

from .detached_resource_observation import detached_resource_observation
from .shard_resource_observation import _cross_observation
from .shard_resume_plan import shard_resume_plan

SCHEMA_VERSION = 1


def detached_shard_resource_observation(
    *, expected_item_ids, plan_identity, shards, completions,
    require_item_order, verify_output, concurrency, render_backend,
    resource_samples, attempts, state_files
):
    """再開照合と資源観測をつなぎ、食い違いと実体の生観測を返す。

    期待シャードは再開照合の計画順から導く。試行は output_dir、状態
    ファイルは path を指定し、detached_state と bytes の申告は受けない。
    実行状態、バイト数と指紋の観測は detached_resource_observation に
    任せる。計画外の試行と状態ファイルは拒否し、計画外の完了記録は
    再開照合の結果に列挙する。

    outcome、resource_samples、completions、verify_output の結果、
    output_dir と試行の対応は呼び出し側の申告で、真正性は証明しない。
    verify_output が呼ばれる場合は、デタッチ観測前の再開計画中に行われる。
    後の読み取りや検証が失敗しても、その副作用は残る。
    観測全体の原子性や巻き戻しは無い。状態ファイルを
    読み、次に status が起動ロックを調べ、その後で資源報告が値を検証
    する。計画外の記録でも拒否より前に読み取りやロックの操作があり得る。
    出力の検証、ファイルの読み取り、状態の観測は同じ時点ではない。

    status は起動ロックを追記モードで開き、存在確認直後に消えれば
    作成し得る。ロックが空いていれば一瞬取得するため、同時起動が
    二重起動として拒否され得る。

    実測、起動、再開、登録は行わず、結果は受け入れ条件の合格を意味
    しない。シャード数、並行数、分割の登録方法、保存形式、再試行方針、
    試料数、許容値、容量は固定しない。
    """
    resume = shard_resume_plan(
        expected_item_ids=expected_item_ids, plan_identity=plan_identity,
        shards=shards, completions=completions,
        require_item_order=require_item_order, verify_output=verify_output,
    )
    report = detached_resource_observation(
        concurrency=concurrency, render_backend=render_backend,
        expected_shard_ids=[s['shard_id'] for s in resume['shards']],
        resource_samples=resource_samples, attempts=attempts,
        state_files=state_files,
    )
    return {
        'schema_version': SCHEMA_VERSION,
        'shard_resources': _cross_observation(resume, report['resources']),
        'detached': report['detached'],
        'state_file_entities': report['state_file_entities'],
    }
