"""シャード再開の照合結果と資源観測の集計を、同じ計画の上で突き合わせる。

照合は ``shard_resume_plan``、集計は ``resource_observation_report`` に
任せ、検証も集計もここでは再実装しない。資源側の期待シャードは照合結果の
計画順から導き、別の一覧は受け取らない。

限界:

- 渡された申告記録だけを扱い、記録や出力の真正性は証明しない。
- ``verify_output`` は再開の照合中、資源記録の検証より前に呼ばれる。
  後で ValueError になっても呼び出しの副作用は残り、原子性や巻き戻しは
  無い。
- 計画外シャードの試行・状態ファイルは資源側が拒否する一方、計画外の
  完了記録は再開側が orphan として列挙する。この非対称はそのまま残す。
- 食い違いの一覧は生の観測であり、良否の判定ではない。
- 実測、起動、再開、登録は行わない。結果が得られたことは受け入れ条件の
  合格を意味しない。
"""

from .resource_observation_report import resource_observation_report
from .shard_resume_plan import shard_resume_plan

SCHEMA_VERSION = 1


def _cross_row(planned, observed):
    return {
        'shard_id': planned['shard_id'],
        'item_count': planned['item_count'],
        'resume_status': planned['status'],
        'resume_reasons': list(planned['reasons']),
        'attempt_count': len(observed['attempt_ids']),
        'completed_attempt_count': observed['outcome_counts']['completed'],
        'running_attempt_count': observed['detached_state_counts']['running'],
        'resumed_attempt_count': observed['resumed_attempt_count'],
        'state_file_count': observed['state_file_count'],
        'state_file_total_bytes': observed['state_file_total_bytes'],
    }


def shard_resource_observation(
    *, expected_item_ids, plan_identity, shards, completions,
    require_item_order, verify_output, concurrency, render_backend,
    resource_samples, shard_attempts, state_files
):
    """再開の照合と資源の集計を行い、シャードごとの生の突き合わせを返す。

    引数は ``shard_resume_plan`` と ``resource_observation_report`` へその
    まま渡し、構造不正の ValueError や ``verify_output`` の例外は伝播する。
    ``shards`` と食い違いの各一覧は計画順。実行中の試行は
    ``detached_state`` が ``running`` の申告を数える。

    申告記録の突き合わせにすぎず、真正性の証明、実測、起動、再開、登録、
    合否判定は行わない。``verify_output`` の副作用は、後続の資源記録の
    検証が失敗しても巻き戻らない。計画外の試行・状態ファイルは拒否し、
    計画外の完了記録は ``resume`` 内に列挙する。
    """
    resume = shard_resume_plan(
        expected_item_ids=expected_item_ids, plan_identity=plan_identity,
        shards=shards, completions=completions,
        require_item_order=require_item_order, verify_output=verify_output,
    )
    resources = resource_observation_report(
        concurrency=concurrency, render_backend=render_backend,
        expected_shard_ids=[s['shard_id'] for s in resume['shards']],
        resource_samples=resource_samples, shard_attempts=shard_attempts,
        state_files=state_files,
    )
    return _cross_observation(resume, resources)


def _cross_observation(resume, resources):
    observed = {s['shard_id']: s for s in resources['shards']}
    rows = [_cross_row(s, observed[s['shard_id']]) for s in resume['shards']]

    def ids(condition):
        return [row['shard_id'] for row in rows if condition(row)]

    return {
        'schema_version': SCHEMA_VERSION,
        'resume': resume,
        'resources': resources,
        'shards': rows,
        'reusable_shard_ids_without_completed_attempt': ids(
            lambda r: r['resume_status'] == 'reusable'
            and not r['completed_attempt_count']),
        'shard_ids_with_completed_attempt_but_missing_completion': ids(
            lambda r: r['resume_status'] == 'missing'
            and r['completed_attempt_count']),
        'shard_ids_with_completed_attempt_but_unusable_completion': ids(
            lambda r: r['resume_status'] == 'unusable'
            and r['completed_attempt_count']),
        'reusable_shard_ids_with_running_attempt': ids(
            lambda r: r['resume_status'] == 'reusable'
            and r['running_attempt_count']),
        'shard_ids_without_attempt_and_missing_completion': ids(
            lambda r: r['resume_status'] == 'missing'
            and not r['attempt_count']),
    }
