def _sequence(value, name):
    if not isinstance(value, (list, tuple)):
        raise ValueError(f'{name} はリストまたはタプルで指定してください')
    return list(value)


def _identifier(value, name):
    if not isinstance(value, str) or not value.strip():
        raise ValueError(f'{name} は空白だけではない文字列で指定してください')


def _items(value, name):
    items = _sequence(value, name)
    for item in items:
        _identifier(item, name)
    return items


def _records(value, name, keys):
    records = []
    for record in _sequence(value, name):
        if not isinstance(record, dict) or record.keys() != keys:
            raise ValueError(f'{name} のレコードのキーが不正です')
        for key in keys - {'item_ids'}:
            _identifier(record[key], key)
        records.append(dict(record, item_ids=_items(record['item_ids'],
                                                    'item_ids')))
    return records


def _completion_status(matches, plan_identity, items, ordered, verify_output):
    if not matches:
        return 'missing', []
    if len(matches) > 1:
        return 'unusable', ['duplicate_completion']

    completion = matches[0]
    reasons = []
    if completion['plan_identity'] != plan_identity:
        reasons.append('plan_identity_mismatch')
    completed_items = completion['item_ids']
    if ordered:
        same_items = completed_items == items
    else:
        same_items = (len(completed_items) == len(items)
                      and set(completed_items) == set(items))
    if not same_items:
        reasons.append('item_mismatch')
    if reasons:
        return 'unusable', reasons

    verified = verify_output(dict(completion, item_ids=completed_items.copy()))
    if type(verified) is not bool:
        raise ValueError('verify_output は真偽値を返す必要があります')
    if not verified:
        return 'unusable', ['output_not_verified']
    return 'reusable', []


def shard_resume_plan(
    *, expected_item_ids, plan_identity, shards, completions,
    require_item_order, verify_output
):
    """渡された計画と完了記録をメモリ内で照合する。

    項目の分割、登録、起動、ファイルの読み込み、再試行の判断は行わない。
    完了記録と検証結果は呼び出し元の申告として扱う。出力が実際に計画に
    従って生成されたことや、項目の真正性は証明しない。登録規則が未決定の
    ため、shard_ids_to_run だけの再実行が安全であることも保証しない。
    再実行の安全性は呼び出し元と登録設計の責任とする。
    verify_output が送出した例外はそのまま伝播する。
    """
    expected = _items(expected_item_ids, 'expected_item_ids')
    _identifier(plan_identity, 'plan_identity')
    if type(require_item_order) is not bool:
        raise ValueError('require_item_order は真偽値で指定してください')
    if not callable(verify_output):
        raise ValueError('verify_output は呼び出し可能である必要があります')

    plan = _records(shards, 'shards', {'shard_id', 'item_ids'})
    shard_ids = {shard['shard_id'] for shard in plan}
    if len(shard_ids) != len(plan):
        raise ValueError('shard_id が重複しています')

    concatenated = [item for shard in plan for item in shard['item_ids']]
    expected_set = set(expected)
    actual_set = set(concatenated)
    if len(expected_set) != len(expected):
        raise ValueError('expected_item_ids に重複があります')
    if len(actual_set) != len(concatenated):
        raise ValueError('シャードの項目が重複しています')
    if actual_set != expected_set:
        raise ValueError('シャードに不足または未定義の項目があります')

    records = _records(
        completions, 'completions',
        {'shard_id', 'plan_identity', 'item_ids', 'output_identity'},
    )
    grouped = {}
    orphans = {}
    for record in records:
        shard_id = record['shard_id']
        if shard_id in shard_ids:
            grouped.setdefault(shard_id, []).append(record)
        else:
            orphans[shard_id] = None

    empty_ids = []
    reusable_ids = []
    to_run = []
    for shard in plan:
        shard_id = shard['shard_id']
        items = shard['item_ids']
        if not items:
            empty_ids.append(shard_id)
        status, reasons = _completion_status(
            grouped.get(shard_id), plan_identity, items,
            require_item_order, verify_output,
        )
        shard.update(item_count=len(items), status=status, reasons=reasons)
        if status == 'reusable':
            reusable_ids.append(shard_id)
        else:
            to_run.append(shard_id)

    return {
        'schema_version': 1,
        'plan_identity': plan_identity,
        'item_count': len(expected),
        'shard_count': len(plan),
        'empty_shard_ids': empty_ids,
        'concatenation_preserves_expected_order': concatenated == expected,
        'completion_count': len(records),
        'orphan_completion_shard_ids': list(orphans),
        'reusable_shard_ids': reusable_ids,
        'shard_ids_to_run': to_run,
        'shards': plan,
    }
