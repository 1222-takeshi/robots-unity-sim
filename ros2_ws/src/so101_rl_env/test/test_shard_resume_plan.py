from copy import deepcopy

import pytest

from so101_rl_env.shard_resume_plan import shard_resume_plan


def shard(shard_id, *items):
    return {'shard_id': shard_id, 'item_ids': items}


def completion(shard_id, *items, identity=' plan '):
    return dict(shard(shard_id, *items), plan_identity=identity,
                output_identity='output')


def unexpected_verification(record):
    pytest.fail('unexpected verification')


def evaluate(**changes):
    args = dict(expected_item_ids=[' a ', 'b', 'c'], plan_identity=' plan ',
                shards=[shard('first', ' a ', 'c'), shard('second', 'b')],
                completions=[], require_item_order=True,
                verify_output=unexpected_verification)
    return shard_resume_plan(**dict(args, **changes))


def test_interleaved_plan():
    assert evaluate(completions=[completion('first', ' a ', 'c')],
                    verify_output=lambda record: True) == {
        'schema_version': 1, 'plan_identity': ' plan ', 'item_count': 3,
        'shard_count': 2, 'empty_shard_ids': [],
        'concatenation_preserves_expected_order': False, 'completion_count': 1,
        'orphan_completion_shard_ids': [], 'reusable_shard_ids': ['first'],
        'shard_ids_to_run': ['second'],
        'shards': [
            dict(shard('first'), item_ids=[' a ', 'c'], item_count=2,
                 status='reusable', reasons=[]),
            dict(shard('second'), item_ids=['b'], item_count=1,
                 status='missing', reasons=[]),
        ],
    }


@pytest.mark.parametrize('ordered,items,status', [
    (True, ('c', ' a '), 'unusable'),
    (False, ('c', ' a '), 'reusable'),
    (False, (' a ', 'c', 'c'), 'unusable'),
])
def test_item_matching(ordered, items, status):
    verifier = (lambda record: True) if status == 'reusable' else (
        unexpected_verification)
    result = evaluate(completions=[completion('first', *items)],
                      require_item_order=ordered, verify_output=verifier)
    reasons = [] if status == 'reusable' else ['item_mismatch']
    assert result['shards'][0]['status'] == status
    assert result['shards'][0]['reasons'] == reasons


@pytest.mark.parametrize('changes', [
    {'shards': [shard('first', ' a ', 'b')]},
    {'shards': [shard('first', ' a ', 'b', 'c', 'unknown')]},
    {'shards': [shard('first', ' a ', 'b'), shard('second', 'b', 'c')]},
    {'shards': [shard('first', ' a ', 'b', 'b', 'c')]},
    {'expected_item_ids': [' a ', 'b', 'c', 'c']},
    {'shards': [shard('first', ' a ', 'b', 'c'), shard('first')]},
])
def test_invalid_partition(changes):
    with pytest.raises(ValueError):
        evaluate(**changes)


def test_contiguous_plan_with_empty_shards():
    result = evaluate(
        shards=(shard('empty'), shard('first', ' a ', 'b'),
                shard('second', 'c'), shard('other')),
        completions=(completion('other'),), verify_output=lambda record: True,
    )
    assert result['concatenation_preserves_expected_order'] is True
    assert result['empty_shard_ids'] == ['empty', 'other']
    assert result['reusable_shard_ids'] == ['other']
    assert result['shard_ids_to_run'] == ['empty', 'first', 'second']
    assert result['shards'][0]['status'] == 'missing'


def test_empty_plan_and_orphans():
    result = evaluate(expected_item_ids=(), shards=(),
                      completions=[completion('z'), completion('y'),
                                   completion('z')])
    assert result['shards'] == result['shard_ids_to_run'] == []
    assert result['item_count'] == result['shard_count'] == 0
    assert result['concatenation_preserves_expected_order'] is True
    assert result['completion_count'] == 3
    assert result['orphan_completion_shard_ids'] == ['z', 'y']


@pytest.mark.parametrize('records,verifier,reasons', [
    ([completion('first')] * 2, unexpected_verification,
     ['duplicate_completion']),
    ([completion('first', 'b', identity='other')], unexpected_verification,
     ['plan_identity_mismatch', 'item_mismatch']),
    # 正規化なし: 'plan' は計画の ' plan ' と一致しない。
    ([completion('first', ' a ', 'c', identity='plan')],
     unexpected_verification, ['plan_identity_mismatch']),
    ([completion('first', ' a ', 'c')], lambda record: False,
     ['output_not_verified']),
])
def test_unusable_completion(records, verifier, reasons):
    result = evaluate(completions=records, verify_output=verifier)
    assert result['shards'][0]['status'] == 'unusable'
    assert result['shards'][0]['reasons'] == reasons
    assert result['shard_ids_to_run'] == ['first', 'second']


@pytest.mark.parametrize('changes', [
    {'shards': [{'shard_id': 'first'}]},
    {'shards': [dict(shard('first', ' a ', 'b', 'c'), extra=True)]},
    {'completions': [shard('orphan')]},
    {'completions': [dict(completion('orphan'), extra=True)]},
    {'completions': [dict(completion('orphan'), output_identity=' ')]},
    {'completions': [dict(completion('orphan'), item_ids='abc')]},
    {'shards': [dict(shard('first'), item_ids='abc')]},
    {'shards': [shard(' ', ' a ', 'b', 'c')]},
    {'expected_item_ids': ['\t']},
    {'plan_identity': ''},
    {'require_item_order': 1},
    {'verify_output': False},
    {'completions': [dict(completion('orphan'), item_ids=[' '])]},
    {'shards': [dict(shard('first', ' a ', 'b', 'c'), shard_id=1)]},
])
def test_invalid_structure(changes):
    with pytest.raises(ValueError):
        evaluate(**changes)


def test_verifier_contract_and_mutation_safety():
    inputs = dict(expected_item_ids=['item'],
                  shards=[dict(shard('first'), item_ids=['item'])],
                  completions=[dict(completion('first'), item_ids=['item'])])
    before = deepcopy(inputs)

    def mutate(record):
        assert record == before['completions'][0]
        record['item_ids'].clear()
        record.clear()
        return True

    result = evaluate(**inputs, verify_output=mutate)
    assert result['reusable_shard_ids'] == ['first']
    assert result['shards'][0]['item_ids'] == ['item']
    result['shards'][0]['item_ids'].clear()
    assert inputs == before

    with pytest.raises(ValueError):
        evaluate(**inputs, verify_output=lambda record: 1)
    with pytest.raises(RuntimeError, match='verifier failure'):
        evaluate(**inputs, verify_output=fail_verification)


def fail_verification(record):
    raise RuntimeError('verifier failure')


def test_no_default_verifier():
    with pytest.raises(TypeError, match='verify_output'):
        shard_resume_plan(expected_item_ids=[], plan_identity='plan',
                          shards=[], completions=[], require_item_order=False)
