"""複数ロールアウト記録の ID 集合、記録指紋、画像参照の生観測。

期待タスク ID に対する欠落・余分・重複は例外にせず、観測値として返す。
各記録の検証は rollout_record の validate_record に任せ、記録指紋は
rollout_image_store のマニフェストと同一の定義を使う。
画像参照は文字列の一致だけで数え、安全検査と実体照合はしない
（rollout_image_store の責務）。そのため、同じ参照文字列が同じ画像実体を
指すことは意味しない。gate_profile は解釈しない。採番の正式形、画像形式、
件数、許容値、ゲート規則は固定せず、観測値の良否は判断しない。
"""

from .rollout_image_store import _record_sha256
from .rollout_record import validate_record

SCHEMA_VERSION = 1
_IMAGE_KEYS = (('observation', 'observation_image_ref'),
               ('post_action', 'post_action_image_ref'))


def _occurrences_by_ref(steps):
    """参照ごとの出現を step 順（同じ step では観測が先）に集める。"""
    refs = {}
    for row in steps:
        for kind, key in _IMAGE_KEYS:
            if row[key] is not None:
                refs.setdefault(row[key], []).append(dict(step=row['step'], kind=kind))
    return refs


def _record_observation(index, record):
    """検証済みの記録1件の観測値を返す。"""
    steps = record['steps']
    refs = _occurrences_by_ref(steps)
    return dict(
        input_index=index, task_id=record['task_id'],
        task_fingerprint=record['task_fingerprint'], record_sha256=_record_sha256(record),
        step_count=len(steps),
        null_post_action_steps=[row['step'] for row in steps
                                if row['post_action_image_ref'] is None],
        distinct_image_ref_count=len(refs),
        image_occurrence_count=sum(len(found) for found in refs.values()),
        image_references=[dict(image_ref=ref, occurrences=refs[ref]) for ref in sorted(refs)])


def _group(observations, key):
    """指定した欄の値ごとに、初出順・入力順を保ってまとめる。"""
    groups = {}
    for observation in observations:
        groups.setdefault(observation[key], []).append(observation)
    return groups


def _shared(observations, key):
    """指定した指紋を2件以上の記録が持つ組を、指紋の昇順で返す。"""
    groups = _group(observations, key)
    return [{key: value,
             'input_indices': [item['input_index'] for item in groups[value]],
             'task_ids': [item['task_id'] for item in groups[value]]}
            for value in sorted(groups) if len(groups[value]) > 1]


def _task_id_observation(observations, expected_task_ids):
    """期待 ID との差と、同じ ID を持つ記録の重なりを返す。"""
    groups = _group(observations, 'task_id')
    expected = set(expected_task_ids)
    duplicates, multiple = [], []
    for task_id, items in groups.items():
        indices = [item['input_index'] for item in items]
        if len(items) > 1:
            duplicates.append(dict(task_id=task_id, input_indices=indices))
        fingerprints = list(_group(items, 'task_fingerprint'))
        if len(fingerprints) > 1:
            multiple.append(dict(task_id=task_id, task_fingerprints=fingerprints,
                                 input_indices=list(indices)))
    return dict(
        observed_task_ids=list(groups),
        missing_expected_task_ids=[task_id for task_id in expected_task_ids
                                   if task_id not in groups],
        unexpected_task_ids=[task_id for task_id in groups if task_id not in expected],
        duplicate_task_ids=duplicates,
        task_ids_with_multiple_task_fingerprints=multiple)


def _image_reference_observation(observations):
    """集合全体の参照件数と、複数の入力記録に現れる参照を返す。"""
    refs = {}
    for observation in observations:
        for entry in observation['image_references']:
            refs.setdefault(entry['image_ref'], []).extend(
                dict(input_index=observation['input_index'], task_id=observation['task_id'],
                     **occurrence)
                for occurrence in entry['occurrences'])
    kinds = [found['kind'] for occurrences in refs.values() for found in occurrences]
    cross = []
    for ref in sorted(refs):
        indices = sorted({found['input_index'] for found in refs[ref]})
        if len(indices) > 1:
            cross.append(dict(image_ref=ref, input_indices=indices, occurrences=refs[ref]))
    return dict(
        distinct_image_ref_count=len(refs), image_occurrence_count=len(kinds),
        observation_occurrence_count=kinds.count('observation'),
        post_action_occurrence_count=kinds.count('post_action'),
        null_post_action_count=sum(len(item['null_post_action_steps']) for item in observations),
        cross_record_image_refs=cross)


def report_rollout_record_set(records, *, expected_task_ids):
    """記録の集合を観測し、入力と期待 ID に対して決定的な順序の辞書を返す。

    records は空でもよく、その場合は全期待 ID が欠落として現れる。
    不正な記録は validate_record の例外をそのまま送出する。
    gate_profile は解釈せず、画像参照の安全検査と実体照合は
    rollout_image_store の責務としてここではしない。
    """
    if not isinstance(expected_task_ids, (list, tuple)) or not expected_task_ids:
        raise ValueError('expected_task_ids は非空の list か tuple が必要です')
    if any(not isinstance(task_id, str) or not task_id.strip() for task_id in expected_task_ids):
        raise ValueError('expected_task_ids の要素は非空白文字列が必要です')
    if len(set(expected_task_ids)) != len(expected_task_ids):
        raise ValueError('expected_task_ids に重複があります')
    if not isinstance(records, (list, tuple)):
        raise ValueError('records は list か tuple が必要です')

    observations = [_record_observation(index, validate_record(record))
                    for index, record in enumerate(records)]
    return dict(
        schema_version=SCHEMA_VERSION, record_count=len(observations),
        expected_task_ids=list(expected_task_ids), records=observations,
        task_ids=_task_id_observation(observations, expected_task_ids),
        fingerprints=dict(
            duplicate_record_sha256=_shared(observations, 'record_sha256'),
            shared_task_fingerprints=_shared(observations, 'task_fingerprint')),
        image_references=_image_reference_observation(observations))
