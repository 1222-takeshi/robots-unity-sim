"""盤面単位の試行監査・棄却記録の整合性を検証する。"""

from .board_adoption import _require_text
from .board_instructions import _known, _sequence, _unique
from .exclusion_manifest import _require
from .task_templates import TEMPLATE_IDS


_RECORD_KEYS = {
    'candidate_id', 'group_id', 'retry_number',
    'allowed_instruction_ids', 'instructions', 'outcome',
    'rejection_reason_code', 'episode_ids',
}
_CHILD_KEYS = {
    'instruction_id', 'template_id', 'started', 'success',
    'terminal_state', 'released', 'verified',
    'not_attempted_reason_code', 'episode_id',
}


def _codes(value, label):
    items = _sequence(value, label)
    for item in items:
        _require_text(item, f'{label}の要素')
    return _unique(items, label)


def _child(row, *, templates, terminals, not_attempted):
    _require(isinstance(row, dict) and row.keys() == _CHILD_KEYS,
             '指示別記録のキーが一致しません')
    _require_text(row['instruction_id'], 'instruction_id')
    _require(_known(row['template_id'], templates),
             '許可されていないテンプレートがあります')
    _require(type(row['started']) is bool, 'startedは真偽値が必要です')
    if not row['started']:
        # 未実施を失敗と混ぜない。結果欄はすべて未確定（None）。
        _require(all(row[key] is None for key in (
            'success', 'terminal_state', 'released', 'verified',
            'episode_id')), '未実施の指示に結果があります')
        _require(type(row['not_attempted_reason_code']) is str
                 and row['not_attempted_reason_code'] in not_attempted,
                 '未実施理由コードが許可集合にありません')
        return dict(row)
    _require(row['not_attempted_reason_code'] is None,
             '実施済みの指示に未実施理由があります')
    for key in ('success', 'released', 'verified'):
        _require(type(row[key]) is bool, f'{key}は真偽値が必要です')
    _require(type(row['terminal_state']) is str
             and row['terminal_state'] in terminals,
             '終端状態が許可集合にありません')
    if row['episode_id'] is not None:
        _require_text(row['episode_id'], 'episode_id')
    return dict(row)


def validate_board_audit(records, *, allowed_template_ids,
                         terminal_states, rejection_reason_codes,
                         not_attempted_reason_codes):
    """採否確定済みの盤面記録群を検証し、入力順にコピーを返す。

    テンプレート・終端状態・理由コードの集合は呼び出し側が明示し、
    件数や指示数を含め暗黙の既定値は持たない。各盤面の指示別記録は
    その盤面の許可指示集合と過不足なく一致する。未実施は理由コード
    つきで結果欄が未確定のまま、失敗と区別する。採用は全指示が開始・
    成功・解放・検証済みでエピソードIDを持ち、棄却理由がない場合
    のみ。棄却は許可集合内の理由コードが必須で、全指示成功でも
    理由があれば棄却として記録できる。候補ID・盤面ID・エピソードID
    は記録群全体で一意とし、再試行・再開で同じ候補を別行として
    二重計上することを拒否する（更新は同じ候補IDの1行に保つ）。
    episode_ids は指示別記録の順に並べた非未確定のID群と一致する。

    保証するのは入力記録の整合性のみで、教師結果の真正性、盤面抽選・
    層化・位置予約、指示展開そのもの、保存配線、教師実行、集計は
    検証しない。採否未確定の途中記録も対象外である。
    """
    templates = _codes(allowed_template_ids, 'allowed_template_ids')
    _require(all(_known(item, TEMPLATE_IDS) for item in templates),
             'allowed_template_idsに未知のテンプレートがあります')
    terminals = _codes(terminal_states, 'terminal_states')
    rejection = _codes(rejection_reason_codes, 'rejection_reason_codes')
    not_attempted = _codes(
        not_attempted_reason_codes, 'not_attempted_reason_codes')

    candidates, groups, episodes, result = set(), set(), set(), []
    for record in _sequence(records, 'records'):
        _require(isinstance(record, dict)
                 and record.keys() == _RECORD_KEYS,
                 '盤面記録のキーが一致しません')
        for key in ('candidate_id', 'group_id'):
            _require_text(record[key], key)
        _require(type(record['retry_number']) is int
                 and record['retry_number'] >= 0,
                 'retry_numberには0以上の整数が必要です')
        _require(record['candidate_id'] not in candidates,
                 '候補IDに重複があります')
        _require(record['group_id'] not in groups, '盤面IDに重複があります')
        candidates.add(record['candidate_id'])
        groups.add(record['group_id'])

        allowed = _sequence(record['allowed_instruction_ids'],
                            'allowed_instruction_ids')
        _require(bool(allowed), '許可指示集合には1件以上が必要です')
        for item in allowed:
            _require_text(item, 'allowed_instruction_idsの要素')
        allowed_set = _unique(allowed, 'allowed_instruction_ids')
        children = [
            _child(row, templates=templates, terminals=terminals,
                   not_attempted=not_attempted)
            for row in _sequence(record['instructions'], 'instructions')]
        ids = [row['instruction_id'] for row in children]
        _require(len(ids) == len(set(ids)), '指示別記録に重複があります')
        _require(set(ids) == allowed_set,
                 '指示別記録が許可指示集合と一致しません')

        child_episodes = [row['episode_id'] for row in children
                          if row['episode_id'] is not None]
        listed = _sequence(record['episode_ids'], 'episode_ids')
        _require(all(type(item) is str for item in listed)
                 and listed == child_episodes,
                 'episode_idsが指示別記録と一致しません')
        for episode in child_episodes:
            _require(episode not in episodes,
                     'エピソードIDに重複があります')
            episodes.add(episode)

        _require(type(record['outcome']) is str,
                 'outcomeはadoptedまたはrejectedが必要です')
        if record['outcome'] == 'adopted':
            _require(record['rejection_reason_code'] is None,
                     '採用盤面に棄却理由があります')
            _require(all(
                row['started'] and row['success'] and row['released']
                and row['verified'] and row['episode_id'] is not None
                for row in children),
                '採用盤面に未完了の指示があります')
        elif record['outcome'] == 'rejected':
            _require(type(record['rejection_reason_code']) is str
                     and record['rejection_reason_code'] in rejection,
                     '棄却理由コードが許可集合にありません')
        else:
            raise ValueError('outcomeはadoptedまたはrejectedが必要です')
        result.append(dict(record, allowed_instruction_ids=list(allowed),
                           instructions=children,
                           episode_ids=list(listed)))
    return result
