"""
盤面単位の段階別ファネルと指示単位の成否を層ごとに数える観測核.

設計 §7 の同一盤面・複数指示の扱いを対象とし、盤面を候補とした段階別の
計数は selection_funnel_report に委ねる。ここで足すのは、採否を確定した
盤面の棄却率と、指示単位の成功率・未実施数だけである。監査記録の検証
(board_audit)、候補順と予備繰り上げの再構築 (board_stratum_report)、
全指示成功盤面率 (teacher_completion_report) は対象外。
"""

from .board_adoption import _require_text
from .board_instructions import _sequence
from .exclusion_manifest import _require
from .selection_funnel_report import selection_funnel_report

SCHEMA_VERSION = 1

_DISPOSITIONS = (
    'unobserved', 'not_started', 'pending', 'rejected', 'adopted')
_STATUSES = ('successful', 'unsuccessful', 'not_attempted', 'unobserved')
_RECORD_KEYS = (
    'board_id', 'values', 'is_reserve', 'disposition',
    'reached_stage', 'rejection_stage', 'reason_code', 'metrics',
    'instructions')
_INSTRUCTION_KEYS = ('instruction_id', 'status', 'not_attempted_reason_code')
# disposition ごとに、盤面内の指示が取りうる status。
_ALLOWED_STATUSES = {
    'unobserved': ('unobserved',),
    'not_started': ('not_attempted',),
    'pending': ('successful', 'unsuccessful', 'not_attempted'),
    'rejected': ('successful', 'unsuccessful', 'not_attempted'),
    'adopted': ('successful',),
}


def _text(value, label):
    _require(type(value) is str, f'{label}には文字列が必要です')
    _require_text(value, label)
    return value


def _fields(value, keys, label):
    """キーの完全一致を確認し、指定キーで組み直した dict を返す."""
    _require(type(value) is dict, f'{label}には dict が必要です')
    _require(all(type(key) is str for key in value),
             f'{label}のキーには文字列が必要です')
    _require(set(value) == set(keys), f'{label}のキーが一致しません')
    return {key: value[key] for key in keys}


def _parse_instructions(value, count, reason_codes):
    rows = [_fields(item, _INSTRUCTION_KEYS, 'instructions の要素')
            for item in _sequence(value, 'instructions')]
    _require(len(rows) == count, '盤面あたり指示数が一致しません')
    seen = set()
    for row in rows:
        name = _text(row['instruction_id'], 'instruction_id')
        _require(name not in seen, '盤面内の instruction_id が重複しています')
        seen.add(name)
        status = _text(row['status'], 'status')
        _require(status in _STATUSES, '未知の status です')
        reason = row['not_attempted_reason_code']
        if status == 'not_attempted':
            _require(
                _text(reason, 'not_attempted_reason_code') in reason_codes,
                'not_attempted_reason_code が設定外です')
        else:
            _require(reason is None,
                     '未実施以外では未実施理由コードを指定できません')
    return rows


def _rate(count, denominator):
    return count / denominator if denominator else None


def _decided(dispositions):
    adopted, rejected = dispositions['adopted'], dispositions['rejected']
    boards = adopted + rejected
    return {
        'boards': boards, 'adopted': adopted, 'rejected': rejected,
        'adoption_rate': _rate(adopted, boards),
        'rejection_rate': _rate(rejected, boards),
    }


def _instruction_counts(boards, reason_codes):
    rows = [row for board in boards for row in board['instructions']]
    found = [row['status'] for row in rows]
    reasons = [row['not_attempted_reason_code'] for row in rows]
    successful = found.count('successful')
    unsuccessful = found.count('unsuccessful')
    started = successful + unsuccessful
    return {
        'total': len(rows), 'started': started,
        'successful': successful, 'unsuccessful': unsuccessful,
        'not_attempted': found.count('not_attempted'),
        'unobserved': found.count('unobserved'),
        'success_rate': _rate(successful, started),
        'not_attempted_by_reason': {
            code: reasons.count(code) for code in reason_codes},
    }


def _stratum_report(funnel, boards, reason_codes):
    """ファネルの層1件を盤面単位の名称にし、盤面固有の観測を足す."""
    report = {('boards' if key == 'candidates' else key): value
              for key, value in funnel.items()}
    for groups in report['metrics'].values():
        for group in groups.values():
            group['values'] = [
                {'board_id': item['candidate_id'], 'value': item['value']}
                for item in group['values']]
    report['decided'] = _decided(report['dispositions'])
    report['instructions'] = {
        **_instruction_counts(boards, reason_codes),
        'by_disposition': {
            name: _instruction_counts(
                [b for b in boards if b['disposition'] == name], reason_codes)
            for name in _DISPOSITIONS},
    }
    return report


def board_funnel_report(records, *, axes, strata, stages, reason_codes,
                        metric_names, teacher_started_stage,
                        teacher_succeeded_stage, instructions_per_board,
                        not_attempted_reason_codes):
    """
    盤面記録を層ごとの段階別ファネルと指示単位の計数に集計する.

    records は盤面1件につき1行の列 (0件も可) で、キーは _RECORD_KEYS。
    instructions はちょうど instructions_per_board 件で、各要素のキーは
    _INSTRUCTION_KEYS、status は _STATUSES のいずれか。未実施の指示は
    not_attempted_reason_codes 内の理由コードを持ち、他は None とする。
    採用盤面は全指示が successful、未観測盤面は全指示が unobserved、
    未着手盤面は全指示が not_attempted に限る。進行中と棄却の盤面は
    unobserved を含められない (全指示成功の棄却は可)。その他の引数と
    盤面の段階は selection_funnel_report の規則に従う。入力の不整合は
    ValueError。

    各層はファネルの出力 (candidates は boards、指標の candidate_id は
    board_id に改名) に次を加える。decided は採否を確定した盤面
    (採用 + 棄却) を分母とする採用率と棄却率。instructions は指示の件数と
    成功率 (成功 / 開始、開始 = 成功 + 不成功) で、未実施と未観測は
    分母に含めない。by_disposition は同じ計数の盤面区分別内訳。
    分母0の率は None。

    保証するのは入力記録と設定の整合性および計数だけである。successful は
    呼び出し側の申告値であり、記録の真正性、抽選順・予備繰り上げの
    正しさ、教師結果、解放・検証・エピソードの監査 (board_audit が担う)、
    テンプレート、状態や画像の実体は検証しない。段階と指示 status の
    対応も照合しない。
    """
    _require(type(instructions_per_board) is int
             and instructions_per_board >= 1,
             'instructions_per_board には1以上の整数が必要です')
    codes = [_text(code, 'not_attempted_reason_codes') for code in _sequence(
        not_attempted_reason_codes, 'not_attempted_reason_codes')]
    _require(len(set(codes)) == len(codes),
             'not_attempted_reason_codes が重複しています')
    boards = []
    for record in _sequence(records, 'records'):
        board = _fields(record, _RECORD_KEYS, 'record')
        _text(board['board_id'], 'board_id')
        board['instructions'] = _parse_instructions(
            board['instructions'], instructions_per_board, codes)
        boards.append(board)

    funnel = selection_funnel_report(
        [{'candidate_id': board['board_id'],
          **{key: board[key] for key in _RECORD_KEYS
             if key not in ('board_id', 'instructions')}}
         for board in boards],
        axes=axes, strata=strata, stages=stages, reason_codes=reason_codes,
        metric_names=metric_names,
        teacher_started_stage=teacher_started_stage,
        teacher_succeeded_stage=teacher_succeeded_stage)

    # disposition と values はファネルの検査を通過している。
    for board in boards:
        allowed = _ALLOWED_STATUSES[board['disposition']]
        _require(all(row['status'] in allowed
                     for row in board['instructions']),
                 '盤面の disposition と指示の status が矛盾しています')

    return {
        'schema_version': SCHEMA_VERSION,
        'stages': funnel['stages'],
        'strata': [
            # dict の比較なので、values のキー順には依存しない。
            _stratum_report(
                stratum,
                [b for b in boards if b['values'] == stratum['values']],
                codes)
            for stratum in funnel['strata']],
    }
