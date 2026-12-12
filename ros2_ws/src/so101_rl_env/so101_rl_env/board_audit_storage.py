"""盤面単位の試行監査・棄却記録の保存、読み戻しと集計。"""

from pathlib import Path

from .board_audit import validate_board_audit
from .board_instructions import _sequence
from .exclusion_manifest import _require, _strict_json_loads
from .run_manifest import canonical_json_bytes

SCHEMA_VERSION = 1
_ENVELOPE_KEYS = {'schema_version', 'records'}


def _validated(records, *, allowed_template_ids, terminal_states,
               rejection_reason_codes, not_attempted_reason_codes):
    # 反復子で渡された設定も、集計で再利用できるよう一度だけ列にする。
    config = {
        'allowed_template_ids': _sequence(
            allowed_template_ids, 'allowed_template_ids'),
        'terminal_states': _sequence(terminal_states, 'terminal_states'),
        'rejection_reason_codes': _sequence(
            rejection_reason_codes, 'rejection_reason_codes'),
        'not_attempted_reason_codes': _sequence(
            not_attempted_reason_codes, 'not_attempted_reason_codes'),
    }
    return validate_board_audit(records, **config), config


def save_board_audit(path, records, *, allowed_template_ids,
                     terminal_states, rejection_reason_codes,
                     not_attempted_reason_codes):
    """検証済み記録だけを版つき厳密JSONとして新規ファイルへ保存する。

    テンプレート・終端状態・理由コードの集合は既定なしの必須設定で、
    検証に失敗した場合はファイルを作らない。既存ファイルは上書き
    せず FileExistsError にする。設定自体は保存しないため、読み戻し
    時にも呼び出し側が同じ設定を明示する。
    """
    validated, _ = _validated(
        records, allowed_template_ids=allowed_template_ids,
        terminal_states=terminal_states,
        rejection_reason_codes=rejection_reason_codes,
        not_attempted_reason_codes=not_attempted_reason_codes)
    payload = canonical_json_bytes(
        {'schema_version': SCHEMA_VERSION, 'records': validated})
    target_path = Path(path)
    with target_path.open('xb') as target:
        try:
            target.write(payload)
        except BaseException:
            # 途中切断のファイルを残して再試行を詰まらせない。
            target.close()
            target_path.unlink(missing_ok=True)
            raise


def load_board_audit(path, *, allowed_template_ids, terminal_states,
                     rejection_reason_codes, not_attempted_reason_codes):
    """厳密JSONを読み、封筒と全記録を再検証して入力順に返す。

    重複キー（入れ子含む）、非有限の定数・数値、未知・欠落キー、
    未対応の版、配列でない records は拒否する。記録の整合性は
    保存時と同じ必須設定で改めて検証するので、保存後の改変や
    設定と合わない理由コード等も読み戻しでは通らない。
    """
    data = _strict_json_loads(Path(path).read_bytes())
    _require(isinstance(data, dict) and data.keys() == _ENVELOPE_KEYS,
             '監査記録ファイルのキーが一致しません')
    _require(type(data['schema_version']) is int
             and data['schema_version'] == SCHEMA_VERSION,
             '未対応の監査記録ファイルの版です')
    _require(isinstance(data['records'], list),
             'recordsには配列が必要です')
    validated, _ = _validated(
        data['records'], allowed_template_ids=allowed_template_ids,
        terminal_states=terminal_states,
        rejection_reason_codes=rejection_reason_codes,
        not_attempted_reason_codes=not_attempted_reason_codes)
    return validated


def summarize_board_audit(records, *, allowed_template_ids,
                          terminal_states, rejection_reason_codes,
                          not_attempted_reason_codes):
    """検証済み記録の盤面・指示・理由コード別件数を返す。

    理由コードと終端状態は設定順に、出現しないものも0件で含める。
    episodes・指示・終端状態は採用・棄却を含む全盤面の合算で、
    採用分のエピソード数は adopted_episodes に分ける。
    未実施の指示は失敗に数えず、実施済みで成功でない指示だけを
    unsuccessful とする。件数・指示数・再試行上限・層・種・候補
    上限などの未確定値は固定せず、合否や不足数の判定もしない。
    保証するのは検証済み入力に対する集計だけで、教師結果の真正性、
    抽選・予約・教師実行との照合は範囲外である。
    """
    validated, config = _validated(
        records, allowed_template_ids=allowed_template_ids,
        terminal_states=terminal_states,
        rejection_reason_codes=rejection_reason_codes,
        not_attempted_reason_codes=not_attempted_reason_codes)
    rejection = {code: 0 for code in config['rejection_reason_codes']}
    not_attempted = {
        code: 0 for code in config['not_attempted_reason_codes']}
    terminals = {state: 0 for state in config['terminal_states']}
    instructions = {'total': 0, 'started': 0, 'not_attempted': 0,
                    'successful': 0, 'unsuccessful': 0}
    for record in validated:
        if record['outcome'] == 'rejected':
            rejection[record['rejection_reason_code']] += 1
        for row in record['instructions']:
            instructions['total'] += 1
            if not row['started']:
                instructions['not_attempted'] += 1
                not_attempted[row['not_attempted_reason_code']] += 1
                continue
            instructions['started'] += 1
            instructions[
                'successful' if row['success'] else 'unsuccessful'] += 1
            terminals[row['terminal_state']] += 1
    adopted = sum(r['outcome'] == 'adopted' for r in validated)
    return {
        'boards': len(validated),
        'adopted': adopted,
        'rejected': len(validated) - adopted,
        'episodes': sum(len(r['episode_ids']) for r in validated),
        'adopted_episodes': sum(
            len(r['episode_ids']) for r in validated
            if r['outcome'] == 'adopted'),
        'instructions': instructions,
        'rejection_reason_counts': rejection,
        'not_attempted_reason_counts': not_attempted,
        'terminal_state_counts': terminals,
    }
