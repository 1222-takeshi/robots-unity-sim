"""合成エピソードの変換照合と sidecar 照合をつなぐ核。

メモリ上の合成記録だけを扱い、実アダプタの実行、ファイル入出力、
実データの変換・描画・推論・登録・学習・評価は行わない。
索引には呼び出し側が明示し変換照合で一致した期待指紋を使う。
指紋の形式や定義はここでは決めない。申告された記録の整合を扱い、
記録の真正性は検証しない。
"""

from copy import deepcopy

from .conversion_check import check_conversion
from .sidecar_consistency import check_sidecar_consistency


def _validate_sources(expected_episode_ids, source_by_episode):
    # 期待IDの型・空列・重複のエラーは変換照合に任せる。
    if not (isinstance(expected_episode_ids, list)
            and expected_episode_ids
            and all(isinstance(v, str) and v for v in expected_episode_ids)):
        return
    ids = set(expected_episode_ids)
    if len(ids) != len(expected_episode_ids):
        return

    if not (isinstance(source_by_episode, dict)
            and source_by_episode.keys() == ids
            and all(isinstance(v, str) and v.strip()
                    for v in source_by_episode.values())):
        raise ValueError(
            'source_by_episodeには期待IDごとに空白だけではない'
            'ソース名が必要です')


def _check_converted_index(source, converted, *, expected_episode_ids,
                           column_order, action_column, state_keys,
                           numeric_tolerance, expected_fingerprints,
                           registration_mismatches, replay,
                           source_by_episode):
    """変換照合を一度だけ行い、期待ID・照合結果・索引を返す。

    非公開の前提として、呼び出し側は入力のスナップショットより前に
    _validate_sources を実行しておく。ここでは再検証しない。
    """
    # 索引の作成で使う記録を注入関数の実行前にスナップショットする。
    converted, episode_ids, fingerprints = deepcopy(
        (converted, expected_episode_ids, expected_fingerprints))
    if isinstance(source_by_episode, dict):
        source_by_episode = deepcopy(source_by_episode)

    conversion = check_conversion(
        source, converted, expected_episode_ids=episode_ids,
        column_order=column_order, action_column=action_column,
        state_keys=state_keys, numeric_tolerance=numeric_tolerance,
        expected_fingerprints=fingerprints,
        registration_mismatches=registration_mismatches, replay=replay,
    )

    index = [
        {
            'episode_id': episode_id,
            'source': source_by_episode[episode_id],
            'instruction': episode['instruction'],
            'frame_count': len(episode['image_sha256']),
            'fingerprint': fingerprints[episode_id],
        }
        for episode_id, episode in zip(episode_ids, converted)
    ]
    return list(episode_ids), conversion, index


def check_staging(source, converted, sidecar_rows, *, expected_episode_ids,
                  column_order, action_column, state_keys, numeric_tolerance,
                  expected_fingerprints, registration_mismatches, replay,
                  source_by_episode, sources, harvest_sources,
                  handover_state_keys):
    """変換照合済みの記録から索引を作り、sidecar と照合する。

    変換照合には完全状態キー、sidecar 照合には引き継ぎ状態キーを渡す。
    件数・配分、数値許容値、ソース名、状態キーは固定しない。
    replay と registration_mismatches は注入関数で、sidecar の
    不一致が見つかる時点では再生が済んでいることがある。処理の原子性や
    ロールバックは提供しない。照合が成功しても TA12 の受入や登録の
    可否は判定しない。
    """
    # 対応表の不備は、他の入力の複製に失敗する場合でも先に報告する。
    _validate_sources(expected_episode_ids, source_by_episode)

    # sidecar 照合で使う記録を注入関数の実行前にスナップショットする。
    sidecar_rows, sources, harvest_sources, handover_state_keys = deepcopy(
        (sidecar_rows, sources, harvest_sources, handover_state_keys))

    episode_ids, conversion, index = _check_converted_index(
        source, converted, expected_episode_ids=expected_episode_ids,
        column_order=column_order, action_column=action_column,
        state_keys=state_keys, numeric_tolerance=numeric_tolerance,
        expected_fingerprints=expected_fingerprints,
        registration_mismatches=registration_mismatches, replay=replay,
        source_by_episode=source_by_episode,
    )
    sidecar = check_sidecar_consistency(
        index, sidecar_rows, sources=sources, harvest_sources=harvest_sources,
        state_keys=handover_state_keys,
    )
    return {
        'schema_version': 1,
        'episode_ids': episode_ids,
        'conversion': conversion,
        'sidecar': sidecar,
    }
