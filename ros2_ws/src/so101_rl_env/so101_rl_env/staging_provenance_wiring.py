"""合成エピソードの変換照合と来歴照合をつなぐ核。

メモリ上の合成された申告記録だけを扱い、実アダプタの実行、
ファイル入出力、実データの変換・描画・推論・登録・学習・評価は
行わない。記録の真正性は検証しない。
"""

from copy import deepcopy

from .episode_provenance_consistency import check_episode_provenance
from .staging_wiring import _check_converted_index, _validate_sources


def check_staging_provenance(source, converted, sidecar_rows, provenance_rows,
                             *, expected_episode_ids, column_order,
                             action_column, state_keys, numeric_tolerance,
                             expected_fingerprints, registration_mismatches,
                             replay, source_by_episode, sources,
                             harvest_sources, handover_state_keys,
                             required_fields_by_source, segments,
                             subtypes_by_segment, placements,
                             teacher_terminals):
    """変換照合済みの記録から索引を作り、sidecar と来歴を照合する。

    順序は、変換照合（registration_mismatches、続いてエピソードごとの
    replay）、索引の作成、sidecar 照合、来歴の設定と行の照合である。
    sidecar 照合は来歴照合の内部で一度だけ行う。索引は変換照合の後に
    しか作れないため、sidecar や来歴の不一致が見つかる前に注入関数は
    実行される。処理の原子性やロールバックは提供せず、注入関数の
    副作用は失敗しても残る。変換照合の失敗は、registration_mismatches
    の実行前に起きることも、replay の途中で起きることもある。

    sidecar と来歴の行・設定、および索引の作成に使う converted、
    expected_episode_ids、expected_fingerprints、source_by_episode
    （dict の場合）は、注入関数の実行前にスナップショットする。
    この約束は、あらゆる引数（特殊な可変オブジェクトの列指定など）の
    無条件の分離を意味しない。

    state_keys は変換照合の完全状態キー、handover_state_keys は
    sidecar の引き継ぎ状態キーである。正式な必須欄・語彙・指紋と保存の
    形式・件数・許容値・分類・発動条件・ゲートは固定せず、設定は
    すべて呼び出し側が明示する。

    不正な入力や不一致は ValueError になり、部分結果は返さない。
    返すのは観測量だけで、照合の成功は TA12 の受入や登録可能を
    意味しない。
    """
    # 対応表の不備は、他の入力の複製に失敗する場合でも先に報告する。
    _validate_sources(expected_episode_ids, source_by_episode)

    (sidecar_rows, provenance_rows, sources, harvest_sources,
     handover_state_keys, required_fields_by_source, segments,
     subtypes_by_segment, placements, teacher_terminals) = deepcopy(
        (sidecar_rows, provenance_rows, sources, harvest_sources,
         handover_state_keys, required_fields_by_source, segments,
         subtypes_by_segment, placements, teacher_terminals))

    episode_ids, conversion, index = _check_converted_index(
        source, converted, expected_episode_ids=expected_episode_ids,
        column_order=column_order, action_column=action_column,
        state_keys=state_keys, numeric_tolerance=numeric_tolerance,
        expected_fingerprints=expected_fingerprints,
        registration_mismatches=registration_mismatches, replay=replay,
        source_by_episode=source_by_episode,
    )
    provenance = check_episode_provenance(
        index, sidecar_rows, provenance_rows, sources=sources,
        harvest_sources=harvest_sources, state_keys=handover_state_keys,
        required_fields_by_source=required_fields_by_source,
        segments=segments, subtypes_by_segment=subtypes_by_segment,
        placements=placements, teacher_terminals=teacher_terminals,
    )
    return {
        'schema_version': 1,
        'episode_ids': episode_ids,
        'conversion': conversion,
        'provenance': provenance,
    }
