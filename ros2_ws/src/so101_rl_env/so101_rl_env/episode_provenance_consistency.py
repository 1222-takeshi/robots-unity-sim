"""照合済みエピソード索引と申告来歴を対応づけ、観測量を集計する。

申告の真正性、候補・盤面IDと実台帳の対応、指紋と実体の対応、
定義台帳との一致は検証しない。座標と除外・予約台帳の照合、
色・テンプレートと指示文生成の照合、教師終端の実結果の確認も
行わない。実アダプタ、ファイルI/O、変換、再生は扱わない。
照合結果は技術受入（TA12）合格、A1完了、登録可能を意味しない。
"""

from collections import Counter

from .exclusion_manifest import _coordinate_key, _require
from .pickplace import COLORS
from .sidecar_consistency import check_sidecar_consistency
from .task_templates import TEMPLATE_IDS

_FIELDS = (
    'candidate_id', 'group_id', 'target_color', 'zone_color', 'template_id',
    'segment', 'subtype', 'placement', 'block_pos', 'draw_seed', 'draw_order',
    'policy_fingerprint', 'renderer_fingerprint', 'definition_fingerprint',
    'teacher_terminal',
)
_ROW_KEYS = {'episode_id', *_FIELDS}
_FINGERPRINTS = (
    'policy_fingerprint', 'renderer_fingerprint', 'definition_fingerprint',
)
_TEXT_FIELDS = ('candidate_id', 'group_id', *_FINGERPRINTS)


def _text(value, label):
    _require(type(value) is str and bool(value.strip()),
             f'{label}には空白だけではない文字列が必要です')


def _names(values, label):
    _require(type(values) is list, f'{label}にはlistが必要です')
    for value in values:
        _text(value, f'{label}の要素')
    _require(len(set(values)) == len(values), f'{label}に重複があります')


def _record(value, keys, label):
    _require(type(value) is dict
             and all(type(key) is str for key in value)
             and value.keys() == keys,
             f'{label}のキーが一致しません')


def _index_provenance(rows, indexed, required, vocabularies, subtypes):
    _require(type(rows) is list, 'provenance_rowsにはlistが必要です')
    matched = {}
    for i, row in enumerate(rows):
        label = f'provenance_rows[{i}]'
        _record(row, _ROW_KEYS, label)
        episode_id = row['episode_id']
        _text(episode_id, f'{label}.episode_id')
        _require(episode_id not in matched,
                 f'{label}のepisode_idが重複しています')
        _require(episode_id in indexed,
                 f'{label}に対応するエピソードがありません')
        for field in required[indexed[episode_id]]:
            _require(row[field] is not None,
                     f'{label}.{field}はこのソースでは必須です')
        _validate_fields(row, label, vocabularies, subtypes)
        matched[episode_id] = row
    _require(matched.keys() == indexed.keys(),
             '来歴行が欠けているエピソードがあります')
    return matched


def _validate_fields(row, label, vocabularies, subtypes):
    for field in _TEXT_FIELDS:
        if row[field] is not None:
            _text(row[field], f'{label}.{field}')
    for field, vocabulary in vocabularies.items():
        value = row[field]
        if value is not None:
            _require(type(value) is str and value in vocabulary,
                     f'{label}.{field}が語彙にありません')
    subtype, segment = row['subtype'], row['segment']
    if subtype is not None:
        _require(segment is not None and type(subtype) is str
                 and subtype in subtypes[segment],
                 f'{label}.subtypeが対応する区間の語彙にありません')
    position = row['block_pos']
    if position is not None:
        _require(type(position) is list,
                 f'{label}.block_posにはlistが必要です')
        _coordinate_key(position, f'{label}.block_pos')
    seed, order = row['draw_seed'], row['draw_order']
    if seed is not None:
        _require(type(seed) is int, f'{label}.draw_seedは整数が必要です')
    if order is not None:
        _require(type(order) is int and order >= 0,
                 f'{label}.draw_orderは非負の整数が必要です')


def _counts(rows, field, vocabulary):
    counts = Counter(row[field] for row in rows)
    return {value: counts[value] for value in vocabulary}


def _distinct(rows, field):
    return {row[field] for row in rows if row[field] is not None}


def _summarize(rows, vocabularies, subtypes):
    presence = {}
    for field in _FIELDS:
        present = sum(row[field] is not None for row in rows)
        presence[field] = {'present': present, 'none': len(rows) - present}
    subtype_counts = Counter((row['segment'], row['subtype']) for row in rows)
    return {
        'episodes': len(rows),
        'field_presence': presence,
        'candidate_id_count': len(_distinct(rows, 'candidate_id')),
        'group_id_count': len(_distinct(rows, 'group_id')),
        **{f'{field}s': sorted(_distinct(rows, field))
           for field in _FINGERPRINTS},
        'segment_counts': _counts(rows, 'segment', vocabularies['segment']),
        'subtype_counts': {
            segment: {subtype: subtype_counts[segment, subtype]
                      for subtype in subtypes[segment]}
            for segment in vocabularies['segment']
        },
        'placement_counts': _counts(rows, 'placement',
                                    vocabularies['placement']),
        'teacher_terminal_counts': _counts(rows, 'teacher_terminal',
                                           vocabularies['teacher_terminal']),
        'target_color_counts': _counts(rows, 'target_color', COLORS),
        'zone_color_counts': _counts(rows, 'zone_color', COLORS),
        'template_counts': _counts(rows, 'template_id', TEMPLATE_IDS),
    }


def check_episode_provenance(episodes, sidecar_rows, provenance_rows, *,
                             sources, harvest_sources, state_keys,
                             required_fields_by_source, segments,
                             subtypes_by_segment, placements,
                             teacher_terminals):
    """sidecar を先に照合し、エピソード順の来歴と観測量を返す。

    必須欄と語彙は呼び出し側が明示する。不正な入力は ValueError に
    なり、部分結果は返さない。入力は変更しない。

    申告の真正性、候補・盤面IDと実台帳の対応、指紋と実体の対応、
    定義台帳との一致、座標と除外・予約台帳、色・テンプレートと
    指示文生成、教師終端の実結果は検証しない。実アダプタ、
    ファイルI/O、変換、再生は扱わない。技術受入（TA12）合格、
    A1完了、登録可能を意味しない。
    """
    sidecar = check_sidecar_consistency(
        episodes, sidecar_rows, sources=sources,
        harvest_sources=harvest_sources, state_keys=state_keys,
    )
    label = 'required_fields_by_source'
    _record(required_fields_by_source, set(sources), label)
    for source, fields in required_fields_by_source.items():
        _names(fields, f'{label}[{source}]')
        _require(all(field in _FIELDS for field in fields),
                 f'{label}[{source}]に未知の欄があります')
    _names(segments, 'segments')
    _names(placements, 'placements')
    _names(teacher_terminals, 'teacher_terminals')
    _record(subtypes_by_segment, set(segments), 'subtypes_by_segment')
    for segment, subtypes in subtypes_by_segment.items():
        _names(subtypes, f'subtypes_by_segment[{segment}]')

    vocabularies = {
        'segment': segments,
        'placement': placements,
        'teacher_terminal': teacher_terminals,
        'target_color': COLORS,
        'zone_color': COLORS,
        'template_id': TEMPLATE_IDS,
    }
    indexed = {row['episode_id']: row['source'] for row in episodes}
    matched = _index_provenance(provenance_rows, indexed,
                                required_fields_by_source, vocabularies,
                                subtypes_by_segment)
    ordered = []
    by_source = {source: [] for source in sources}
    by_candidate, by_group = {}, {}
    for episode_id, source in indexed.items():
        row = matched[episode_id]
        result = {'episode_id': episode_id, 'source': source}
        result.update((field, row[field]) for field in _FIELDS)
        if result['block_pos'] is not None:
            result['block_pos'] = result['block_pos'].copy()
        ordered.append(result)
        by_source[source].append(result)
        for field, mapping in (('candidate_id', by_candidate),
                               ('group_id', by_group)):
            if row[field] is not None:
                mapping.setdefault(row[field], []).append(episode_id)
    return {
        'schema_version': 1,
        'sidecar': sidecar,
        'episode_ids': list(indexed),
        'episodes': ordered,
        'by_source': {
            source: _summarize(rows, vocabularies, subtypes_by_segment)
            for source, rows in by_source.items()
        },
        'episodes_by_candidate_id': by_candidate,
        'episodes_by_group_id': by_group,
    }
