"""保存済みロールアウト記録の集合の読み戻しと、画像実体つきの生観測。

記録と画像保存先の組を呼び出し側の明示のまま受け取り、読み戻しと検証は
rollout_record の load_record と rollout_image_store の
load_rollout_images に任せ、集合の観測は rollout_record_set_report に
任せる。既存の集合報告は画像参照の文字列の一致だけを数え、実体を
照合しないため、このモジュールは参照ごとの実体の指紋とバイト数の
観測を加えてその限界を補う。

返すのは生観測だけで、合否・完了・登録可否は判定せず、gate_profile は
解釈しない。画像採番の正式形、画像形式、件数、試料数、許容値、
ゲート規則、保存配置は固定しない。
バイト列がその状態の描画であることは検証せず、ファイルと指紋の整合を
超える真正性は証明しない。合成データでの確認は、TA1 の実確認や
登録可否を意味しない。
"""

import hashlib
import os
from pathlib import Path

from .exclusion_manifest import _require
from .rollout_image_store import load_rollout_images
from .rollout_record import load_record
from .rollout_record_set_report import report_rollout_record_set

SCHEMA_VERSION = 1
_PATH_KEYS = ('record_path', 'image_directory')


def _path_text(value, name):
    _require(isinstance(value, (str, os.PathLike)), f'{name} は str か os.PathLike が必要です')
    text = os.fspath(value)
    _require(isinstance(text, str) and text, f'{name} は空でない文字列のパスが必要です')
    return text


def _copied_entries(entries):
    """形を検査し、(記録パス, 画像ディレクトリ) の写しの列を返す。"""
    _require(isinstance(entries, (list, tuple)), 'entries は list か tuple が必要です')
    copied = []
    for entry in entries:
        _require(isinstance(entry, dict) and entry.keys() == set(_PATH_KEYS),
                 'entries の要素は record_path と image_directory だけを持つ dict が必要です')
        copied.append(tuple(_path_text(entry[key], key) for key in _PATH_KEYS))
    return copied


def _resolved_path(text, name):
    """パスを解決する。シンボリックリンクの循環は ValueError にする。"""
    try:
        return Path(text).resolve()
    except RuntimeError as error:
        raise ValueError(f'{name} のシンボリックリンクが循環しています: {text}') from error


def _require_distinct_paths(paths):
    """同じ種類のパスが同じ実体を指す入力を拒否する。"""
    for position, key in enumerate(_PATH_KEYS):
        resolved = [_resolved_path(pair[position], key) for pair in paths]
        _require(len(set(resolved)) == len(resolved), f'{key} が重複しています')


def _image_entity(index, task_id, images):
    """記録1件の画像実体を、参照の昇順の指紋とバイト数にする。"""
    found = [dict(image_ref=ref, sha256=hashlib.sha256(images[ref]).hexdigest(),
                  size_bytes=len(images[ref])) for ref in sorted(images)]
    return dict(input_index=index, task_id=task_id, images=found,
                total_size_bytes=sum(image['size_bytes'] for image in found))


def _cross_record_entities(entities):
    """2件以上の入力記録に現れる参照の実体を、参照の昇順で返す。"""
    refs = {}
    for entity in entities:
        for image in entity['images']:
            refs.setdefault(image['image_ref'], []).append(
                dict(input_index=entity['input_index'], task_id=entity['task_id'],
                     sha256=image['sha256'], size_bytes=image['size_bytes']))
    cross = []
    for ref in sorted(refs):
        if len(refs[ref]) > 1:
            digests = sorted({found['sha256'] for found in refs[ref]})
            cross.append(dict(image_ref=ref, distinct_sha256=digests,
                              same_bytes=len(digests) == 1, occurrences=refs[ref]))
    return cross


def report_stored_rollout_record_set(entries, *, expected_task_ids):
    """保存済みの記録と画像を読み戻し、入力順で決定的な生観測の辞書を返す。

    entries は ``record_path`` と ``image_directory`` を持つ dict の
    list か tuple で、空でもよい。解決後の記録パス同士、画像ディレクトリ
    同士の重複は読み込み前に ValueError とする。別ファイルの同じ task_id は
    拒否せず、record_set の観測に現れる。破損や不一致は読み込み側の例外を
    そのまま送出し、部分結果は返さない。

    画像のバイト列は返さず、記録1件ごとに指紋化して手放す。
    cross_record_image_entities の same_bytes は SHA-256 の一致で判定する。
    """
    paths = _copied_entries(entries)
    _require_distinct_paths(paths)
    records, entities = [], []
    for index, (record_path, image_directory) in enumerate(paths):
        # 解決後のパスを渡すとシンボリックリンクの拒否を迂回するため、元のパスで読む。
        record = load_record(record_path)
        entities.append(_image_entity(index, record['task_id'],
                                      load_rollout_images(image_directory, record)))
        records.append(record)
    return dict(
        schema_version=SCHEMA_VERSION,
        record_set=report_rollout_record_set(records, expected_task_ids=expected_task_ids),
        image_entities=entities,
        cross_record_image_entities=_cross_record_entities(entities))
