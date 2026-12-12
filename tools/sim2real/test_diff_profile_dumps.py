"""ROS を使わず、合成した JSON ダンプで差分とハッシュを確かめる。"""
import hashlib

import pytest

from diff_profile_dumps import compare_dumps, load_dump, main, profile_hash


def write_dump(tmp_path, name, content):
    path = tmp_path / name
    path.write_text(content, encoding='utf-8')
    return path


def test_identical_dumps(tmp_path, capsys):
    content = '{"vehicle.wheel_diameter_m": 0.15}'
    old = write_dump(tmp_path, 'old.json', content)
    new = write_dump(tmp_path, 'new.json', content)

    assert main([str(old), str(new)]) == 0
    expected_hash = profile_hash(load_dump(old))
    assert profile_hash(load_dump(new)) == expected_hash
    assert capsys.readouterr().out.splitlines() == [
        f'旧ダンプのハッシュ: {expected_hash}',
        f'新ダンプのハッシュ: {expected_hash}',
        '追加:', '削除:', '変更:', '差分なし',
    ]


def test_added_removed_changed(tmp_path, capsys):
    old = write_dump(tmp_path, 'old.json', '{"vehicle": {"diameter": 1, "legacy": 2}}')
    new = write_dump(tmp_path, 'new.json', '{"vehicle.diameter": 1.5, "vehicle.width": 3}')

    assert compare_dumps(load_dump(old), load_dump(new)) == (
        ['vehicle.width'], ['vehicle.legacy'], [('vehicle.diameter', '1', '1.5')],
    )
    assert main([str(old), str(new)]) == 1
    assert capsys.readouterr().out.splitlines()[2:] == [
        '追加:', '  vehicle.width',
        '削除:', '  vehicle.legacy',
        '変更:', '  vehicle.diameter: 1 → 1.5',
    ]


def test_nested_and_flat_dumps_match(tmp_path):
    nested = write_dump(tmp_path, 'nested.json', '{"vehicle": {"wheel": {"count": 1}}}')
    flat = write_dump(tmp_path, 'flat.json', '{"vehicle.wheel.count": 1.0}')

    assert load_dump(nested) == {'vehicle.wheel.count': '1'}
    assert compare_dumps(load_dump(nested), load_dump(flat)) == ([], [], [])
    assert main([str(nested), str(flat)]) == 0


def test_hash_matches_canonical_text(tmp_path):
    path = write_dump(
        tmp_path, 'dump.json',
        '{"z": {"label": "車輪", "count": 2.0}, "a": 0.125, "limit": 1e15, "offset": -2}',
    )
    canonical = 'z.label=車輪\nz.count=2\na=0.125\nlimit=1000000000000000.0\noffset=-2'
    expected = hashlib.sha256(canonical.encode('utf-8')).hexdigest()[:12]
    assert profile_hash(load_dump(path)) == expected


@pytest.mark.parametrize('content', [
    None,
    '{"broken":',
    '[]',
    '{"value": []}',
    '{"value": {}}',
    '{"value": true}',
    '{"value": null}',
    '{"value": NaN}',
    '{"value": 1e400}',
    '{"value": 1, "value": 2}',
    '{"vehicle.diameter": 1, "vehicle": {"diameter": 2}}',
])
def test_input_errors(tmp_path, capsys, content):
    old = write_dump(tmp_path, 'old.json', '{}')
    new = tmp_path / 'new.json'
    if content is not None:
        new.write_text(content, encoding='utf-8')

    assert main([str(old), str(new)]) == 2
    captured = capsys.readouterr()
    assert captured.out == ''
    assert str(new) in captured.err
