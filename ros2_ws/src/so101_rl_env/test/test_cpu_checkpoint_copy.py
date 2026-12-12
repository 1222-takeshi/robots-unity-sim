"""合成チェックポイントで CPU コピー変換部品を確認する（実データ不使用）。"""

import os

import pytest

from so101_rl_env import cpu_checkpoint_copy
from so101_rl_env.cpu_checkpoint_copy import CpuCopyError, copy_checkpoint_with_cpu_device
from so101_rl_env.run_manifest import verify_readiness


def make_source(tmp_path, config=b'{"device": "cuda", "steps": 3}'):
    source = tmp_path / "original"
    (source / "nested").mkdir(parents=True)
    (source / "config.json").write_bytes(config)
    (source / "nested" / "weights.bin").write_bytes(b"\x00\xff\x10" * 64)
    return source


def snapshot(root):
    return {
        path.relative_to(root).as_posix(): path.read_bytes()
        for path in sorted(root.rglob("*")) if path.is_file()
    }


@pytest.mark.parametrize("device", ["cuda", "cuda:2"])
def test_cpu_copy_passes_existing_verifier(tmp_path, device):
    config = (
        '{\n  "nested": {"device": "cuda:9"},\n'
        f'  "device" : "{device}",\n'
        '  "rate": 0.123456789012345678901234567890,\n  "name": "\\u00e9"\n}\n'
    ).encode()
    source = make_source(tmp_path, config)
    (source / ".git").mkdir()
    (source / ".git" / "HEAD").write_bytes(b"ref: x\n")
    (source / "empty").mkdir()
    before = snapshot(source)

    destination = copy_checkpoint_with_cpu_device(source, tmp_path / "copy")

    result = verify_readiness(source, destination)
    assert result["ok"] and result["reasons"] == []
    assert result["details"] == {"as_received_diff": [], "config_diff": ["device"]}
    assert set(snapshot(destination)) == set(before) | {"config.json.as_received"}
    assert (destination / "config.json.as_received").read_bytes() == config
    # トップレベルの値トークン以外（入れ子の device・高精度小数・整形・
    # エスケープ）はバイト単位でそのまま。
    assert (destination / "config.json").read_bytes() == config.replace(
        f'"device" : "{device}"'.encode(), b'"device" : "cpu"')
    assert (destination / "nested" / "weights.bin").read_bytes() == before["nested/weights.bin"]
    assert (destination / "empty").is_dir()
    assert snapshot(source) == before


@pytest.mark.parametrize("config", [
    b'{"device": "cpu"}',
    b'{"device": "mps"}',
    b'{"device": "cuda:-1"}',
    b'{"device": "cuda:x"}',
    b'{"device": 0}',
    b'{"steps": 3}',
    b'{"device": "cuda", "device": "cuda"}',
    b'{"device": "cuda", "n": {"a": 1, "a": 2}}',
    b'{"device": "cuda", "x": NaN}',
    b'{"device": "cuda", "x": Infinity}',
    b'{"device": "cuda", "x": -Infinity}',
    b'["cuda"]',
    b'not json',
])
def test_rejects_configs(tmp_path, config):
    source = make_source(tmp_path, config)
    with pytest.raises(CpuCopyError):
        copy_checkpoint_with_cpu_device(source, tmp_path / "copy")
    assert not os.path.lexists(tmp_path / "copy")


def test_rejects_missing_config_and_reserved_name(tmp_path):
    source = make_source(tmp_path)
    (source / "config.json").unlink()
    with pytest.raises(CpuCopyError):
        copy_checkpoint_with_cpu_device(source, tmp_path / "copy")
    (source / "config.json").write_bytes(b'{"device": "cuda"}')
    (source / "config.json.as_received").write_bytes(b"{}")
    with pytest.raises(CpuCopyError):
        copy_checkpoint_with_cpu_device(source, tmp_path / "copy")


def test_rejects_symlinks_and_non_regular_files(tmp_path):
    source = make_source(tmp_path)
    (source / "link").symlink_to(source / "config.json")
    with pytest.raises(CpuCopyError):
        copy_checkpoint_with_cpu_device(source, tmp_path / "copy")
    (source / "link").unlink()
    root_link = tmp_path / "root-link"
    root_link.symlink_to(source, target_is_directory=True)
    with pytest.raises(CpuCopyError):
        copy_checkpoint_with_cpu_device(root_link, tmp_path / "copy")
    if not hasattr(os, "mkfifo"):
        pytest.skip("mkfifo がありません")
    os.mkfifo(source / "pipe")
    with pytest.raises(CpuCopyError):
        copy_checkpoint_with_cpu_device(source, tmp_path / "copy")


def test_rejects_dangerous_destinations(tmp_path):
    source = make_source(tmp_path)
    (tmp_path / "copy").mkdir()
    (tmp_path / "dangling").symlink_to(tmp_path / "nowhere")
    for destination in (tmp_path / "copy", tmp_path / "dangling", source,
                        source / "inner", source / "nested" / "x"):
        with pytest.raises(CpuCopyError):
            copy_checkpoint_with_cpu_device(source, destination)


def test_copy_failure_leaves_no_destination(tmp_path, monkeypatch):
    source = make_source(tmp_path)

    def fail(*args):
        raise OSError("synthetic copy failure")

    monkeypatch.setattr(cpu_checkpoint_copy.shutil, "copyfile", fail)
    with pytest.raises(OSError):
        copy_checkpoint_with_cpu_device(source, tmp_path / "copy")
    assert sorted(p.name for p in tmp_path.iterdir()) == ["original"]


def test_verification_failure_leaves_no_destination(tmp_path, monkeypatch):
    source = make_source(tmp_path)
    monkeypatch.setattr(
        cpu_checkpoint_copy, "verify_readiness",
        lambda *args: {"ok": False, "reasons": ["extra_file:x"], "details": {}})
    with pytest.raises(CpuCopyError, match="extra_file:x"):
        copy_checkpoint_with_cpu_device(source, tmp_path / "copy")
    assert sorted(p.name for p in tmp_path.iterdir()) == ["original"]


def forbid_staging_and_copy(monkeypatch):
    """事前拒否であることを、staging 作成もコピーも呼ばれない形で固定する。"""
    def fail(*args, **kwargs):
        raise AssertionError("危険配置の拒否前に staging / コピーが呼ばれた")

    monkeypatch.setattr(cpu_checkpoint_copy.tempfile, "mkdtemp", fail)
    monkeypatch.setattr(cpu_checkpoint_copy.shutil, "copyfile", fail)


def test_rejects_destination_inside_source_via_trailing_dotdot(tmp_path, monkeypatch):
    source = make_source(tmp_path)
    before = snapshot(source)
    forbid_staging_and_copy(monkeypatch)
    with pytest.raises(CpuCopyError):
        copy_checkpoint_with_cpu_device(source / "nested" / "..", source / "inner")
    assert snapshot(source) == before
    assert not os.path.lexists(source / "inner")
    # 末尾 .. の正規化は、原本の外への正当なコピーまでは拒否しない。
    monkeypatch.undo()
    destination = copy_checkpoint_with_cpu_device(
        source / "nested" / "..", tmp_path / "copy")
    assert verify_readiness(source, destination)["ok"]


def test_rejects_case_variant_destination_inside_source(tmp_path, monkeypatch):
    source = make_source(tmp_path)
    alias = tmp_path / "ORIGINAL"
    if not alias.exists() or not os.path.samefile(source, alias):
        pytest.skip("大文字小文字を区別するファイルシステムでは別名にならない")
    before = snapshot(source)
    forbid_staging_and_copy(monkeypatch)
    with pytest.raises(CpuCopyError):
        copy_checkpoint_with_cpu_device(source, alias / "inner")
    assert snapshot(source) == before
    assert not os.path.lexists(source / "inner")


def test_rejects_alias_destination_by_ancestor_identity(tmp_path, monkeypatch):
    # CI / Linux では大文字小文字が区別され、ディレクトリのハードリンクも
    # 作れないため実物の別名を用意できない。同一性の答えだけを差し替え、
    # 字面が異なる既存祖先でもガードが同一性を引き、コピー前に拒否する
    # 配線自体を確認する。実ファイルシステムでの別名は上のテストが担う。
    source = make_source(tmp_path)
    alias = tmp_path / "alias"
    alias.mkdir()
    real_samefile = os.path.samefile

    def samefile(first, second):
        if real_samefile(first, source) and real_samefile(second, alias):
            return True
        return real_samefile(first, second)

    monkeypatch.setattr(cpu_checkpoint_copy.os.path, "samefile", samefile)
    before = snapshot(source)
    forbid_staging_and_copy(monkeypatch)
    with pytest.raises(CpuCopyError):
        copy_checkpoint_with_cpu_device(source, alias / "inner")
    assert snapshot(source) == before
    assert list(alias.iterdir()) == []


def test_long_destination_name(tmp_path):
    source = make_source(tmp_path)
    destination = copy_checkpoint_with_cpu_device(source, tmp_path / ("c" * 240))
    assert destination.is_dir()
    assert verify_readiness(source, destination)["ok"]
