"""diffdrive.launch.py のプロファイル欠落時の扱い。

原則（docs/sim2real/parameter_profiles.md §7.1）: 個体プロファイルを指定して
欠落した場合はエラーで止まる。型式既定の自動探索が見つからない場合は
警告を出して継続する。_setup を直接呼んで確かめる
（so101_hardware/test/test_launch.py と同じ流儀）。
"""
import importlib.util
import os

import pytest

pytest.importorskip('launch_ros')
from launch import LaunchContext  # noqa: E402
from launch.actions import LogInfo  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))


@pytest.fixture(scope='module')
def mod():
    spec = importlib.util.spec_from_file_location(
        'diffdrive_launch',
        os.path.join(HERE, '..', 'launch', 'diffdrive.launch.py'))
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def _ctx(**cfg):
    ctx = LaunchContext()
    base = {'mode': 'mock', 'real_enable': 'false',
            'type_profile': '', 'unit_profile': ''}
    ctx.launch_configurations.update(dict(base, **cfg))
    return ctx


def _log_texts(actions, ctx):
    return [''.join(s.perform(ctx) for s in a.msg)
            for a in actions if isinstance(a, LogInfo)]


def test_unit_profile_missing_is_refused(mod):
    with pytest.raises(RuntimeError, match='unit_profile'):
        mod._setup(_ctx(unit_profile='/nonexistent/unit.yaml'))


def test_type_profile_not_found_warns_and_continues(mod, monkeypatch):
    monkeypatch.setattr(mod, '_find_type_profile', lambda: '')
    ctx = _ctx()
    actions = mod._setup(ctx)
    assert actions
    assert any('warning' in t and 'type profile' in t
               for t in _log_texts(actions, ctx))


def test_unit_profile_existing_is_accepted(mod, tmp_path):
    unit = tmp_path / 'unit.yaml'
    unit.write_text('/**:\n  ros__parameters: {}\n', encoding='utf-8')
    assert mod._setup(_ctx(unit_profile=str(unit)))


def test_normal_setup_has_no_warning(mod):
    ctx = _ctx()
    actions = mod._setup(ctx)
    assert actions
    assert not any('warning' in t for t in _log_texts(actions, ctx))
