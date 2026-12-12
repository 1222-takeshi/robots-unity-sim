import importlib.util
import os

import pytest

pytest.importorskip('launch_ros')
from launch import LaunchContext  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))


@pytest.fixture(scope='module')
def mod():
    spec = importlib.util.spec_from_file_location(
        'so101_launch',
        os.path.join(HERE, '..', 'launch', 'so101.launch.py'))
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def _ctx(**cfg):
    ctx = LaunchContext()
    base = {'mode': 'mock', 'real_enable': 'false', 'port': '/dev/null',
            'calibration_file': 'x.yaml', 'rate_hz': '50.0',
            'max_velocity_rad_s': '2.0', 'sim_clock': 'false',
            'stop_deadline_rationale_file': ''}
    ctx.launch_configurations.update(dict(base, **cfg))
    return ctx


def test_real_without_real_enable_is_refused(mod):
    with pytest.raises(RuntimeError, match='real_enable'):
        mod._setup(_ctx(mode='real'))


def test_unknown_mode_is_refused(mod):
    with pytest.raises(RuntimeError, match='mode'):
        mod._setup(_ctx(mode='replay'))


# R-06(b): launch の既定値で実機の速度上限を決めない。real は max_velocity_rad_s を明示しないと起動しない。
def test_real_without_an_explicit_max_velocity_is_refused(mod):
    with pytest.raises(RuntimeError, match='max_velocity_rad_s'):
        mod._setup(_ctx(mode='real', real_enable='true', max_velocity_rad_s=''))


def test_real_with_an_explicit_max_velocity_is_accepted(mod):
    actions = mod._setup(_ctx(mode='real', real_enable='true', max_velocity_rad_s='1.5'))
    assert actions


def test_mock_without_an_explicit_max_velocity_is_accepted(mod):
    assert mod._setup(_ctx(mode='mock', max_velocity_rad_s=''))


def test_the_launch_argument_has_no_default_value(mod):
    ld = mod.generate_launch_description()
    arg = [e for e in ld.entities if getattr(e, 'name', None) == 'max_velocity_rad_s'][0]
    assert ''.join(t.perform(None) for t in arg.default_value) == ''


# R-06(f): 根拠文書の場所は launch 引数で node へ渡す。引数に既定値は持たせない（標準の置き場所は node が探す）。
def test_real_with_a_rationale_file_is_accepted(mod):
    assert mod._setup(_ctx(mode='real', real_enable='true', max_velocity_rad_s='1.5',
                           stop_deadline_rationale_file='/tmp/rationale.md'))


def test_the_rationale_argument_has_no_default_value(mod):
    ld = mod.generate_launch_description()
    arg = [e for e in ld.entities if getattr(e, 'name', None) == 'stop_deadline_rationale_file'][0]
    assert ''.join(t.perform(None) for t in arg.default_value) == ''


# プロファイル欠落時の扱いを原則（個体欠落はエラー停止、
# 型式既定の自動探索が見つからない場合は警告して継続）に合わせる。
def _log_texts(actions, ctx):
    from launch.actions import LogInfo
    return [''.join(s.perform(ctx) for s in a.msg)
            for a in actions if isinstance(a, LogInfo)]


def test_unit_profile_missing_is_refused(mod):
    with pytest.raises(RuntimeError, match='unit_profile'):
        mod._setup(_ctx(mode='mock', unit_profile='/nonexistent/unit.yaml'))


def test_type_profile_not_found_warns_and_continues(mod, monkeypatch):
    monkeypatch.setattr(mod, '_find_type_profile', lambda: '')
    ctx = _ctx(mode='mock', type_profile='')
    actions = mod._setup(ctx)
    assert actions
    assert any('warning' in t and 'type profile' in t
               for t in _log_texts(actions, ctx))


def test_unit_profile_existing_is_accepted(mod, tmp_path):
    unit = tmp_path / 'unit.yaml'
    unit.write_text('/**:\n  ros__parameters: {}\n', encoding='utf-8')
    assert mod._setup(_ctx(mode='mock', unit_profile=str(unit)))


# R-05: use_sim_time を true にできるのは sim だけ。mock / real で sim_clock を真にしたら起動しない。
@pytest.mark.parametrize('value', ['true', 'True', '1', 'yes'])
def test_mock_with_sim_clock_is_refused(mod, value):
    with pytest.raises(RuntimeError, match='sim_clock.*mode:=mock'):
        mod._setup(_ctx(mode='mock', sim_clock=value))


def test_real_with_sim_clock_is_refused(mod):
    with pytest.raises(RuntimeError, match='sim_clock.*mode:=real'):
        mod._setup(_ctx(mode='real', real_enable='true', max_velocity_rad_s='1.5',
                        sim_clock='true'))


@pytest.mark.parametrize('mode', ['mock', 'real'])
@pytest.mark.parametrize(('value', 'message'), [
    ('true', 'use_sim_time:=true is refused'),
    (' True ', 'use_sim_time:=true is refused'),
    ('yes', 'use_sim_time must be true or false'),
    ('1', 'use_sim_time must be true or false'),
])
def test_wall_clock_mode_rejects_use_sim_time_override(mod, mode, value, message):
    with pytest.raises(RuntimeError, match=message):
        mod._setup(_ctx(mode=mode, real_enable='true', use_sim_time=value))


@pytest.mark.parametrize('mode', ['mock', 'real'])
@pytest.mark.parametrize('value', ['', 'false', ' False '])
def test_wall_clock_mode_accepts_use_sim_time_false(mod, mode, value):
    assert mod._setup(_ctx(mode=mode, real_enable='true', use_sim_time=value))
