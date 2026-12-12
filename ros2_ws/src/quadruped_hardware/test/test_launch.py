import importlib.util
import os

import pytest

pytest.importorskip('launch_ros')
from launch import LaunchContext  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))


@pytest.fixture(scope='module')
def mod():
    spec = importlib.util.spec_from_file_location(
        'quadruped_launch',
        os.path.join(HERE, '..', 'launch', 'quadruped.launch.py'))
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def _ctx(**cfg):
    ctx = LaunchContext()
    base = {'mode': 'mock', 'real_enable': 'false',
            'calibration_file': 'x.yaml', 'rate_hz': '50.0',
            'max_velocity_rad_s': '2.0'}
    ctx.launch_configurations.update(dict(base, **cfg))
    return ctx


def test_sim_is_refused_until_the_unity_asset_exists(mod):
    with pytest.raises(RuntimeError, match='sim'):
        mod._setup(_ctx(mode='sim'))


def test_unknown_mode_is_refused(mod):
    with pytest.raises(RuntimeError, match='mode'):
        mod._setup(_ctx(mode='replay'))


def test_real_without_real_enable_is_refused(mod):
    with pytest.raises(RuntimeError, match='real_enable'):
        mod._setup(_ctx(mode='real'))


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
