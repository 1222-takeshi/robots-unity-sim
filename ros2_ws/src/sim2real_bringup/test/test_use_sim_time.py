"""R-05: use_sim_time は mode で決まり、許されない上書きは拒否される。"""
import importlib.util
import os

import pytest

_p = os.path.join(os.path.dirname(__file__), '..', 'launch', 'bringup.launch.py')
_spec = importlib.util.spec_from_file_location('bringup_launch', _p)
bringup = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(bringup)


@pytest.mark.parametrize('mode,req,expected', [
    ('sim', '', False), ('sim', 'false', False), ('sim', 'true', True),
    ('replay', '', True), ('replay', 'true', True),
    ('mock', '', False), ('mock', 'false', False),
    ('real', '', False), ('real', 'false', False),
])
def test_allowed(mode, req, expected):
    assert bringup.resolve_use_sim_time(mode, req) is expected


@pytest.mark.parametrize('mode,req', [('mock', 'true'), ('real', 'true'), ('replay', 'false'), ('sim', 'maybe')])
def test_refused(mode, req):
    with pytest.raises(ValueError):
        bringup.resolve_use_sim_time(mode, req)
