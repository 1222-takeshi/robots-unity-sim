import os

import pytest

from sim2real_bringup import graph

ALLOWLIST = os.path.join(os.path.dirname(__file__), '..', 'config', 'modes_allowlist.yaml')

BASE = {
    'topics': {'/joint_states': 'sensor_msgs/msg/JointState', '/rosout': 'rcl_interfaces/msg/Log',
               '/parameter_events': 'rcl_interfaces/msg/ParameterEvent'},
    'qos': {'/joint_states': ['RELIABLE/VOLATILE']},
    'services': {'/x/get_parameters': 'rcl_interfaces/srv/GetParameters', '/reset': 'std_srvs/srv/Empty'},
    'frame_ids': {'/joint_states': []},
}


def clone(**over):
    g = {k: dict(v) for k, v in BASE.items()}
    for k, v in over.items():
        g[k].update(v)
    return g


def test_allowlist_is_small_and_every_item_has_a_reason():
    allow = graph.load_allowlist(ALLOWLIST)
    assert 0 < len(allow) <= graph.MAX_ALLOWLIST
    assert all(it['reason'] for it in allow)


def test_allowlist_without_reason_is_rejected(tmp_path):
    p = tmp_path / 'a.yaml'
    p.write_text('allow:\n  - {pattern: /x, modes: [sim]}\n')
    with pytest.raises(ValueError):
        graph.load_allowlist(str(p))


def test_allowlist_over_ten_items_is_rejected(tmp_path):
    p = tmp_path / 'a.yaml'
    items = ''.join(f'  - {{pattern: /t{i}, modes: [sim], reason: r}}\n' for i in range(11))
    p.write_text('allow:\n' + items)
    with pytest.raises(ValueError):
        graph.load_allowlist(str(p))


def test_identical_graphs_have_empty_diff_ignoring_rosout_and_param_services():
    a, b = clone(), clone()
    b['topics']['/rosout'] = 'other'
    b['services']['/y/set_parameters'] = 'rcl_interfaces/srv/SetParameters'
    assert graph.diff(a, 'mock', b, 'sim', []) == []


@pytest.mark.parametrize('section,key,value', [
    ('topics', '/extra', 'std_msgs/msg/String'),
    ('topics', '/joint_states', 'sensor_msgs/msg/Imu'),
    ('qos', '/joint_states', ['BEST_EFFORT/VOLATILE']),
    ('qos', '/joint_states', ['RELIABLE/VOLATILE0']),
    ('services', '/other', 'std_srvs/srv/Empty'),
    ('frame_ids', '/joint_states', ['base_link']),
])
def test_each_kind_of_difference_is_reported(section, key, value):
    d = graph.diff(clone(), 'mock', clone(**{section: {key: value}}), 'sim', [])
    assert d and d[0][0] == section and d[0][1] == key


def test_allowlisted_item_is_only_removed_for_listed_modes():
    allow = graph.load_allowlist(ALLOWLIST)
    sim = clone(topics={'/clock': 'rosgraph_msgs/msg/Clock'}, qos={'/clock': ['RELIABLE/VOLATILE']})
    assert graph.diff(sim, 'sim', clone(), 'mock', allow) == []
    assert graph.diff(sim, 'mock', clone(), 'real', allow) != []   # mock が /clock を出したら差になる
