from so101_hardware import scan


def test_scan_mock_lists_all_ids(capsys):
    assert scan.main(['--mock']) == 0
    assert 'found: 1, 2, 3, 4, 5, 6' in capsys.readouterr().out


def test_scan_mock_set_id(capsys):
    assert scan.main(['--mock', '--set-id', '1', '9']) == 0
    assert 'ok' in capsys.readouterr().out
