"""`connect --support` prints the board's capability contract without a board (#611)."""
import json

from mongla_control.fc import srot_protocol as sp
from mongla_manager import srot_connect


def test_the_table_names_every_capability_and_its_state(capsys):
    assert srot_connect.main(['--support']) == 0
    out = capsys.readouterr().out
    for name, (state, _src, _note) in sp.BOARD_SUPPORT.items():
        assert any(line.split()[:2] == [name, state] for line in out.splitlines()), name


def test_the_json_form_is_the_same_table(capsys):
    assert srot_connect.main(['--support', '--json']) == 0
    data = json.loads(capsys.readouterr().out)
    assert data['mission_execution']['state'] == 'unavailable'
    assert set(data) == set(sp.BOARD_SUPPORT)
