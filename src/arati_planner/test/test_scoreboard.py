"""Scorecard tests -- dedicated run folder + traceable metadata.

`log_scoreboard(json_path='auto', mission=...)` must land a JSON in the run
folder (ARATI_RUN_DIR, default ~/arati_runs), named per mission+timestamp,
carrying mission/timestamp/git_sha/counts/phases. Built without rclpy: the
method only touches self._scoreboard/_mission_start/log, so we construct via
object.__new__ and set those three.
"""

import json
import time as _time
from types import SimpleNamespace

from arati_planner import dsl_report
from arati_planner.dsl_report import _run_dir
from arati_planner.arati_dsl import AratiMission


def _board(entries):
    m = object.__new__(AratiMission)
    m._scoreboard = entries
    m._mission_start = _time.monotonic()
    m.log = SimpleNamespace(info=lambda *a, **k: None,
                            warning=lambda *a, **k: None)
    return m


def _entry(cmd, ok):
    return {'cmd': cmd, 'success': ok, 'elapsed': 1.0, 'msg': 'ok' if ok else 'x'}


def test_auto_writes_into_run_dir_with_mission_name(tmp_path, monkeypatch):
    monkeypatch.setenv('ARATI_RUN_DIR', str(tmp_path))
    m = _board([_entry('arm', True), _entry('vision_align', False)])

    m.log_scoreboard(json_path='auto', mission='task_gate')

    cards = list(tmp_path.glob('task_gate_*.json'))
    assert len(cards) == 1, cards
    payload = json.loads(cards[0].read_text())
    assert payload['mission'] == 'task_gate'
    assert payload['success_count'] == 1
    assert payload['fail_count'] == 1
    assert len(payload['phases']) == 2
    assert 'timestamp' in payload and 'git_sha' in payload


def test_explicit_path_still_honored(tmp_path):
    m = _board([_entry('arm', True)])
    out = tmp_path / 'custom.json'

    m.log_scoreboard(json_path=str(out), mission='demo')

    assert out.exists()
    assert json.loads(out.read_text())['mission'] == 'demo'


def test_missionless_auto_uses_generic_prefix(tmp_path, monkeypatch):
    monkeypatch.setenv('ARATI_RUN_DIR', str(tmp_path))
    _board([_entry('arm', True)]).log_scoreboard(json_path='auto')
    assert list(tmp_path.glob('mission_*.json'))


def test_run_dir_env_override_and_creation(tmp_path, monkeypatch):
    target = tmp_path / 'nested' / 'runs'
    monkeypatch.setenv('ARATI_RUN_DIR', str(target))
    assert _run_dir() == str(target)
    assert target.is_dir()


def test_git_sha_never_raises(monkeypatch):
    # Even if git is missing, the helper returns '' rather than raising.
    def _boom(*a, **k):
        raise FileNotFoundError('git')
    monkeypatch.setattr(dsl_report.subprocess, 'run', _boom)
    assert dsl_report._git_sha() == ''


def test_a_verb_that_raises_is_recorded_as_a_failure(tmp_path, monkeypatch):
    """The client RAISES on a refused goal (MoveFailed). The row used to be
    appended only after send() returned, so the verb that ended a run was
    missing and a failed mission's record read `fail_count: 0` (Kutum,
    out_and_back on the real board, 2026-12-10)."""
    import pytest
    from arati_planner.client import MoveFailed

    def refuse(cmd, **fields):
        raise MoveFailed(f'Goal "{cmd}" FAILED: arm: PREARM_REJECTED')

    m = _board([])
    m.client = SimpleNamespace(send=refuse, last_goal_id='')
    with pytest.raises(MoveFailed):
        m._send('arm', timeout=1.0)
    assert m._scoreboard and m._scoreboard[-1]['cmd'] == 'arm'
    assert m._scoreboard[-1]['success'] is False
    assert 'PREARM_REJECTED' in m._scoreboard[-1]['msg']

    monkeypatch.setenv('ARATI_RUN_DIR', str(tmp_path))
    m.log_scoreboard(json_path='auto', mission='out_and_back')
    payload = json.loads(next(tmp_path.glob('out_and_back_*.json')).read_text())
    assert payload['fail_count'] == 1


def test_a_kutum_release_names_its_commit(tmp_path):
    """A release is an rsync with no .git, so the record's git_sha was ''."""
    (tmp_path / '.kutum-deployed').write_text('f2af35bd from auv-dev 2026-12-10T11:00:21Z\n')
    deep = tmp_path / 'install' / 'arati_planner' / 'lib'
    deep.mkdir(parents=True)
    assert dsl_report._deployed_sha(str(deep)) == 'f2af35bd'
    assert dsl_report._deployed_sha(str(tmp_path.parent)) == ''


def test_a_verb_without_its_own_method_is_on_the_scoreboard():
    """`move_distance` fell through to the client, so bottom_track's scoreboard had
    every pause and turn and not one measured leg, failed ones included."""
    import pytest

    class Client:
        last_goal_id = 'abcdef0123'

        def send(self, cmd, **fields):
            if fields['target'] > 1.5:
                raise RuntimeError('lost the floor')
            return SimpleNamespace(success=True, message='completed', final_value=0.0, error_value=0.0)

    m = _board([])
    m.client = Client()
    m.move_distance(target=1.0, target_name='surge')
    with pytest.raises(RuntimeError):
        m.move_distance(target=2.0, target_name='surge')
    assert [(r['cmd'], r['success']) for r in m._scoreboard] == [
        ('move_distance', True), ('move_distance', False)]


def test_a_verb_without_its_own_method_takes_its_fields_in_order():
    """`move_distance(1.0, 'sway')` raised "<lambda>() takes 0 positional arguments"."""
    import pytest
    from arati_planner.client import by_name
    sent = []

    class Client:
        last_goal_id = 'abcdef0123'

        def send(self, cmd, **fields):
            sent.append((cmd, fields))
            return SimpleNamespace(success=True, message='', final_value=0.0, error_value=0.0)

    m = _board([])
    m.client = Client()
    m.move_distance(1.0, 'sway', timeout=20.0)
    assert sent == [('move_distance', {'target': 1.0, 'target_name': 'sway', 'timeout': 20.0})]
    with pytest.raises(TypeError, match='target given twice'):
        by_name('move_distance', (1.0,), {'target': 2.0})
    with pytest.raises(TypeError, match='9 unnamed arguments'):
        by_name('move_distance', (1,) * 9, {})


def test_a_field_a_verb_does_not_have_is_refused_with_the_ones_it_does():
    """drive(yaw=0.3) said "'Move_Goal' object has no attribute 'yaw'"."""
    import pytest
    pytest.importorskip('arati_interfaces')
    from arati_planner.client import AratiClient
    client = AratiClient.__new__(AratiClient)
    client._interrupt_tripped, client._task_deadline = False, None
    with pytest.raises(TypeError, match="drive has no 'yaw'; it takes .*yaw_rate"):
        client.send('drive', yaw=0.3)
