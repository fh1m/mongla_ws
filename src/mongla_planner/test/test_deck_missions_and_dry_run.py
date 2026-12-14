"""The operator's own missions: made on the deck, checked dry, guarded like ours."""
import sys
from types import SimpleNamespace as NS

import pytest

from mongla_planner import dry_run, mission, preflight
from mongla_planner.missions import discover, pool_route


@pytest.fixture
def deck(tmp_path, monkeypatch):
    monkeypatch.setenv('MONGLA_DECK_MISSIONS', str(tmp_path))
    return tmp_path


def _write(deck, body, name='mine'):
    (deck / f'{name}.py').write_text('def run(mongla, log=None):\n' + body)
    return discover()[name]


def _plan(fn, **kw):
    lines = []
    return dry_run.run('mine', fn, out=lines.append, **kw), '\n'.join(lines)


def test_a_deck_file_is_a_mission_and_replaces_a_packaged_one_out_loud(deck, capsys):
    _write(deck, '    mongla.arm()\n')
    assert {'mine', 'pool_route'} <= set(discover())
    assert capsys.readouterr().err == ''
    _write(deck, '    mongla.arm()\n', name='pool_route')
    assert str(deck) in capsys.readouterr().err


def test_a_broken_deck_file_does_not_hide_the_others(deck):
    (deck / 'bad.py').write_text('def run(:\n')
    found = discover()
    assert 'bad' not in found and 'pool_route' in found


def test_a_copy_keeps_the_depth_guard_of_the_file_it_came_from(deck, monkeypatch):
    mission.new_mission('my_route', 'pool_route', discover())
    fn = discover()['my_route']
    assert preflight.mission_depth_bound(fn) == pool_route.MAX_DEPTH_M
    assert fn.__module__ not in sys.modules          # loaded by path: the old lookup failed here
    for limit, says in ((0.0, 'did not report an active'), (3.0, 'deeper than this mission')):
        monkeypatch.setattr(preflight, '_manager_param', lambda *_a, limit=limit: limit)
        with pytest.raises(RuntimeError, match=says):
            preflight.run(None, None, None, fn, allow_no_height=False)


def test_new_never_overwrites_and_refuses_a_bad_name(deck):
    mission.new_mission('my_route', 'pool_route', discover())
    with pytest.raises(FileExistsError):
        mission.new_mission('my_route', 'pool_route', discover())
    for bad in ('../x', 'My_Route', '_x', '1a', ''):
        with pytest.raises(ValueError):
            mission.new_mission(bad, 'pool_route', discover())


def test_the_route_is_the_one_asked_for():
    """0.4 m, 3 s, forward 3 s, twice 90 clockwise, forward 3 s, 5 s, surface."""
    code, text = _plan(pool_route.run)
    assert code == 0, text
    client = dry_run._Client()
    from mongla_planner.mongla_dsl import MonglaMission
    m = MonglaMission(client, NS(info=lambda *_: None, warning=lambda *_: None))
    m.countdown_s = 0
    pool_route.run(m)
    got = [(c, f.get('target', f.get('duration'))) for c, f in client.sent]
    assert got == [('mission_reset', None), ('arm', None), ('set_depth', -0.4), ('pause', 3.0),
                   ('move_forward', 3.0), ('yaw_right', 90.0), ('yaw_right', 90.0),
                   ('move_forward', 3.0), ('pause', 5.0), ('surface', None), ('disarm', None)]


def test_every_failure_on_the_route_still_surfaces_then_disarms():
    for verb in ('set_depth', 'pause', 'move_forward', 'yaw_right', 'surface'):
        sent = []

        class M:
            def __getattr__(self, name):
                def call(*_a, **_k):
                    sent.append(name)
                    if name == verb:
                        raise RuntimeError(verb)
                return call
        with pytest.raises(RuntimeError):
            pool_route.run(M())
        assert sent[-2:] == ['surface', 'disarm'], verb


@pytest.mark.parametrize('body,says', [
    ('    mongla.arm()\n    mongla.move_foward(3)\n', "no command 'move_foward'"),
    ('    mongla.move_forward(3)\n    mongla.surface()\n', 'while disarmed'),
    ('    mongla.arm()\n    mongla.surface()\n    mongla.pause(1)\n    mongla.disarm()\n', 'after surface'),
    ('    mongla.arm()\n    mongla.disarm()\n', 'never calls surface'),
    ('    mongla.arm()\n    mongla.surface()\n', 'ends armed'),
    ('    mongla.arm()\n    mongla.set_depth(0.4)\n    mongla.surface()\n    mongla.disarm()\n', 'negative below'),
    ('    mongla.arm(wrong=1)\n', 'TypeError'),
    ('    mongla.vision.align("gate", yaw=0)\n', 'cameras'),
])
def test_the_dry_run_fails_on_each_mistake(deck, body, says):
    code, text = _plan(_write(deck, body))
    assert code == 1 and says in text, text


def test_the_dry_run_reports_the_first_error_not_the_cleanups(deck):
    code, text = _plan(_write(deck, '    try:\n        mongla.arm()\n        1 / 0\n'
                                    '    finally:\n        mongla.nothing()\n'))
    assert code == 1 and 'ZeroDivisionError' in text


def _main(monkeypatch, *argv):
    with pytest.raises(SystemExit) as e:
        mission.main(list(argv))
    return e.value.code


def test_countdown_from_the_command_line(monkeypatch, deck, capsys):
    assert _main(monkeypatch, 'pool_route', '--dry-run', '--countdown', '40') == 0
    assert 'countdown 40 s' in capsys.readouterr().out
    assert _main(monkeypatch, 'pool_route', '--dry-run', '--countdown', '0') == 0
    assert 'tether stays on' in capsys.readouterr().out
    assert _main(monkeypatch, 'pool_route', '--countdown', '121') == 2
    _write(deck, '    mongla.arm()\n')
    assert _main(monkeypatch, 'mine', '--countdown', '20') == 2
    assert 'has no mongla.countdown' in capsys.readouterr().err


def test_countdown_zero_skips_the_window_and_the_tether_refusal(monkeypatch):
    from mongla_planner.mongla_dsl import MonglaMission
    from mongla_runtime import tether
    monkeypatch.setattr(tether, 'tether_bound', lambda: 'started from a bare ssh session')
    m = MonglaMission(dry_run._Client(), NS(info=lambda *_: None, warning=lambda *_: None))
    with pytest.raises(RuntimeError, match='countdown refused'):
        m.countdown(15)
    m.countdown_s = 0
    m.countdown(15)
