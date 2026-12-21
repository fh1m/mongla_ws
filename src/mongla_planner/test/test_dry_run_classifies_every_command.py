"""The dry run checks every motion verb, and says what it did not check (#812).

MOTION omitted move_distance and move_arc, so a measured leg or an arc before
arm, or after surface, passed the order check; bottom_track's preview left its
arc out of the timed subtotal; and the DSL's pause() could not ask for the
strict hold at all.
"""
from mongla_control import COMMANDS

from mongla_planner import dry_run


def test_every_command_is_classified_once():
    assert dry_run.MOTION | dry_run.NOT_MOTION == set(COMMANDS)
    assert not dry_run.MOTION & dry_run.NOT_MOTION


def test_a_measured_leg_or_arc_before_arm_or_after_surface_is_refused():
    for cmd, f in (('move_distance', {'target': 1.0}), ('move_arc', {'duration': 5.0, 'target': 6.0})):
        assert any('disarmed' in p for p in dry_run.problems([(cmd, f)]))
        late = [('arm', {}), ('surface', {}), (cmd, f), ('disarm', {})]
        assert any('after surface' in p for p in dry_run.problems(late))
    ok = [('arm', {}), ('move_distance', {'target': 1.0}), ('move_arc', {'duration': 5.0, 'target': 6.0}),
          ('stop', {}), ('surface', {}), ('disarm', {}), ('stop', {})]
    assert dry_run.problems(ok) == []


def test_bottom_track_previews_its_arc_and_its_measured_travel():
    from mongla_planner.missions import bottom_track
    lines = []
    assert dry_run.run('bottom_track', bottom_track.run, countdown=0, out=lines.append) == 0
    summary = next(x for x in lines if 'commands,' in x)
    assert 'measured travel' in summary
    timed = float(summary.split('commands, ')[1].split(' s of timed')[0])
    assert timed >= bottom_track.ARC_S
    assert any('not checked here' in x for x in lines)


def test_the_strict_pause_reaches_the_goal_from_mission_code():
    from types import SimpleNamespace
    from mongla_planner.mongla_dsl import MonglaMission
    client = dry_run._Client()
    log = SimpleNamespace(**{k: (lambda *_a, **_k: None) for k in
                             ('debug', 'info', 'warn', 'warning', 'error')})
    m = MonglaMission(client, log)
    m.pause(3.0)
    m.pause(3.0, require_xy=True)
    assert client.sent[0] == ('pause', {'duration': 3.0, 'require_xy': False})
    assert client.sent[1] == ('pause', {'duration': 3.0, 'require_xy': True})
