"""The rehearsal board's floor: it must steer on the camera it is given, and nothing else.

A stand-in that closed a leg on its own position would pass every rehearsal of a broken
chain. So the camera here is given the wrong sign, the wrong scale or nothing, and the true
place has to come out wrong or the leg has to fail.
"""
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'tools/bench'))
import rehearse_board as rb  # noqa: E402

fake = rb.fake


class Clock:
    now = 1000.0

    def monotonic(self):
        return self.now


@pytest.fixture
def board(monkeypatch):
    clock = Clock()
    monkeypatch.setattr(rb, 'time', clock)
    monkeypatch.setattr(fake, 'time', clock)
    made = []

    def make(**kw):
        b = rb.FloorBoard(14597, **kw)
        b._link = SimpleNamespace(mav=SimpleNamespace(
            **{f'{n}_send': lambda *a: None for n in (
                'heartbeat', 'named_value_int', 'named_value_float', 'debug_vect', 'debug_float_array',
                'statustext')}))
        b.acks, b.clock, b.armed = [], clock, True
        b._ack = lambda c, result, progress=0, detail=0, to=(0, 0): b.acks.append((result, detail))
        made.append(b)
        return b
    return make


def _run(b, seconds, scale=1.0, camera=True):
    for k in range(int(seconds * 100)):
        b.clock.now += 0.01
        if camera and k % 3 == 0:
            s, c = rb.math.sin(b.yaw), rb.math.cos(b.yaw)
            east, north = b.drift
            b._on_flow(SimpleNamespace(get_srcComponent=lambda: 100, usec=b._boot_ms() * 1000,
                                       x=scale * (b.vel[0] + east * s + north * c),
                                       y=scale * (b.vel[1] + east * c - north * s)))
        b._fly()
        b._advance_move()


def _leg(b, metres, axis=0, timeout=20.0):
    b._on_command(SimpleNamespace(
        command=fake.CMD_SROT_MOVE, param1=10, param2=metres, param3=0.2, param4=axis,
        param5=timeout, get_srcSystem=lambda: 255, get_srcComponent=lambda: 191))


def test_a_leg_ends_where_it_was_asked(board):
    b = board()
    _run(b, 0.5)
    _leg(b, 1.0)
    _run(b, 12.0)
    assert b.moved() == pytest.approx((1.0, 0.0), abs=0.03)
    assert b.acks[-1] == (fake.ACK_ACCEPTED, fake.MOVE_DETAIL_REACHED)


def test_a_current_across_the_leg_is_held_off(board):
    b = board(drift=(0.05, 0.0))
    _run(b, 0.5)
    _leg(b, 1.0)
    _run(b, 15.0)
    assert b.acks[-1] == (fake.ACK_ACCEPTED, fake.MOVE_DETAIL_REACHED)
    # The current keeps pushing after the leg: judge the place it ended at.
    ahead, right = b.moved()
    assert ahead == pytest.approx(1.0, abs=0.03) and right > 0.0


@pytest.mark.parametrize('scale', [0.8, -1.0])
def test_a_wrong_camera_speed_ends_in_the_wrong_place(board, scale):
    b = board()
    _run(b, 0.5)
    _leg(b, 1.0)
    _run(b, 21.0, scale=scale)
    assert abs(b.moved()[0] - 1.0) > 0.15


def test_a_camera_that_stops_ends_the_leg(board):
    b = board()
    _run(b, 0.5)
    _leg(b, 1.0)
    _run(b, 2.0)
    _run(b, 1.0, camera=False)
    assert b.acks[-1] == (fake.ACK_FAILED, rb.VELOCITY_LOST)


def test_no_leg_and_no_position_hold_without_a_floor(board):
    b = board()
    _leg(b, 1.0)
    assert b.acks == [(fake.ACK_DENIED, 0)]
    b._on_command(SimpleNamespace(command=rb.ML.MAV_CMD_DO_SET_MODE, param1=1, param2=16,
                                  get_srcSystem=lambda: 255, get_srcComponent=lambda: 191))
    assert b.acks[-1][0] == fake.ACK_DENIED and b.mode != 16


def test_the_truth_file_names_the_loops_a_plan_closes(tmp_path):
    """bottom_track's plan: a box on one heading, a square with turns, out and back, an arc."""
    t = rb.TruthFile(tmp_path / 't.json')
    plan = [((1, 0), 0), ((0, .5), 0), ((-1, 0), 0), ((0, -.5), 0),
            ((1, 0), 0), ((1, 0), 90), ((1, 0), 180), ((1, 0), 270), ((2, 0), 0), ((-2, 0), 0),
            ((.9, .4), 0)]
    for (p, h) in plan:
        t.leg((p[0] + 0.01, p[1]), p, h)
        t.hold(0.002)
        t.hold(0.001)
    got = __import__('json').loads((tmp_path / 't.json').read_text())
    assert [c['legs'] for c in got['closures']] == [[1, 4], [5, 8], [9, 10]]
    assert got['legs'][0] == {'forward_m': 1.01, 'right_m': 0, 'planned': {'forward_m': 1, 'right_m': 0}}
    assert got['holds'][0] == {'after_leg': 1, 'drift_m': 0.002} and len(got['holds']) == 11


def test_the_truth_is_where_the_hull_is_not_what_the_camera_said(board):
    b = board()
    _run(b, 0.5)
    _leg(b, 1.0)
    _run(b, 12.0, scale=0.8)
    leg, = b.truth.legs
    assert leg['planned'] == {'forward_m': 1.0, 'right_m': 0.0}
    assert leg['forward_m'] == pytest.approx(1.25, abs=0.03)


def test_a_frame_shows_the_hull_at_its_own_instant(board):
    """The heading moves 20 times a second in the loop; a frame between two steps must not."""
    board = board(drift=(0.2, 0.0))
    now = board.clock.monotonic()
    board._t_step, board._ramp = now - 0.05, ('yaw', 0.0, 90.0, now - 1.0, 2.0)
    right, ahead, yaw = board.pose()
    assert abs(yaw - 0.7853982) < 1e-6 and abs(right - 0.01) < 1e-9 and ahead == 0.0
