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


def _leg(b, metres, axis=0, timeout=20.0, turn=0.0):
    b._on_command(SimpleNamespace(
        command=fake.CMD_SROT_MOVE, param1=10, param2=metres, param3=0.2, param4=axis,
        param5=timeout, param7=turn, get_srcSystem=lambda: 255, get_srcComponent=lambda: 191))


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


@pytest.mark.parametrize('metres, turn, ends', [
    (2.0, 90.0, (1.273, 1.273)), (-2.0, 90.0, (-1.273, -1.273)), (1.0, -180.0, (0.0, -0.637))])
def test_a_leg_that_turns_ends_on_its_arc_in_a_current(board, metres, turn, ends):
    b = board(drift=(0.04, 0.0))
    _run(b, 0.5)
    _leg(b, metres, turn=turn, timeout=30.0)
    for _ in range(30):
        _run(b, 1.0)
        if b.acks[-1][0] != fake.ACK_IN_PROGRESS:
            break
    assert b.acks[-1] == (fake.ACK_ACCEPTED, fake.MOVE_DETAIL_REACHED)
    leg, = b.truth.legs
    assert (leg['forward_m'], leg['right_m']) == pytest.approx(ends, abs=0.05)
    assert leg['planned'] == pytest.approx({'forward_m': ends[0], 'right_m': ends[1]}, abs=1e-3)
    assert leg['curve'] == pytest.approx({'metres': metres, 'turn_deg': turn})
    assert rb.math.degrees(b.yaw) % 360 == pytest.approx(turn % 360, abs=0.5)
    assert not b.truth.closures()


def test_a_timed_leg_rides_the_current_until_a_hold_has_learnt_it(board):
    """movement.cpp leanOnCurrent (rev 26)."""
    def forward(b):
        b._on_command(SimpleNamespace(
            command=fake.CMD_SROT_MOVE, param1=0, param2=5.0, param3=0.4, param4=0.0, param5=20.0,
            param6=0.0, param7=0.0, get_srcSystem=lambda: 255, get_srcComponent=lambda: 191))
        x = b.pos[0]
        _run(b, 5.0)
        return b.pos[0] - x
    fresh, learnt = board(drift=(0.05, 0.0)), board(drift=(0.05, 0.0))
    _run(fresh, 0.5)
    learnt.mode = rb.MODE_POS_HOLD
    _run(learnt, 15.0)
    assert forward(fresh) > 0.2 and abs(forward(learnt)) < 0.04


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
    board = board()
    board.drift = (0.2, 0.0)
    now = board.clock.monotonic()
    board._t_step, board._ramp = now - 0.05, ('yaw', 0.0, 90.0, now - 1.0, 2.0)
    right, ahead, yaw = board.pose()
    assert abs(yaw - 0.7853982) < 1e-6 and abs(right - 0.01) < 1e-9 and ahead == 0.0


@pytest.mark.parametrize('prim, setting, held', [
    (fake.MOVE_DIVE, 1.0, True), (fake.MOVE_DIVE, 0.0, False),
    (fake.MOVE_TURN, 2.0, True), (fake.MOVE_TURN, 1.0, False)])
def test_a_dive_and_a_turn_hold_their_point_as_the_firmware_is_set(board, prim, setting, held):
    """movement.cpp start(): MOVE_HOLD_XY 1 holds dives, 2 holds turns too."""
    b = board(drift=(0.05, 0.0))
    b.params['MOVE_HOLD_XY'] = setting
    kinds = []
    b._report_hold = kinds.append
    _run(b, 0.5)
    b._on_command(SimpleNamespace(
        command=fake.CMD_SROT_MOVE, param1=prim, param2=90.0 if prim == fake.MOVE_TURN else -0.8,
        param3=0.0, param4=1.0, param5=30.0, param6=0.0, param7=0.0,
        get_srcSystem=lambda: 255, get_srcComponent=lambda: 191))
    x = b.pos[0]
    _run(b, 2.0)
    assert (abs(b.pos[0] - x) < 0.05) == held          # a free hull goes 0.10
    assert (3 in kinds) == held


def _stick(b, x=0.0, y=0.0, r=0.0):
    b._stick = ((x, y, 500.0, r), b.clock.now)


def test_the_sticks_drive_the_hull_and_a_small_one_moves_the_held_point(board):
    b = board()
    _run(b, 0.5)
    b.mode = rb.MODE_POS_HOLD
    _run(b, 0.2)
    for _ in range(20):                      # 2 s of 40 % ahead: 0.15 m/s by the board's curve
        _stick(b, x=400.0)
        _run(b, 0.1)
    _stick(b)                                # let go, as every verb does
    assert 0.2 < b.pos[1] < 0.32
    _run(b, 6.0)
    let_go = b.pos[1]
    for _ in range(20):                      # 2 s at half the deadband: 5 cm to starboard
        _stick(b, y=25.0)
        _run(b, 0.1)
    _stick(b)
    _run(b, 4.0)
    assert b.pos[0] == pytest.approx(0.05, abs=0.015) and abs(b.pos[1] - let_go) < 0.02


def test_a_timed_leg_is_in_the_truth_with_what_still_water_would_give(board):
    b = board()
    _run(b, 0.5)
    b._on_command(SimpleNamespace(
        command=fake.CMD_SROT_MOVE, param1=2, param2=3.0, param3=0.4, param4=0.0, param5=20.0,
        param6=0.0, param7=0.0, get_srcSystem=lambda: 255, get_srcComponent=lambda: 191))
    _run(b, 5.0)
    leg, = b.truth.legs
    assert leg['planned']['right_m'] == pytest.approx(-0.52, abs=0.02)
    assert leg['right_m'] == pytest.approx(leg['planned']['right_m'], abs=0.05)


def test_the_accelerometer_adds_up_to_the_speed_the_hull_has(board):
    """In the hull's axes, turn and all: its integral over a leg is the change of velocity."""
    b, got = board(drift=(0.03, 0.0)), []
    b._link.mav.scaled_imu2_send = lambda ms, x, y, z, *_: got.append((b.clock.now, x, y, z))
    b.yaw = 1.5707963                              # bow east: ahead is +right on the floor
    b._imu()
    b.vel = [0.0, 0.0]
    for k in range(40):
        b.vel[0] = 0.2 * (k + 1) / 40
        b.clock.now += 0.05
        b._imu()
    dv = sum(x * 0.05 for _, x, _, _ in got) / 1000 * 9.80665
    assert dv == pytest.approx(0.2, abs=0.02)
    assert all(abs(y) <= 1 and z == -1000 for _, _, y, z in got)


def test_the_current_waits_for_the_hull_to_arm(board):
    """A mission arms after its checks and a countdown; someone holds the hull till then."""
    b = board(drift=(0.05, 0.0))
    b.armed = False
    _run(b, 5.0)
    assert b.pos == [0.0, 0.0]
    b.armed = True
    _run(b, 5.0)
    assert b.pos[0] == pytest.approx(0.25, abs=0.03)
