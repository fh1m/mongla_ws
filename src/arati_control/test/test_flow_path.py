"""The flow path: a known route in, its geometry out, holes bridged and said."""
import math

from arati_control.flow_path import FlowPath

RATE = 50.0


def drive(p, t0, seconds, vx, vy, yaw_deg, yaw_rate_deg=0.0):
    """Feed body velocity at RATE for `seconds`; returns the end time and heading."""
    t, yaw = t0, yaw_deg
    for _ in range(int(seconds * RATE)):
        p.add(t, vx, vy, math.radians(yaw))
        t += 1.0 / RATE
        yaw += yaw_rate_deg / RATE
    return t, yaw


def test_a_square_of_one_metre_legs_with_turns_in_place_closes():
    p = FlowPath()
    t, yaw = 0.0, 30.0                       # an arbitrary start heading
    for _ in range(4):
        t, yaw = drive(p, t, 5.0, 0.2, 0.0, yaw)          # 1 m surge leg
        t, yaw = drive(p, t, 3.0, 0.0, 0.0, yaw, 30.0)    # turn 90 deg in place
    s = p.summary()
    assert s['from_start_m'] < 0.01
    assert abs(s['length_m'] - 4.0) < 0.02
    assert s['holes'] == 0 and s['blind_s'] == 0.0


def test_each_direction_lands_where_it_should():
    """Heading 90 (east): forward goes east, back west, right south, left north."""
    for vx, vy, want in ((0.2, 0.0, (0.0, 1.0)), (-0.2, 0.0, (0.0, -1.0)),
                         (0.0, 0.2, (-1.0, 0.0)), (0.0, -0.2, (1.0, 0.0))):
        p = FlowPath()
        drive(p, 0.0, 5.0, vx, vy, 90.0)
        assert abs(p.x - want[0]) < 0.01 and abs(p.y - want[1]) < 0.01, (vx, vy, p.x, p.y)


def test_an_arc_ends_on_its_circle():
    """0.2 m/s at 18 deg/s for 10 s: a half circle of radius v/omega."""
    p = FlowPath()
    drive(p, 0.0, 10.0, 0.2, 0.0, 0.0, 18.0)
    r = 0.2 / math.radians(18.0)
    assert abs(p.x) < 0.02 and abs(p.y - 2 * r) < 0.02
    assert abs(p.length_m - math.pi * r) < 0.02


def test_a_gap_is_counted_blind_and_bridged_by_the_speeds_beside_it():
    p = FlowPath()
    t, _ = drive(p, 0.0, 2.0, 0.2, 0.0, 0.0)
    drive(p, t + 1.0, 2.0, 0.2, 0.0, 0.0)              # one second unseen
    s = p.summary()
    assert s['holes'] == 1 and abs(s['blind_s'] - (1.0 + 1 / RATE)) < 1e-9
    assert abs(p.x - 1.0) < 0.01 and abs(s['seen_s'] - 4.0) < 0.1


def test_a_glide_that_ends_unseen_is_counted_to_its_end():
    """The drums' mat: blind at 0.4 m/s, seen again at rest 5 s later. 1.35 m went missing so."""
    p = FlowPath()
    t, _ = drive(p, 0.0, 2.0, 0.4, 0.0, 0.0)
    x = p.x
    drive(p, t + 5.0, 1.0, 0.0, 0.0, 0.0)
    assert 0.9 < p.x - x < 1.1


def test_a_long_gap_is_not_guessed_at():
    p = FlowPath()
    t, _ = drive(p, 0.0, 2.0, 0.4, 0.0, 0.0)
    x = p.x
    drive(p, t + 30.0, 1.0, 0.4, 0.0, 0.0)
    assert p.x - x < 0.5 and p.summary()['blind_s'] > 29


def test_repeats_and_nonsense_are_refused():
    p = FlowPath()
    assert p.add(1.0, 0.1, 0.0, 0.0)
    assert not p.add(1.0, 0.1, 0.0, 0.0)
    assert not p.add(0.5, 0.1, 0.0, 0.0)
    assert not p.add(2.0, math.nan, 0.0, 0.0)
    assert not p.add(2.0, 0.1, 0.0, math.nan)
    p.reset()
    assert p.summary()['samples'] == 0 and p.x == 0.0
