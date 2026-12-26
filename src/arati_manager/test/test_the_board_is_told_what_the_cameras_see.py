"""From the detector's picture to the sighting the board is told: which box, its bearing through the
port, its range, the lens's place, and the time the picture was taken."""
import math
import time
from types import SimpleNamespace

import pytest

from arati_control.fc.srot_uplink import SrotUplink  # noqa: F401  (the sender the fake stands for)
from arati_control.seen import Teller
from arati_manager.node_seen import SeenMixin
from arati_manager.node_told import ToldMixin

F, W, H = 1000.0, 1280, 720
N_WATER = 1.333


class _Node(SeenMixin, ToldMixin):
    _course_props, _told_bearing = (), None

    def __init__(self, medium='water', keeps=True, clock=True):
        self.said, self.sent = [], []
        self.arati = SimpleNamespace(seen=Teller())
        self.fc = SimpleNamespace(keeps_what_is_seen=lambda: keeps, send_seen=lambda s, t: self.sent.append((s, t)))
        self.state = SimpleNamespace(picture=None, newest=lambda: self.state.picture, image_size=lambda: (W, H),
                                     calibration=lambda: ([F, 0, 640.0, 0, F, 360.0, 0, 0, 1.0], None),
                                     stream=lambda: ('a detector', 1))
        self.params = {'vision_uplink_camera': 'forward'}
        self.n, self.clock = (1.0 if medium == 'air' else N_WATER), clock

    def get_parameter(self, name):
        return SimpleNamespace(value=self.params[name])

    def get_logger(self):
        return SimpleNamespace(info=self.said.append)

    def _vision_state_for(self, cam, preflight):
        assert preflight is False           # the wait would stop the telemetry beside it
        return self.state

    def _board_time(self, age):
        return 50.0 - age if self.clock else None

    def _uplink_n(self):
        return self.n

    def _lens(self, cam):
        return (0.3, 0.0)

    def see(self, *boxes, age=0.05):
        self.state.picture = (time.monotonic() - age, list(boxes))
        self._seen_tick()
        return self.sent


def _gate(cx, metres, n=N_WATER):
    return ('final_gate', cx, 360.0, 1.5 * F * n / metres, 1.5 * F * n / metres, 0.9)


def test_a_gate_is_told_with_its_true_bearing_and_range_in_water():
    n = _Node()
    (s, when), = n.see(_gate(640.0, 5.0))
    assert abs(s.bearing) < 1e-6 and s.range_m == pytest.approx(5.0, rel=0.01) and s.ahead == 0.3
    assert when == pytest.approx(49.95, abs=0.01)
    n = _Node()
    (s, _), = n.see(('buoy', 840.0, 360.0, 20.0, 20.0, 0.9))
    in_air = math.atan2(200, F)
    assert s.bearing == pytest.approx(math.asin(math.sin(in_air) / N_WATER), abs=1e-3)
    assert s.range_m == 0.0                 # no width is written down for it: a bearing alone


def test_a_box_cut_off_by_the_picture_says_nothing_true():
    n = _Node()
    assert not n.see(('final_gate', 100.0, 360.0, 220.0, 200.0, 0.9))


def test_one_picture_is_told_once():
    n = _Node()
    n.see(_gate(640.0, 5.0))
    n.arati.seen._last.clear()
    n._seen_tick()
    assert len(n.sent) == 1


@pytest.mark.parametrize('kw, why', [({'keeps': False}, 'does not keep it'), ({'clock': False}, 'clocks')])
def test_it_says_why_nothing_is_told_once(kw, why):
    n = _Node(**kw)
    assert not n.see(_gate(640.0, 5.0)) and not n.see(_gate(640.0, 5.0))
    (said,) = (line for line in n.said if 'the board' in line)
    assert why in said


def test_without_a_calibration_nothing_is_told():
    n = _Node()
    n.state.calibration = lambda: ([0.0] * 9, None)
    assert not n.see(_gate(640.0, 5.0)) and 'no calibration' in n.said[-1]


# --- the camera that looks down
def _above(cx, cy, height=1.2, roll=0.0, pitch=0.0):
    n = _Node(medium='air')
    n.params['vision_uplink_camera'] = 'downward'
    n.fc.get_attitude = lambda: {'roll': roll, 'pitch': pitch}
    if height:
        n._on_floor_height(SimpleNamespace(range=height))
    return n, n.see(('bin', cx, cy, 200.0, 200.0, 0.9))


def test_a_thing_seen_from_above_is_told_as_the_place_it_stands():
    _, ((s, _),) = _above(640.0 + 250, 360.0 - 100)          # right of the middle, and near the top
    assert s.placed and s.right == pytest.approx(0.30) and s.ahead == pytest.approx(0.3 + 0.12)


def test_the_lean_of_the_hull_is_taken_out():
    # What stands right under a hull with its bow 5 degrees up is behind the middle of the picture.
    _, ((s, _),) = _above(640.0, 360.0 + F * math.tan(math.radians(5)), pitch=5.0)
    assert s.ahead == pytest.approx(0.3, abs=1e-6) and s.right == pytest.approx(0.0, abs=1e-6)
    _, ((s, _),) = _above(640.0 + F * math.tan(math.radians(4)), 360.0, roll=4.0)
    assert s.right == pytest.approx(0.0, abs=1e-6)


def _drum_box(ahead, right, height, roll, pitch):
    """The box of a drum's rim (0.3 m over the floor, 0.3 m of radius), drawn by turning its points into the picture, and cut by it."""
    cr, sr, cp, sp = (f(math.radians(a)) for a in (roll, pitch) for f in (math.cos, math.sin))
    xs, ys = [], []
    for k in range(180):
        x, y, z = ahead + .3 * math.cos(k * math.pi / 90), right + .3 * math.sin(k * math.pi / 90), height - .3
        x, z = x * cp - z * sp, x * sp + z * cp                # level to the hull's own axes: pitch, then roll
        y, z = y * cr + z * sr, z * cr - y * sr
        xs.append(640 + F * y / z)
        ys.append(360 - F * x / z)
    x0, x1, y0, y1 = max(min(xs), 0), min(max(xs), W), max(min(ys), 0), min(max(ys), H)
    return ('drum_blue', (x0 + x1) / 2, (y0 + y1) / 2, x1 - x0, y1 - y0, 0.9)


@pytest.mark.parametrize('ahead, right', [(0, 0), (.2, 0), (-.35, .1), (.45, -.3), (0, .55), (-.4, -.5)])
@pytest.mark.parametrize('roll, pitch', [(0, 0), (4, -3)])
def test_a_drum_that_does_not_fit_the_picture_is_placed_by_the_edge_in_sight(ahead, right, roll, pitch):
    n = _Node(medium='air')
    n.params['vision_uplink_camera'] = 'downward'
    n.fc.get_attitude = lambda: {'roll': roll, 'pitch': pitch}
    n._on_floor_height(SimpleNamespace(range=1.15))             # 0.85 m over the rim: the picture is 0.61 m high there, the drum 0.60
    (s, _), = n.see(_drum_box(ahead, right, 1.15, roll, pitch))
    assert math.hypot(s.ahead - .3 - ahead, s.right - right) < 0.04, (s.ahead - .3, s.right)


def test_without_a_height_nothing_is_guessed():
    n, sent = _above(640.0, 360.0, height=None)
    assert not sent and 'height over the floor' in n.said[-1]


def test_over_a_mat_with_no_tiles_the_floor_is_as_deep_as_it_was_beside_it(monkeypatch):
    n = _Node(medium='air')
    n.params['vision_uplink_camera'] = 'downward'
    now, depth = [100.0], [-0.80]
    monkeypatch.setattr('arati_manager.node_seen.time.monotonic', lambda: now[0])
    n.fc.get_attitude = lambda: {'roll': 0.0, 'pitch': 0.0, 'depth': depth[0]}
    n._on_floor_height(SimpleNamespace(range=1.2))             # the floor 2.0 m down
    now[0], depth[0] = 120.0, -0.50                            # over the mat, 0.3 m higher
    n.state.picture = (now[0] - .05, [('bin', 640.0 + F * .1, 360.0, 200.0, 200.0, 0.9)])
    n._seen_tick()
    assert n.sent[0][0].right == pytest.approx(0.15)            # a tenth of 1.5 m
    now[0], n.sent[:] = 190.0, []
    n.state.picture = (now[0] - .05, [('bin', 640.0, 360.0, 200.0, 200.0, 0.9)])
    n._seen_tick()
    assert not n.sent                                           # too long ago


def _swimming(n, yaw_deg=0.0, x=2.0):
    """The manager's other half: a path from the floor, and the board's heading, up to now."""
    from arati_control.flow_path import FlowPath
    now, path = time.time(), FlowPath()
    n._yaw_history = [(now - 2.0 + 0.02 * k, yaw_deg) for k in range(1100)]       # and on for 20 s: a loaded machine stalls a test
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    for k in range(41):
        path.add(now - 2.0 + 0.05 * k, 0.0, 0.0, math.radians(yaw_deg))
    path._places.clear()
    path._places.extend((now - 2.0 + 0.05 * k, x * c, x * s) for k in range(42))
    path.x, path.y, n._flow_path = x * c, x * s, path
    n._travel_now = lambda: SimpleNamespace(samples=path.n, heading_deg=yaw_deg, run=path.run, x_m=path.x, y_m=path.y)
    return n


@pytest.mark.parametrize('keeps', [True, False])
def test_a_gate_seen_is_put_on_the_map_whether_or_not_the_board_keeps_it(keeps):
    n = _swimming(_Node(keeps=keeps), yaw_deg=90.0)
    for _ in range(4):
        n.see(_gate(640.0, 5.0))
    record, _here = n._around_now()
    (gate,) = record['things']
    # Lens 0.3 m ahead of the middle, hull 2 m along east, gate 5 m on.
    assert gate['sure'] and gate['name'] == 'final_gate' and gate['mark'] == ''
    assert (gate['x_m'], gate['y_m']) == (pytest.approx(0.0, abs=0.05), pytest.approx(7.3, abs=0.06))


def test_a_mission_marks_a_thing_and_an_old_mark_is_not_for_this_run():
    n = _swimming(_Node())
    n.get_logger = lambda: SimpleNamespace(info=n.said.append, warning=n.said.append)
    for _ in range(4):
        n.see(_gate(640.0, 5.0))
    run, number = n._around.run, n._around.things[0].number
    n._on_around_mark(SimpleNamespace(data='{"run": %d, "number": %d, "mark": "done"}' % (run + 1, number)))
    assert n._around.things[0].mark == ''
    n._on_around_mark(SimpleNamespace(data='{"run": %d, "number": %d, "mark": "done"}' % (run, number)))
    n._on_around_mark(SimpleNamespace(data='nonsense'))
    assert n._around.things[0].mark == 'done'


def test_the_board_is_told_the_range_by_every_look_not_by_one_picture():
    """A box that ends above a pole's foot reads the range long: one such picture must not move the board."""
    n = _Node()
    _swimming(n)
    for k in range(60):
        n.see(_gate(640.0, 5.0), age=0.1 - k * 1e-6)
    n.arati.seen._last.clear()
    n.see(_gate(640.0, 6.0), age=0.03)
    told, _ = n.sent[-1]
    assert told.range_m == pytest.approx(5.0, abs=0.15) and told.sd_2 < 0.4
    assert told.bearing == pytest.approx(0.0, abs=1e-6)       # where it is in this picture is this picture's


def _map_and_board(board, things, never=()):
    """A hull at (2, 0) with its bow east; the map holds `things` (name, x, y, hits) and the board `board` {name: (ahead, right)}."""
    n = _swimming(_Node(), yaw_deg=90.0, x=0.0)
    n.arati.seen.never(never)
    around = n._around_map(n._flow_path)
    around.things = [SimpleNamespace(name=a, x=x, y=y, hits=h, sure=True, mark='', sd_now=lambda *_: 0.1) for a, x, y, h in things]
    kept = {n.arati.seen.number(k): SimpleNamespace(ahead_m=a, right_m=r, across_m=0.05, along_m=0.05, age_s=1.0, sightings=30) for k, (a, r) in board.items()}
    n.fc.board_targets = lambda: {'things': kept}
    n.fc.send_seen = lambda s, t: n.sent.append((s, t)) or True
    return n


def test_the_board_is_set_right_before_it_goes_to_a_thing_it_keeps_elsewhere():
    n = _map_and_board({'flare_blue': (4.7, 1.2)}, [('flare_blue', -4.0, 3.0, 40), ('flare_blue', 0.0, 1.0, 3)])
    old = n.arati.seen.number('flare_blue')
    assert 'had it' in n._agree_on('flare_blue')
    (s, when), = n.sent                                     # bow east: 3 m east is ahead, 4 m south is to the right
    assert s.placed and (s.ahead, s.right) == (pytest.approx(3.0), pytest.approx(4.0)) and when == 50.0
    assert s.number == n.arati.seen.number('flare_blue') != old


def test_a_board_that_agrees_is_left_alone():
    n = _map_and_board({'flare_blue': (3.3, 4.2)}, [('flare_blue', -4.0, 3.0, 40)])
    assert n._agree_on('flare_blue') == '' and not n.sent


def test_what_must_be_kept_clear_of_is_set_right_too_and_stays_so():
    from arati_control.fc.srot_protocol import KEEP_CLEAR_FROM
    n = _map_and_board({'final_gate': (5.0, 0.0)}, [('final_gate', 0.0, 5.0, 40), ('orange_flare', 0.5, 2.5, 20)], never=['orange_flare'])
    n._agree_on('final_gate')
    (s, _), *more = n.sent                                  # five sightings make it count for the board
    assert len(more) == 4 and [t for _, t in n.sent] == sorted({t for _, t in n.sent}) and n.sent[-1][1] <= 50.0
    assert s.number >= KEEP_CLEAR_FROM and s.ahead == pytest.approx(2.5) and s.right == pytest.approx(-0.5)


def test_a_board_that_knows_nothing_is_given_the_place_on_the_pools_map():
    n = _map_and_board({}, [])                              # armed with the bow east, so 6 m ahead on the map is 6 m east
    n._course_props = [('flare_red', 6.0, -2.0, 1.5)]
    assert 'as the course says' in n._agree_on('flare_red')
    (s, _), = n.sent
    assert (s.ahead, s.right, s.sd_1) == (pytest.approx(6.0), pytest.approx(-2.0), 1.5)


def test_what_was_seen_goes_before_what_was_told():
    n = _map_and_board({}, [('flare_red', 0.0, 4.0, 40)])
    n._course_props = [('flare_red', 6.0, -2.0, 1.5)]
    n._agree_on('flare_red')
    assert n.sent[0][0].ahead == pytest.approx(4.0)
    n = _map_and_board({'flare_red': (4.0, 0.0)}, [])       # the board has seen it: the map's guess is not put over it
    n._course_props = [('flare_red', 6.0, -2.0, 1.5)]
    assert n._agree_on('flare_red') == ''


def test_a_pole_and_a_gate_are_told_from_their_sizes_and_a_drum_is_neither():
    from arati_manager.node_seen import _shape
    assert _shape('flare_blue')[0] == pytest.approx(0.84) and _shape('orange_flare')[0] == pytest.approx(1.24)
    assert _shape('final_gate') == (0.0, 0.75) and _shape('drum_blue') == (0.0, 0.0) and _shape('nobody_knows_it') == (0.0, 0.0)


def _ranged(name, cx, metres, sd, age=0.05):
    """What `stereo_node` sends of one box."""
    t = time.time() - age
    pose = SimpleNamespace(pose=SimpleNamespace(position=SimpleNamespace(z=metres)), covariance=[0.0] * 14 + [sd ** 2] + [0.0] * 21)
    return SimpleNamespace(
        header=SimpleNamespace(stamp=SimpleNamespace(sec=int(t), nanosec=int(t % 1 * 1e9))),
        detections=[SimpleNamespace(bbox=SimpleNamespace(center=SimpleNamespace(position=SimpleNamespace(x=cx, y=360.0))),
                                    results=[SimpleNamespace(hypothesis=SimpleNamespace(class_id=name), pose=pose)])])


def _flare(cx, tall_m, metres):
    """A flare's box when only `tall_m` of its 0.84 m were found."""
    return ('flare_red', cx, 360.0, 0.016 * F * N_WATER / metres, tall_m * F * N_WATER / metres, 0.9)


@pytest.mark.parametrize('ranged, says', [
    (None, 8.4),                                            # one eye: half a flare is a flare twice as far
    (('flare_red', 640.0, 4.2, 0.1), 4.2),                  # two eyes: where it stands
    (('flare_red', 640.0, 4.2, 0.1, 1.0), 8.4),             # of a picture a second ago
    (('flare_red', 900.0, 4.2, 0.1), 8.4),                  # of another box
    (('flare_blue', 640.0, 4.2, 0.1), 8.4)])                # of another flare
def test_two_eyes_say_how_far_a_half_seen_flare_is(ranged, says):
    n = _Node()
    if ranged:
        n._on_two_eyes(_ranged(*ranged))
    (s, _), = n.see(_flare(640.0, 0.42, 4.2))
    assert s.range_m == pytest.approx(says, rel=0.06)


def test_where_both_agree_they_are_weighed_and_a_gate_is_left_to_its_size():
    n = _Node()
    n._on_two_eyes(_ranged('flare_red', 640.0, 4.3, 0.1))
    (s, _), = n.see(_flare(640.0, 0.84, 4.2))
    assert 4.2 < s.range_m < 4.3 and s.sd_2 < 0.1
    n = _Node()
    n._on_two_eyes(_ranged('final_gate', 640.0, 9.0, 0.1))
    (s, _), = n.see(_gate(640.0, 5.0))
    assert s.range_m == pytest.approx(5.0, rel=0.01)


@pytest.mark.parametrize('known, cut', [(True, False), (False, False), (True, True)])
def test_the_drums_on_their_mat_are_placed_by_the_floor_they_lie_on(known, cut):
    n = _Node()
    n.fc.get_attitude = lambda: {'depth': -0.5, 'roll': 0.0, 'pitch': 0.0}
    if known:
        n._on_floor_height(SimpleNamespace(range=1.335))
    lens = 1.335 + n._forward_above()

    def row(ahead, up=0.0):                             # of a point straight ahead, `up` above the floor
        down = (lens - up) / ahead
        s = N_WATER * math.sin(math.atan(down))
        return 360.0 + F * s / math.sqrt(1 - s * s)
    foot, top = 720.0 if cut else row(7.0), row(8.7, 0.3)       # its near edge, and the rim of the drums furthest off
    (s, _), = n.see(('drum_set', 640.0, (foot + top) / 2, 500.0, foot - top, 0.9))
    assert abs(s.bearing) < 1e-6
    if known and not cut:
        assert s.range_m == pytest.approx(7.85, abs=0.1) and 0.3 < s.sd_2 < 2.0
    else:
        assert s.range_m == 0.0                         # a bearing alone, and no guess


def test_what_the_map_knows_by_another_name_is_not_told():
    """The orange flare, read as a blue one 8 m off: the board must not get a blue flare there."""
    n = _swimming(_Node(), x=0.0)
    around = n._around_map(n._flow_path)
    orange = around.things
    for _ in range(30):                                     # known by then, straight ahead
        n.see(('orange_flare', 640.0, 360.0, 30.0, 240.0, 0.9), age=0.03)
    n.sent.clear()
    n.see(('flare_blue', 640.0, 360.0, 6.0, 240.0, 0.95), age=0.03)
    assert [k.name for k in orange or around.things] == ['orange_flare'] and not n.sent


def test_a_flare_thirty_metres_off_in_a_pool_of_twenty_five_is_no_place():
    """Green water: a mark on the wall, 20 px high. The hull swam 20 m after it (simulated, 2026-12-26)."""
    n = _swimming(_Node(), x=0.0)
    for _ in range(12):
        n.see(('flare_blue', 640.0, 360.0, 3.0, 26.0, 0.6), age=0.03)
    assert not n._around_map(n._flow_path).things and not n.sent
    n.see(('flare_blue', 640.0, 360.0, 3.0, 90.0, 0.6), age=0.03)
    assert n._around_map(n._flow_path).things and n.sent


@pytest.mark.parametrize('false', [('flare_red', 0.1, 0.0, 80), ('flare_red', 1.5, 0.0, 80), ('flare_red', 0.1, 0.0, 400)])
def test_the_board_is_not_sent_to_a_false_flare_beside_the_hull(false):
    """0.1 m off by 80 pictures, and the true one 7 m off by 262: the move was over in a second, and called done."""
    n = _map_and_board({}, [('flare_red', 7.0, 0.0, 262), false])
    n._agree_on('flare_red')
    (s, _), = n.sent
    assert math.hypot(s.ahead, s.right) == pytest.approx(7.0)


def test_a_lane_line_from_top_to_bottom_of_the_picture_is_no_flare():
    """The line on the floor and its mark on the wall make one dark pole, read as red at 0.92 for 130 pictures (simulated, 2026-12-26)."""
    n = _swimming(_Node(), x=0.0)
    for _ in range(30):
        n.see(('flare_red', 930.0, 360.0, 35.0, 716.0, 0.92), age=0.03)
    assert not n._around_map(n._flow_path).things and not n.sent
    for _ in range(5):
        n.see(('flare_red', 640.0, 400.0, 8.0, 400.0, 0.9), age=0.03)
    assert [k.name for k in n._around_map(n._flow_path).things] == ['flare_red'] and n.sent
    n.see(('final_gate', 640.0, 360.0, 720.0, 700.0, 0.9), age=0.03)
    assert 'final_gate' in [k.name for k in n._around_map(n._flow_path).things], 'a gate may fill it'


def test_a_hiccup_of_the_link_does_not_leave_the_board_untold(monkeypatch):
    """The newest heading was a tenth of a second old at that instant: the next one is waited for, and without any it is said."""
    n = _map_and_board({}, [])
    n._course_props = [('surfacing_square', 6.0, -2.0, 0.3)]
    good, n._yaw_history = n._yaw_history, []
    waits = []

    def sleep(s):
        waits.append(s)
        if len(waits) == 3:
            n._yaw_history = good
    monkeypatch.setattr('arati_manager.node_seen.time.sleep', sleep)
    assert 'as the course says' in n._agree_on('surfacing_square') and len(waits) == 3 and n.sent
    n.sent.clear()
    n._yaw_history, said = [], []
    monkeypatch.setattr('arati_manager.node_seen.time.sleep', lambda s: None)
    n.get_logger = lambda: SimpleNamespace(info=said.append, warning=said.append)
    assert n._agree_on('surfacing_square') == '' and not n.sent and 'no heading' in said[-1]
