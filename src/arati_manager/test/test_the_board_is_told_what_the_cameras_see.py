"""From the detector's picture to the sighting the board is told: which box, its bearing through the
port, its range, the lens's place, and the time the picture was taken."""
import math
import time
from types import SimpleNamespace

import pytest

from arati_control.fc.srot_uplink import SrotUplink  # noqa: F401  (the sender the fake stands for)
from arati_control.seen import Teller
from arati_manager.node_seen import SeenMixin

F, W, H = 1000.0, 1280, 720
N_WATER = 1.333


class _Node(SeenMixin):
    def __init__(self, medium='water', keeps=True, clock=True):
        self.said, self.sent = [], []
        self.arati = SimpleNamespace(seen=Teller())
        self.fc = SimpleNamespace(keeps_what_is_seen=lambda: keeps, send_seen=lambda s, t: self.sent.append((s, t)))
        self.state = SimpleNamespace(picture=None, newest=lambda: self.state.picture, image_size=lambda: (W, H),
                                     calibration=lambda: ([F, 0, 640.0, 0, F, 360.0, 0, 0, 1.0], None))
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
    assert len(n.said) == 1 and why in n.said[0]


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
    return n, n.see(('drum_blue', cx, cy, 200.0, 200.0, 0.9))


def test_a_drum_seen_from_above_is_told_as_the_place_it_stands():
    _, ((s, _),) = _above(640.0 + 250, 360.0 - 100)          # right of the middle, and near the top
    assert s.placed and s.right == pytest.approx(0.30) and s.ahead == pytest.approx(0.3 + 0.12)


def test_the_lean_of_the_hull_is_taken_out():
    # What stands right under a hull with its bow 5 degrees up is behind the middle of the picture.
    _, ((s, _),) = _above(640.0, 360.0 + F * math.tan(math.radians(5)), pitch=5.0)
    assert s.ahead == pytest.approx(0.3, abs=1e-6) and s.right == pytest.approx(0.0, abs=1e-6)
    _, ((s, _),) = _above(640.0 + F * math.tan(math.radians(4)), 360.0, roll=4.0)
    assert s.right == pytest.approx(0.0, abs=1e-6)


def test_without_a_height_nothing_is_guessed():
    n, sent = _above(640.0, 360.0, height=None)
    assert not sent and 'height over the floor' in n.said[-1]
