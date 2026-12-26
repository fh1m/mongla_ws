"""`KeepClear`: SAUVC's orange flare ends the attempt, so no leg may bring the hull to it.

The hull is played in a pool: legs move it along the heading held while its bow swings, the
flare is seen by a lens with a 29 degree half-view and a box that errs, and what is judged is
the nearest any leg, or the sideways centring after it, brought the hull's outline to the pole.
"""
import logging
import math
from types import SimpleNamespace as NS

import numpy as np
import pytest

from arati_control.around import Around, Sight
from arati_control.flow_path import Travel
from arati_interfaces.action import Move
from arati_planner import keep_clear, swim
from arati_planner.client import MoveFailed
from arati_planner.keep_clear import KeepClear

WIDE_M, F_PX = 0.15, 1134.0
HALF_VIEW = math.radians(29.0)


class _Pool:
    camera = 'forward'

    def __init__(self, flare, held=0.0, box_px=2.0, seen=1.0, seed=0, blind=False):
        self.flare, self.held, self.box_px, self.seen = flare, held, box_px, seen
        self.dice, self.x, self.y, self.t, self.run = np.random.default_rng(seed), 0.0, 0.0, 0.0, 1
        self.log, self.legs, self.nearest, self.blind = logging.getLogger('t'), [], 9.0, blind
        self.stop, self.pictures, self.client = None, True, NS(stop_when=None)
        self.map, self.said, self.swum = Around(), {}, 0.0      # the manager's side

    # the hull's swing on its heading: 5 degrees either way, every 3 s
    @property
    def yaw(self):
        return self.held + 5.0 * math.sin(2 * math.pi * self.t / 3.0)

    def travel(self):
        self.t += 0.05
        self._picture()
        return self.travel_at(self.t)

    def travel_at(self, t=None):
        return None if self.blind else Travel(x_m=self.x, y_m=self.y, samples=5, run=self.run, heading_deg=self.yaw)

    def never_touch(self, names):
        self.never = sorted(names)

    def around_now(self):
        return self.said

    def mark(self, number, what):
        self.map.mark(number, what)

    def _picture(self):
        """The manager puts a picture on the map every 0.05 s, and says the map every 0.2 s."""
        if self.blind or not self.pictures:
            return
        self.map.begin(self.run)
        got, sights = self._sight(), []
        h = math.radians(self.yaw)
        eye = self.x + 0.3 * math.cos(h), self.y + 0.3 * math.sin(h)
        if got and self.dice.random() < self.seen:
            far, sd, aside = self._box(got)
            line = h + aside
            sights = [Sight('orange_flare', eye[0] + far * math.cos(line), eye[1] + far * math.sin(line), sd, 0.01 * far, line, far),
                      Sight('final_gate', eye[0] + 3.0, eye[1], 0.1, 0.1, line, 3.0)]
        self.map.picture(self.t, sights, at=(*eye, h), half_view=HALF_VIEW, way=self.swum, blind=0.0, stream=1)
        if round(self.t / 0.05) % 4 == 0:
            self.said = self.map.record(t=self.t, way=self.swum, blind=0.0)

    def held_heading(self):
        return self.held % 360.0

    def absolute_heading(self):
        return self.yaw

    def _sight(self):
        h = math.radians(self.yaw)
        dx, dy = self.flare[0] - self.x, self.flare[1] - self.y
        a, c = dx * math.cos(h) + dy * math.sin(h) - 0.3, dy * math.cos(h) - dx * math.sin(h)
        return (math.hypot(a, c), math.atan2(c, a)) if a > 0.2 and abs(math.atan2(c, a)) < HALF_VIEW else None

    def _box(self, got):
        px = max(2.0, F_PX * WIDE_M / got[0] + self.dice.normal(0, self.box_px))
        far = F_PX * WIDE_M / px
        return far, far ** 2 / (F_PX * WIDE_M), got[1] + self.dice.normal(0, 0.005)

    def _slide(self, ahead, right):
        h = math.radians(self.held)
        for _ in range(50):
            self.x += (ahead * math.cos(h) - right * math.sin(h)) / 50
            self.y += (ahead * math.sin(h) + right * math.cos(h)) / 50
            self.t += 0.05
            self.swum += math.hypot(ahead, right) / 50
            self._picture()
            dx, dy = self.flare[0] - self.x, self.flare[1] - self.y
            a, c = dx * math.cos(h) + dy * math.sin(h), dy * math.cos(h) - dx * math.sin(h)
            gap = math.hypot(max(0.0, abs(a) - 0.35), max(0.0, abs(c) - 0.16)) - WIDE_M / 2
            self.nearest = min(self.nearest, gap)
            if self.client.stop_when and self.client.stop_when():
                raise MoveFailed('cancelled', Move.Result.ABORTED)

    def move_distance(self, target, speed_mps, timeout, target_name='surge'):
        if self.stop and target_name == self.stop:
            raise MoveFailed('stopped', Move.Result.DENIED)
        self.legs.append((target_name, round(target, 2)))
        self._slide(*((0.0, target) if target_name == 'sway' else (target, 0.0)))


@pytest.fixture(autouse=True)
def quick(monkeypatch):
    clock = {'t': 0.0}

    def now():
        clock['t'] += 0.02
        return clock['t']
    # A clock of these two modules' own: `time.monotonic` itself is the whole process's, and a thread another test had left
    # running moved it on until a leg was out of time (CI, 2026-12-26).
    own = NS(monotonic=now, sleep=lambda s: None)
    monkeypatch.setattr(keep_clear, '_time', own)
    monkeypatch.setattr(swim, '_time', own)
    monkeypatch.setattr(swim, 'REFUSED_FOR_S', 0.0)


def _through(pool, metres=9.6):
    clear = KeepClear(pool, {'orange_flare': WIDE_M})
    left, _ = clear.swim(metres)
    h = math.radians(pool.held)
    side = -(pool.x * -math.sin(h) + pool.y * math.cos(h))
    pool._slide(0.0, side)                      # the centring on the gate that comes next
    return left


@pytest.mark.parametrize('ahead', [4.0, 5.3, 6.7, 8.0])
@pytest.mark.parametrize('right', [-1.2, -0.6, -0.3, 0.0, 0.2, 0.5, 0.9])
@pytest.mark.parametrize('held', [0.0, 140.0])
def test_no_leg_comes_near_the_flare_wherever_it_is_put(ahead, right, held):
    h = math.radians(held)
    flare = ahead * math.cos(h) - right * math.sin(h), ahead * math.sin(h) + right * math.cos(h)
    for seed in range(6):
        pool = _Pool(flare, held=held, seed=seed, seen=0.3)
        assert _through(pool) == 0.0
        assert pool.nearest > 0.15, f'{pool.nearest:.2f} m, seed {seed}: {pool.legs}'
    if abs(right) > 1.0:
        assert not any(leg[0] == 'sway' for leg in pool.legs), 'nothing in the way, no detour'


def test_the_same_pool_without_it_ends_the_attempt():
    pool = _Pool((5.3, 0.0))
    swim.swim(pool, 9.6)
    assert pool.nearest < 0.0


def test_what_a_single_box_says_is_not_gone_round():
    pool = _Pool((50.0, 0.0))
    clear = KeepClear(pool, {'orange_flare': WIDE_M})
    pool.map.begin(pool.run)
    pool.map.picture(0.0, [Sight('orange_flare', 3.0, 0.0, 0.1, 0.1, 0.0, 3.0)], at=(0.0, 0.0, 0.0),
                     half_view=HALF_VIEW, way=0.0, blind=0.0, stream=1)
    clear.look()
    assert pool.said['things'] and clear.places() == []


def test_it_stops_rather_than_go_on_when_it_cannot_step_aside():
    pool = _Pool((1.5, 0.0))
    pool.stop = 'sway'
    clear = KeepClear(pool, {'orange_flare': WIDE_M})
    left, _ = clear.swim(4.0)
    assert left > 0 and pool.nearest > 0 and clear.blocked(left)


def test_with_no_floor_speed_it_says_so_and_flies_the_leg():
    pool = _Pool((5.3, 3.0), blind=True)
    assert KeepClear(pool, {'orange_flare': WIDE_M}).swim(2.0) == (0.0, False)


def test_another_arm_forgets_the_old_places():
    pool = _Pool((5.0, 0.0))
    clear = KeepClear(pool, {'orange_flare': WIDE_M})
    clear.look()
    assert len(clear.places()) == 1
    pool.run, pool.flare = 2, (90.0, 90.0)
    clear.look()
    assert clear.places() == []


def test_a_flare_seen_late_stops_the_leg_it_stands_in():
    """The detector misses it from afar: it is first seen a metre ahead, in the middle of a leg."""
    for seed in range(20):
        pool = _Pool((2.6, 0.05), seed=seed)
        pool._sight = lambda real=pool._sight: (lambda got: got if got and got[0] < 1.3 else None)(real())
        assert _through(pool, 6.0) == 0.0 and pool.nearest > 0.1, f'{pool.nearest:.2f} m, seed {seed}: {pool.legs}'
        assert pool.client.stop_when is None, 'the next verb would be cancelled too'


def test_what_is_kept_clear_of_is_never_forgotten():
    """The detector lost the orange flare for 78 pictures from 4 m, dead in its view: it stays on the map."""
    pool = _Pool((5.0, 0.0))
    clear = KeepClear(pool, {'orange_flare': WIDE_M})
    clear.look()
    pool.seen, pool.x, pool.y = 0.0, 2.5, 0.0
    clear.look(30.0)
    assert pool.map.things[0].misses > 50 and len(clear.places()) == 1


def test_a_flare_whose_turn_it_is_not_is_gone_round_and_never_marked():
    """Looking for the blue flare the hull ran the yellow one over on a leg, and the order was lost (simulated, 2026-12-26)."""
    pool = _Pool((4.0, 0.1))
    clear = KeepClear(pool, {'another': 0.1})                   # what this pool holds is not among these
    clear.others = ('orange_flare',)
    assert clear.swim(6.0)[0] == 0.0 and pool.nearest > 0.15, f'{pool.nearest:.2f} m: {pool.legs}'
    assert any(leg[0] == 'sway' for leg in pool.legs)
    assert all(t.mark != 'avoid' for t in pool.map.things)      # its own turn comes: it must not stay forbidden
    pool = _Pool((4.0, 0.1))
    KeepClear(pool, {'another': 0.1}).swim(6.0)
    assert pool.nearest < 0.0                                   # and without it the leg goes through


def test_a_leg_it_stopped_itself_is_no_abort_even_when_the_way_looks_free_a_moment_later():
    """The map moves by centimetres with every picture: in the way at the stop, and not once the hull had braked."""
    pool = _Pool((2.6, 0.05))
    pool._sight = lambda real=pool._sight: (lambda got: got if got and got[0] < 1.3 else None)(real())
    clear = KeepClear(pool, {'orange_flare': WIDE_M})
    way, answers = clear._in_the_way, []

    def once(*a):
        """In the way the once, on the leg."""
        got = way(*a)
        answers.append(got is not None)
        return got if answers.count(True) <= 1 else None
    clear._in_the_way = once
    left, refused = clear.guard(3.0, lambda: swim.swim(pool, 3.0))
    assert True in answers and refused is None and 0.0 < left < 3.0


def test_somebody_elses_abort_still_ends_it():
    pool = _Pool((50.0, 0.0))
    pool.stop = 'surge'
    pool.move_distance = lambda *a, **k: (_ for _ in ()).throw(MoveFailed('cancelled', Move.Result.ABORTED))
    with pytest.raises(MoveFailed):
        KeepClear(pool, {'orange_flare': WIDE_M}).guard(3.0, lambda: swim.swim(pool, 3.0))
