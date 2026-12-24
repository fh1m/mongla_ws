"""The hull's speed over any floor in any light, where the truth is drawn (measured-bars §164).

The light is rays bent through a moving water surface (tools/studies/moving_light.py), so it does what
sunlight does: it is brighter than the floor, slides, and forgets itself. Then the node's own board
path: who the board hears, and that it hears nothing when nothing is known.
"""
import math
import pathlib
import sys
import time
from types import SimpleNamespace

import cv2
import numpy as np
import pytest

pytest.importorskip('sensor_msgs.msg')
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[3] / 'tools' / 'studies'))

import moving_light as light  # noqa: E402
import synthetic_floor as sf  # noqa: E402
from arati_vision.flow.flow_math import Intrinsics  # noqa: E402
from arati_vision.flow.still_floor import SURE, Pace, StillFloor  # noqa: E402
from arati_vision.optics import RefractiveRectifier  # noqa: E402
from test_flow_runtime_contracts import _see, _tracking_node  # noqa: E402

F, H = 370.0, 0.9                       # px and m, of the small pictures
K = np.array([[F, 0, 159.5], [0, F, 89.5], [0, 0, 1.0]])


def small(frame):
    return cv2.resize(frame, (320, 180), interpolation=cv2.INTER_AREA)


def drawn(pattern, speed=(0.3, 0.1), hz=60.0, n=30, noise=1.5):
    """Every `sure` answer over a floor `pattern(x, y)` (m, 0 to 255) that goes by at `speed` (m/s)."""
    x, y = (np.arange(320) - 159.5) / F * H, (np.arange(180)[:, None] - 89.5) / F * H
    reader, pace, rng, said = StillFloor(K), Pace(), np.random.default_rng(1), []
    for k in range(n):
        t = k / hz
        picture = pattern(x - speed[0] * t, y - speed[1] * t) * np.ones((180, 320)) + rng.normal(0, noise, (180, 320))
        if pace.wants(t):
            reader.add(cv2.GaussianBlur(np.clip(picture, 0, 255), (0, 0), 0.7).astype(np.uint8), t, np.eye(3), 0.0, H)
            said.append(reader.sure())
    return [one for one in said if one is not None]


def lines(at, pitch, wide=0.008):
    return np.abs(at - np.round(at / pitch) * pitch) < wide / 2


@pytest.mark.parametrize('case', ['sun', 'sun mosaic', 'sun turn 30 deg/s', 'no sun'])
@pytest.mark.parametrize('waves', [math.pi, 0.4], ids=['every way', 'one way'])
def test_the_floor_is_heard_and_not_the_light(case, waves):
    frames, where = light.film('tiles', light.CASES[case], waves, 0.3, np.random.default_rng(5))
    both = light.answers(frames, math.radians(light.CASES[case].get('yaw', 0.0)))
    read = [light.off(one[1], where) for one in both if one[1] is not None]
    assert len(read) >= 3 and max(read) < 2.0
    if case.startswith('sun'):
        tracked = [light.off(one[0], where) for one in both if one[0] is not None]
        assert min(tracked, default=99.0) > 10.0, 'the light must fool the tracker, or this shows nothing'


@pytest.mark.parametrize('seed, speed', [(7, 0.0), (5, 0.3)])
def test_light_that_waves_carry_along_is_not_a_floor(seed, speed):
    """All the waves one way over a faint floor: the light holds together long enough to be read as one.
    The second film is told 48 cm/s wrong three times without the rule of the one-sided rival (`ALONE`)."""
    frames, where = light.film('tiles', light.CASES['sun weak grain'], 0.4, speed, np.random.default_rng(seed))
    reader, off = StillFloor(K * [[sf.F_PX / 740, 1, 1], [1, sf.F_PX / 740, 1], [1, 1, 1]]), []
    for k, frame in enumerate(frames):
        reader.add(small(frame), k / light.HZ, np.eye(3), 0.0, light.HEIGHT_M)
        got = reader.sure()
        if got is not None:
            off.append(light.off((got.y, -got.x, got.t0, got.t), where))
    assert not [e for e in off if e > 2.0]


@pytest.mark.parametrize('pitch', [0.025, 0.05, 0.266])
def test_a_floor_that_repeats_is_not_read_a_tile_off(pitch):
    """At 0.5 m/s a 25 mm mosaic goes one tile in 50 ms: every pair alone fits many speeds."""
    said = drawn(lambda x, y: 150.0 - 40.0 * (lines(x, pitch, 0.003 if pitch < 0.1 else 0.008)
                                              | lines(y, pitch, 0.003 if pitch < 0.1 else 0.008)), speed=(0.5, 0.0))
    assert said
    for one in said:
        assert (one.x * H, one.y * H) == pytest.approx((0.5, 0.0), abs=0.01)


def test_lines_one_way_say_only_the_speed_across_them():
    reader = StillFloor(K)
    x = (np.arange(320) - 159.5) / F * H
    for k in range(12):
        t = 0.016 * k
        picture = np.tile(150.0 - 40.0 * lines(x - 0.3 * t, 0.2), (180, 1)) + np.random.default_rng(k).normal(0, 1.5, (180, 320))
        reader.add(picture.astype(np.uint8), t, np.eye(3), 0.0, H)
    got = reader.read()
    assert abs(got.across[0]) > 0.99
    assert got.x * H * got.across[0] ** 2 == pytest.approx(0.3, abs=0.01)
    assert got.doubt[0] < SURE < got.doubt[1]
    assert reader.sure() is None and reader.sure() is None, 'and it is no speed to send'


def test_a_floor_with_nothing_on_it_is_silence():
    assert drawn(lambda x, y: 90.0, n=60) == []


def test_a_lens_that_is_covered_is_silence_too():
    """The hull was at rest and heard. A blank picture must not go on saying so."""
    reader, said = StillFloor(K), []
    for k in range(60):
        picture = small(_floor_picture()) if k < 30 else np.full((180, 320), 90, np.uint8)
        reader.add(picture, k * 0.017, np.eye(3), 0.0, H)
        said.append(reader.sure() is not None)
    assert any(said[:30]) and not any(said[30:])


def _floor_picture():
    return cv2.GaussianBlur(np.random.default_rng(42).integers(0, 256, (360, 640), dtype=np.uint8), (0, 0), 2)


def _grain(seed=3, blur=3.0):
    ground = cv2.GaussianBlur(np.random.default_rng(seed).normal(0, 1, (1600, 1600)).astype(np.float32), (0, 0), blur) * 20 * blur + 120
    return lambda x, y: cv2.remap(ground, ((x + 2) * 400 * np.ones((180, 1))).astype(np.float32),
                                  ((y + 2) * 400 * np.ones((1, 320))).astype(np.float32), cv2.INTER_LINEAR)


def test_a_slow_camera_is_given_a_longer_look():
    said = drawn(_grain(), hz=22.0, n=16)
    assert said and all((one.x * H, one.y * H) == pytest.approx((0.3, 0.1), abs=0.01) for one in said)


def test_the_speed_is_right_all_the_way_down_a_dive():
    """It was told in the heights the hull began at: 24 % low after half a metre, and as sure as ever."""
    ground, reader, pace, told = _grain(), StillFloor(K), Pace(), []
    x, y = (np.arange(320) - 159.5) / F, (np.arange(180)[:, None] - 89.5) / F
    for k in range(150):
        t = k / 60
        high = 1.6 - 0.2 * t
        if pace.wants(t):
            picture = ground(x * high + 0.3 * t - 0.4, y * high) + np.random.default_rng(k).normal(0, 1.5, (180, 320))
            reader.add(np.clip(picture, 0, 255).astype(np.uint8), t, np.eye(3), 0.0, high)
            if (one := reader.sure()) is not None:
                told.append(-one.x * high)
    assert len(told) > 80 and told[-1] == pytest.approx(0.3, abs=0.01)
    assert np.abs(np.array(told) - 0.3).max() < 0.015


def test_a_picture_that_comes_late_costs_only_itself():
    """One a few milliseconds out of order was taken for a clock set back, and everything kept was thrown away."""
    pace, rng = Pace(), np.random.default_rng(0)
    t = np.arange(400) * 0.004
    order = np.argsort(t + 0.005 * (rng.random(400) < 0.1))
    took = [one for one in t[order] if pace.wants(one)]
    assert len(took) > 60 and np.all(np.diff(took) > 0)
    assert pace.wants(t[-1] - 100.0), 'and a clock that really is set back starts afresh'


# ── the node's board path ────────────────────────────────────────────────────

def through_the_node(frames, attitude=True):
    t = time.time() - 2.0
    node = _tracking_node(t)
    node._intr = Intrinsics(sf.F_PX, sf.F_PX, (sf.W - 1) / 2, (sf.H - 1) / 2, np.zeros(5), sf.W, sf.H)
    node._refract = RefractiveRectifier(sf.F_PX, sf.F_PX, (sf.W - 1) / 2, (sf.H - 1) / 2)
    node._f_px, node._intr_wh = node._refract.f_ref, (sf.W, sf.H)
    if not attitude:
        node._attitude = []
    for k, frame in enumerate(frames):
        _see(node, frame, t + k / light.HZ)
    height = node._fresh_height(time.monotonic()) * sf.F_PX / node._f_px
    return np.array([(m.twist.twist.linear.x, m.twist.twist.linear.y) for m in node.control_messages]) / height * 90, node


@pytest.mark.parametrize('case', ['sun', 'no sun'])
def test_the_board_hears_the_floor(case):
    frames, _ = light.film('tiles', light.CASES[case], math.pi, 0.3, np.random.default_rng(5))
    told, _ = through_the_node(frames)
    assert len(told) >= 4
    assert np.abs(told - (30.0, 0.0)).max() < 2.0


def test_the_reading_waits_for_the_attitude_and_says_nothing_without_it():
    frames, _ = light.film('tiles', light.CASES['no sun'], math.pi, 0.3, np.random.default_rng(5))
    _, node = through_the_node(frames, attitude=False)
    assert not node.control_messages and node._still_new is None
    assert node._control_held['the attitude is late'] > 0


@pytest.mark.parametrize('costs, passed', [((0, 3), False), ((2, 2), True)])
def test_a_computer_that_is_too_slow_reads_less_often_and_not_later(monkeypatch, costs, passed):
    """The pictures that come in while one is taken in, and while a speed is read. A queue that stands full
    makes every speed as old as it is long."""
    frames, _ = light.film('tiles', light.CASES['no sun'], math.pi, 0.8, np.random.default_rng(5))
    t0, left, came, old = time.time() - 2.0, list(enumerate(frames)), [0.0], []

    def come(n):
        for k, frame in [left.pop(0) for _ in range(min(n, len(left)))]:
            came.append(t0 + k / light.HZ)
            node._control_velocity_time = node._depth_t = time.monotonic()
            node._still_see(frame, came[-1])

    def slow(what, n):
        def do(self, *a, _real=getattr(StillFloor, what)):
            come(n)
            if what == 'sure':
                old.append(came[-1] - self._kept[-1][0])
            return _real(self, *a)
        monkeypatch.setattr(StillFloor, what, do)

    _, node = through_the_node([])
    slow('add', costs[0]), slow('sure', costs[1])
    while left:
        come(1)
        node._still_work()
    assert len(old) > 2 and max(old) < 0.27, [round(b, 3) for b in old]
    assert (node._still_passed > 0) is passed
    assert passed or (max(old) < 0.12 and len(node.control_messages) > 2)


def test_the_height_the_pictures_are_levelled_with_does_not_jump_between_its_sources():
    node = _tracking_node(time.time())
    before, node._depth_t = node._still_height(), node._depth_t + 1.5
    node._tile_height, node._pool_depth = 1.03 * before, node._pool_depth * 1.02       # two that nearly agree
    assert node._still_height() == before
    node._depth_m -= 0.05                                                               # the hull goes 5 cm down
    node._depth_t += 1.5
    assert node._still_height() == pytest.approx(before - 0.05)
    node._pool_depth += 0.5                                                             # and a floor that is another
    assert node._still_height() == pytest.approx(node._fresh_height(time.monotonic()))


def test_the_noise_of_the_depth_does_not_pull_the_pictures_apart():
    node, rng, high = _tracking_node(time.time()), np.random.default_rng(0), []
    start = time.monotonic() - 5.0
    for k in range(100):
        node._depth_t, node._depth_m = start + 0.05 * k, -1.0 + rng.normal(0, 0.012)
        high.append(node._still_height())
    assert np.abs(np.diff(high)).max() < 0.01 < np.std(high) * 10
    for k in range(100, 160):                                       # and a dive is still followed
        node._depth_t, node._depth_m = start + 0.05 * k, -1.0 - 0.01 * (k - 100)
        high.append(node._still_height())
    assert high[-1] - high[-11] == pytest.approx(-0.1, abs=0.01)


def test_the_main_path_refuses_a_tracker_that_follows_the_light():
    t = time.time()
    node = _tracking_node(t)
    node._still_new = SimpleNamespace(x=0.0, y=0.33, t0=t - 0.1, t=t)
    px = lambda y: (0.0, y * node._focals()[1] * 0.4)  # noqa: E731
    assert node._still_agrees(px(0.33), 0.4, t) and not node._still_agrees(px(0.45), 0.4, t)
    assert node._still_agrees(px(0.33), 0.4, t + 1.0) is None, 'an old reading says nothing'
