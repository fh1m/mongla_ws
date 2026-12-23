"""Light that slides over the floor must not become the hull's speed.

The floor is fine grain at a known shift; the light is a few broad bright lines with a
motion of their own, which is what the corner tracker follows. WholePicture and
LightWatch are read alone, then through the node's own board path. `LightWitness` is what is left where no floor can be read. The physics (waves,
refraction, a real camera's faults) is in tools/studies/moving_light.py.
"""
import time

import cv2
import numpy as np
import pytest

pytest.importorskip('sensor_msgs.msg')

from arati_vision.flow.flow_math import Intrinsics  # noqa: E402
from arati_vision.flow.flow_light import TRY_AGAIN_S  # noqa: E402
from arati_vision.flow.light_witness import BENT_S, LEFT_OVER, PATCHES, LightWitness  # noqa: E402
from arati_vision.flow.whole_picture import (  # noqa: E402
    DOUBT_S, LightWatch, Reading, WholePicture)
from arati_vision.optics import RefractiveRectifier  # noqa: E402
from test_flow_runtime_contracts import _gyro, _tracking_node  # noqa: E402

W, H = 640, 360
_rng = np.random.default_rng(3)
GRAIN = cv2.GaussianBlur(_rng.normal(0, 1, (H + 200, W + 200)).astype(np.float32), (0, 0), 1.0)
GRAIN *= 5.0 / GRAIN.std()
LINES = np.zeros((H + 400, W + 400), np.float32)
for _ in range(26):
    a, b = _rng.integers(0, 1000, 2), _rng.integers(0, 1000, 2)
    cv2.line(LINES, tuple(map(int, a)), tuple(map(int, b)), 1.0, 9)
LINES = 90.0 * cv2.GaussianBlur(LINES, (0, 0), 5.0)
PATTERN = _rng.normal(0, 3.0, (H, W)).astype(np.float32)


def _moved(img, dx, dy, turn=0.0):
    c, s = np.cos(turn), np.sin(turn)
    x0, y0 = (img.shape[1] - 1) / 2, (img.shape[0] - 1) / 2
    x1, y1 = (W - 1) / 2, (H - 1) / 2
    # Output pixel p sees floor point R(-turn) (p - middle - shift).
    m = np.float32([[c, s, x0 - c * (x1 + dx) - s * (y1 + dy)],
                    [-s, c, y0 + s * (x1 + dx) - c * (y1 + dy)]])
    return cv2.warpAffine(img, m, (W, H), flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP,
                          borderMode=cv2.BORDER_REFLECT)


def _bent(by):
    """The light's lines, each part drifted its own way."""
    y, x = np.mgrid[0:LINES.shape[0], 0:LINES.shape[1]].astype(np.float32)
    far = 60.0 * by
    return cv2.remap(LINES, x + far * np.sin(y / 23.0) * 4, y + far * np.sin(x / 19.0) * 4, cv2.INTER_LINEAR)


def _film(n, floor=(0.0, 0.0), light=None, turn=0.0, pattern=0.0, noise=1.5, grain=1.0, seed=5, bend=0.0):
    """`n` frames: px a frame of the floor and of the light, rad a frame of turn. `bend` is how
    far light spreads out of shape in a frame."""
    rng, out = np.random.default_rng(seed), []
    for k in range(n):
        img = 90 + grain * _moved(GRAIN, floor[0] * k, floor[1] * k, turn * k)
        if light is not None:
            img = img + _moved(_bent(bend * k) if bend else LINES, light[0] * k, light[1] * k)
        img = img + pattern * PATTERN + rng.normal(0, noise, (H, W))
        out.append(np.clip(img, 0, 255).astype(np.uint8))
    return out


def _readings(frames, turn_px=None):
    whole = WholePicture(0.12)
    return [r for r in (whole.step(f, k / 30, turn_px) for k, f in enumerate(frames)) if r is not None]


@pytest.mark.parametrize('light', [None, (6.0, 0.0), (-3.0, 5.0)])
def test_the_floor_is_read_through_light_moving_its_own_way(light):
    got = _readings(_film(13, floor=(1.5, -2.0), light=light))
    assert len(got) == 5                                         # one each half window
    for r in got:                                                # four frames a window
        assert (r.dx, r.dy) == pytest.approx((6.0, -8.0), abs=0.4)


def test_a_dropped_frame_costs_no_reading():
    frames, whole, got = _film(16, floor=(0.0, 6.0)), WholePicture(0.12), []
    for k, f in enumerate(frames):
        if k != 6:                                   # the half that lost it is a frame longer
            got.append(whole.step(f, k / 30))
    got = [r for r in got if r is not None]
    assert max(b.t - a.t for a, b in zip(got, got[1:])) < 0.11
    for r in got:
        assert r.dy / (r.t - r.t0) == pytest.approx(180.0, abs=4.0)


def test_lost_frames_make_one_longer_window_and_no_silence():
    # 0.13 s lost: the next frame is read at once, over the time it really spans.
    whole, frames, got = WholePicture(0.12), _film(24, floor=(0.0, 3.0)), []
    for k in [*range(9), *range(12, 16), 23]:
        got.append((k, whole.step(frames[k], k / 30)))
    got = {k: r for k, r in got if r is not None}
    assert list(got) == [4, 6, 8, 12, 14], 'and after a longer gap it starts again'
    assert got[12].t - got[12].t0 == pytest.approx(6 / 30)
    assert all(r.dy / (r.t - r.t0) == pytest.approx(90.0, abs=3.0) for r in got.values())


def test_a_stretched_window_does_not_accuse_the_tracker():
    # It holds a motion the tracker's own window has seen end.
    frames = _film(13, floor=(0.0, 3.0))
    for times, caught in ((range(5), True), ((0, 1, 2, 6), False)):
        _, node = _through_the_node([frames[k] for k in times], caustics=True, at=times,
                                    tracked=((0.0, 0.0), 0.1, 0.12, 40, False))
        assert node._light_moves(node._light_tracked[0]) is caught, times


def test_a_turn_is_told_from_a_shift():
    got = _readings(_film(9, floor=(1.5, -2.0), turn=np.radians(5.0) / 30))
    assert len(got) == 3
    for r in got:
        assert (r.dx, r.dy) == pytest.approx((6.0, -8.0), abs=0.6)


def _turned(frames, rate):
    whole = WholePicture(0.12)
    return [r for r in (whole.step(f, k / 30, None, lambda t0, t: rate * (t - t0), ((W - 1) / 2, (H - 1) / 2))
                        for k, f in enumerate(frames)) if r is not None]


@pytest.mark.parametrize('deg_s', [20.0, -40.0, 90.0])
@pytest.mark.parametrize('step', [0.0, 2.0])
def test_the_floor_is_read_through_a_fast_turn(deg_s, step):
    # The floor slides `step` px a frame down the picture, whichever way it has turned.
    rate, at, frames = np.radians(deg_s), np.zeros(2), []
    for k in range(11):
        frames.append(np.clip(90 + _moved(GRAIN, *at, rate * k / 30) + _moved(LINES, 6.0 * k, 0.0), 0, 255
                              ).astype(np.uint8))
        c, s = np.cos(rate / 30), np.sin(rate / 30)
        at = np.array([c * at[0] - s * at[1], s * at[0] + c * at[1]]) + (-step * s / 2, step)
    got = _turned(frames, rate)
    assert len(got) == 4
    for r in got:                                    # as the middle of the window sees it
        assert (r.dx, r.dy) == pytest.approx((0.0, 4 * step), abs=0.5)


def test_a_gyro_with_the_wrong_sign_silences_the_reading_and_never_bends_it():
    frames = _film(11, floor=(1.5, -2.0), turn=np.radians(20.0) / 30)
    assert _turned(frames, np.radians(20.0)) and not _turned(frames, -np.radians(20.0))


def test_the_cameras_own_pattern_is_not_a_floor_in_a_turn():
    assert not _turned(_film(13, grain=0.0, pattern=1.0), np.radians(20.0))


def test_a_picture_with_no_floor_in_it_gives_no_reading():
    assert not _readings(_film(13, grain=0.0, noise=6.0))


def test_the_cameras_own_pattern_is_not_a_hull_at_rest():
    # The floor is too faint to see, and only the fixed pattern repeats.
    assert not _readings(_film(13, floor=(3.0, 0.0), grain=0.0, pattern=1.0))


def test_a_hull_that_starts_at_rest_is_read_at_rest():
    # Every mission starts so, and the tracker is on the light.
    got = _readings(_film(13, light=(6.0, 0.0)), turn_px=lambda t0, t: (0.0, 0.1))
    assert len(got) == 5 and all(np.hypot(r.dx, r.dy) < 0.4 for r in got)


def test_a_rocking_hull_shows_the_pattern_up_until_the_floor_is_seen_again():
    def rocks_once(t0, t):
        return (0.0, 8.0) if t0 < 0.2 <= t else (0.0, 0.1)
    still = _film(17, grain=0.0, pattern=1.0)
    assert [round(r.t, 2) for r in _readings(still, rocks_once)] == [0.13], 'barred from the rock on'
    got = _readings(still + _film(9, floor=(3.0, 0.0)), rocks_once)
    assert got[-1].dx == pytest.approx(12.0, abs=0.5)


def test_a_floor_moving_behind_the_pattern_is_the_one_read():
    got = _readings(_film(13, floor=(3.0, 0.0), pattern=1.0))
    assert got and all((r.dx, r.dy) == pytest.approx((12.0, 0.0), abs=0.5) for r in got)


def test_a_hull_that_glides_to_rest_is_followed_to_rest():
    at, frames = 0.0, []
    for k in range(29):
        frames += _film(1, floor=(0, 0), seed=k) if at == 0.0 else [np.clip(
            90 + _moved(GRAIN, at, 0.0) + np.random.default_rng(k).normal(0, 1.5, (H, W)),
            0, 255).astype(np.uint8)]
        at += 3.0 * np.exp(-k / 6.0)
    got = _readings(frames)
    assert len(got) == 13 and abs(got[-1].dx) < 0.5, 'the last windows are the hold'


def test_a_repeating_floor_is_not_read_one_repeat_off():
    tiles = np.zeros((H + 200, W + 200), np.float32)
    tiles[::20, :] = tiles[:, ::20] = -60.0
    frames = [np.clip(120 + _moved(tiles, 3.5 * k, 0.0), 0, 255).astype(np.uint8) for k in range(13)]
    assert all(r.dx == pytest.approx(14.0, abs=0.5) for r in _readings(frames)), 'never -6'


def test_the_tracker_is_doubted_until_a_reading_agrees_or_the_doubt_runs_out():
    watch, moving = LightWatch(), Reading(0.0, 10.0, 0.1, 0.0, 0.12)
    assert not watch.judge(moving, (0.3, 9.0), 0.12) and not watch.doubts(0.2)
    assert watch.judge(moving, None, 0.0) and not watch.doubts(0.2), 'silence is not a lie'
    assert watch.judge(moving, (30.0, 0.0), 0.12) and watch.doubts(0.2)
    assert not watch.judge(moving._replace(t0=0.3, t=0.42), (0.0, 10.0), 0.12)
    assert not watch.doubts(0.5)
    watch.judge(moving, (30.0, 0.0), 0.12)
    assert not watch.doubts(0.12 + DOUBT_S + 0.1)


def _through_the_node(frames, caustics, yaw_rate=0.0, turns=False, tracked=None, at=None):
    """What the board is sent: forward speed (m/s) for each sample."""
    t = time.time() - 2.0
    node = _tracking_node(t)
    node._intr = Intrinsics(500.0, 500.0, W / 2, H / 2, np.zeros(5), W, H)
    node._refract = RefractiveRectifier(500.0, 500.0, W / 2, H / 2)
    node.get_parameter = lambda name: type('P', (), {
        'value': {'caustic_suppression': caustics, 'control_flow_turns': turns}.get(name, False)})
    node._n_light = 0
    node._yaw_rate_buf.clear()
    node._yaw_rate_buf.extend(_gyro(t - 1.0, t + 3.0, yaw_rate))
    if tracked is not None:
        node._track_control = lambda gray, t: tracked
    for k, f in enumerate(frames):
        node._control_velocity_time = node._depth_t = time.monotonic()
        node._process_control(f, t + (k if at is None else at[k]) / 30)
    return np.array([(m.twist.twist.linear.x, m.twist.twist.linear.y) for m in node.control_messages]), node


def test_the_board_hears_the_floor_and_not_the_light():
    floor, light = (0.0, 1.0), (5.0, 0.0)
    fooled, node = _through_the_node(_film(31, floor=floor, light=light), caustics=False)
    metres = node._fresh_height(time.monotonic()) / node._f_px * 30          # one px a frame, m/s
    assert len(fooled) and np.median(np.abs(fooled[:, 1])) > 2.0 * metres, 'the light must fool the tracker'
    told, node = _through_the_node(_film(31, floor=floor, light=light), caustics=True)
    settled = told[2:]                       # the tracker may speak once before the first reading
    assert len(settled) >= 4 and node._n_light >= 4
    assert np.abs(settled - (metres, 0.0)).max() < 0.4 * metres
    assert node._tracker_rests(node._light_tracked[0] + 0.1), 'it is not run while it is not believed'
    assert not node._tracker_rests(node._light_tracked[0] + TRY_AGAIN_S - 0.1), 'and is tried again'


def test_a_doubted_tracker_that_finds_nothing_goes_back_to_rest():
    # It seeds new points at every frame then, and starved the whole picture of frames.
    _, node = _through_the_node(_film(16, floor=(0.0, 1.0), light=(5.0, 0.0)), caustics=True)
    ran, at = [], node._light_tracked[0]
    node._track_control = lambda gray, t: ran.append(t)
    frame = _film(1)[0]
    for k in range(1, 270):                          # nine seconds with no answer from it
        node._control_velocity_time = node._depth_t = time.monotonic()
        node._process_control(frame, at + k / 30)
    assert 20 <= len(ran) <= 35, 'three tries of 0.3 s'


def test_the_whole_picture_rests_while_they_agree_and_wakes_in_time(monkeypatch):
    read, spectra = [], WholePicture._spectra
    monkeypatch.setattr(WholePicture, '_spectra', lambda self, *a: read.append(1) or spectra(self, *a))
    calm = _film(61, floor=(0.0, 2.0))
    _, node = _through_the_node(calm, caustics=True)
    assert 6 <= len(read) <= 15, 'two seconds: some of 30 half windows'
    # The sun comes out after a second: the light slides, the floor goes on as before.
    lit = [f if k < 30 else np.clip(f + _moved(LINES, 5.0 * (k - 30), 0.0), 0, 255).astype(np.uint8)
           for k, f in enumerate(calm)]
    _, node = _through_the_node(lit, caustics=True)
    assert node._light_moves(node._light_tracked[0]) and node._n_light >= 3


def test_a_steady_light_changes_nothing_the_board_hears():
    frames = _film(31, floor=(0.5, 2.0))
    off, _ = _through_the_node(frames, caustics=False)
    on, node = _through_the_node(frames, caustics=True)
    assert len(on) == len(off) and node._n_light == 0
    # The switch also erodes a floor scored as sunny, which moves the tracker by a hair.
    np.testing.assert_allclose(on, off, atol=0.001)


def test_an_arc_is_flown_on_the_floor_and_not_on_the_light():
    # 0.5 rad/s: past what a median is trusted with. The picture turns against the hull.
    turn = -0.5 / 30
    frames = _film(31, floor=(0.0, 0.0), light=(5.0, 0.0), turn=turn)
    told, node = _through_the_node(frames, caustics=True, yaw_rate=0.5, turns=True)
    metres = node._fresh_height(time.monotonic()) / node._f_px * 30
    assert node._n_light >= 8 and np.abs(told[3:]).max() < 0.4 * metres, 'turning on the spot'
    told, _ = _through_the_node(frames, caustics=True, yaw_rate=0.5)
    assert not len(told), 'control_flow_turns off sends nothing from a turn'


@pytest.mark.parametrize('fitted', [False, True])
def test_only_a_shift_with_the_turn_taken_out_can_be_caught_lying(fitted):
    # In a turn a median is of points going every way; it says nothing about the light.
    _, node = _through_the_node(_film(16, floor=(0.0, 1.0), turn=-0.5 / 30), caustics=True, yaw_rate=0.5,
                                tracked=((20.0, 0.0), 0.1, 0.12, 40, fitted))
    assert node._light_moves(node._light_tracked[0]) is fitted


# ── a floor too faint to be read: only the pictures can say the tracker is wrong ──

def test_where_no_floor_can_be_read_light_is_silence_and_not_a_speed(monkeypatch):
    # With no reading nothing contradicts the tracker (B-191): only what is left over does.
    monkeypatch.setattr(WholePicture, 'step', lambda self, *a: None)
    frames = _film(31, floor=(0.0, 1.0), light=(5.0, 0.0), grain=0.05, bend=0.012)
    fooled, _ = _through_the_node(frames, caustics=False)
    assert len(fooled) >= 8, 'the light must fool the tracker'
    told, node = _through_the_node(frames, caustics=True)
    assert len(told) == 0 and node._n_unborne >= 8


def test_a_floor_under_the_cameras_noise_is_read_through_moving_light():
    # Votes from detail that is only noise hid it (measured-bars 158).
    got = _readings(_film(16, floor=(0.5, 2.0), light=(5.0, 0.0), grain=0.35, noise=3.0, bend=0.012))
    assert len(got) >= 4
    for r in got:
        assert np.hypot(r.dx - 2.0, r.dy - 8.0) < 0.5


@pytest.mark.parametrize('grain', [1.0, 0.5])
def test_a_faint_floor_in_even_light_is_still_heard(grain):
    frames = _film(31, floor=(0.5, 2.0), grain=grain)
    off, _ = _through_the_node(frames, caustics=False)
    on, node = _through_the_node(frames, caustics=True)
    assert len(on) >= len(off) >= 8 and node._n_unborne == 0


def _verdicts(frames, said, turn=None):
    """The witness's word on a tracker that says `said` px a frame, over four-frame windows."""
    witness, out = LightWitness(), []
    for k, f in enumerate(frames):
        witness.see(f, k / 30)
        if k >= 4 and k % 2 == 0:
            out.append(witness.bears_out((4 * said[0], 4 * said[1]), 4 / 30, turn))
    return out, witness


def test_a_true_shift_leaves_nothing_over_and_a_false_one_does():
    frames = _film(21, floor=(0.5, 2.0), light=(0.5, 2.0))
    out, witness = _verdicts(frames, (0.5, 2.0))
    assert all(out) and witness.left_over < LEFT_OVER / 2
    out, witness = _verdicts(frames, (3.0, 2.0))
    assert not any(out) and witness.left_over > LEFT_OVER


def test_a_floor_seen_between_the_lights_bears_the_tracker_out_once_light_would_have_bent():
    frames = _film(21, floor=(0.5, 2.0), light=(5.0, 0.0), grain=8.0, bend=0.012)
    out, witness = _verdicts(frames, (0.5, 2.0))
    assert witness.left_over > LEFT_OVER and witness.patches >= PATCHES
    first = next(k for k, ok in enumerate(out) if ok)
    assert (4 + 2 * first) / 30 >= BENT_S, 'a patch of light matches over less'
    assert all(out[first:])


def test_a_turn_is_carried_along():
    # Bright lines painted on the floor, turning with it.
    frames = [np.clip(90 + _moved(LINES, 0, 0, 0.02 * k), 0, 255).astype(np.uint8) for k in range(21)]
    assert all(_verdicts(frames, (0.0, 0.0), lambda t0, t: 0.02 * 30 * (t - t0))[0])
    assert not all(_verdicts(frames, (0.0, 0.0))[0])


def test_a_silent_tracker_starts_the_witness_afresh():
    frames, witness = _film(40, floor=(0.5, 2.0)), LightWitness()
    for k, f in enumerate(frames):
        witness.see(f, k / 30)
        if k in (6, 8, 30):         # nothing said in between, and it moved otherwise for all we know
            assert witness.bears_out((2.0, 8.0), 4 / 30)
            assert len(witness._said) == {6: 1, 8: 2, 30: 1}[k]
