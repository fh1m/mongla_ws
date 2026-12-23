"""The rehearsal's stand-in detector: boxes where the lens would put them, switched as a mission does.

A stand-in that put a prop in the wrong place would pass a mission that steers the wrong way,
so each box is read back through the vehicle's own optics and has to give the place it was
drawn at.
"""
import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'tools/bench'))
import rehearse_board as rb  # noqa: E402
import rehearse_props as rp  # noqa: E402

DOWN = rp.CONFIG / 'pi_downward_1280x720.json'
AHEAD = rp.CONFIG / 'pi_forward_1280x720.json'


@pytest.fixture(scope='module')
def down():
    return rp.lens_rays(DOWN)


@pytest.fixture(scope='module')
def ahead():
    return rp.lens_rays(AHEAD)


def _middle(rays, b):
    x, y = int((b[0] + b[2]) / 2), int((b[1] + b[3]) / 2)
    return rays[0][y, x], rays[1][y, x]


@pytest.mark.parametrize('heading', [0.0, math.pi / 2, math.pi])
def test_a_floor_prop_is_drawn_where_it_is(down, heading):
    prop, lens = (1.0, 2.0), (1.9, 0.9)            # 0.1 m ahead and right of the lens at heading 0
    want = rp.from_lens(prop, lens, heading)
    right, up = _middle(down, rp.floor_box(down, prop, 0.2, lens, heading, 1.2))
    assert (up * 1.2, right * 1.2) == pytest.approx(want, abs=0.01)


def test_a_turn_to_the_right_puts_what_was_ahead_on_the_left():
    assert rp.from_lens((1.0, 0.0), (0.0, 0.0), math.pi / 2) == pytest.approx((0.0, -1.0), abs=1e-9)


def test_a_gate_is_as_wide_as_it_is_and_gone_when_passed(ahead):
    b = rp.upright_box(ahead, (3.0, 0.0), 1.5, 1.0, 0.0, (0.0, 0.0), 0.0)
    row = int((b[1] + b[3]) / 2)
    assert 3.0 * (ahead[0][row, int(b[2]) - 1] - ahead[0][row, int(b[0])]) == pytest.approx(1.5, abs=0.02)
    assert rp.upright_box(ahead, (3.0, 0.0), 1.5, 1.0, 0.0, (0.0, 3.2), 0.0) is None
    assert rp.upright_box(ahead, (3.0, 0.0), 1.5, 1.0, 0.0, (0.0, 0.0), math.pi) is None


def test_a_prop_out_of_view_is_not_reported(down):
    assert rp.floor_box(down, (5.0, 0.0), 0.2, (0.0, 0.0), 0.0, 1.2) is None


@pytest.fixture
def detector():
    import rclpy
    from arati_interfaces.msg import DetectionFrame
    from sensor_msgs.msg import CameraInfo
    rclpy.init()
    d = rp.Detector('forward')
    got = {'boxes': [], 'lens': []}
    d.pub.publish = got['boxes'].append
    d.info.publish = got['lens'].append
    assert DetectionFrame and CameraInfo
    yield d, got
    d.node.destroy_node()
    rclpy.shutdown()


def _set(d, **kw):
    from rclpy.parameter import Parameter
    assert all(r.successful for r in d.node.set_parameters([Parameter(k, value=v) for k, v in kw.items()]))


def test_the_stand_in_answers_as_the_detector_does(detector):
    d, got = detector
    seen = [('gate', (1.0, 2.0, 30.0, 40.0)), ('drum', (5.0, 5.0, 20.0, 20.0)), ('flare', None)]
    d.publish(seen, 100.25)
    assert not got['boxes'], 'it starts paused, as the launch starts it'
    assert len(got['lens']) == 1, 'the camera goes on publishing its lens while the detector is paused'
    _set(d, paused=False)
    d.publish(seen, 100.25)
    _set(d, classes='gate')
    d.publish(seen, 100.5)
    first, second = got['boxes']
    assert len(first.detections) == 2 and len(second.detections) == 1
    assert second.generation == first.generation + 1, 'a class switch is a new stream'
    assert len(got['lens']) == 3


def test_the_sticks_follow_the_boards_own_curve():
    assert rb.stick_speed(1.0) == pytest.approx(rb.FULL_SPEED_MPS)
    assert rb.stick_speed(-0.3) == -rb.stick_speed(0.3)
    assert rb.stick_speed(0.3) == pytest.approx((0.7 * 0.3 + 0.3 * 0.027) * rb.FULL_SPEED_MPS)
    assert rb.stick_speed(0.03) > 0.0, 'no 5 % dead zone outside a point hold'
    assert rb.stick_speed(0.005) == 0.0


@pytest.mark.parametrize('hull, yaw, depth, hit', [
    ((0.0, 2.6), 0.0, -1.23, False),            # the bow is 5 cm short of it
    ((0.0, 2.7), 0.0, -1.23, True),
    ((0.15, 2.7), 0.0, -1.23, True),            # a roll pod's edge
    ((0.20, 2.7), 0.0, -1.23, False),           # past its side
    ((0.0, 2.7), 0.0, -0.70, False),            # over its top, from the drum's hover
    ((-0.3, 3.0), math.pi / 2, -1.23, True)])   # bow to starboard, the pole that way
def test_the_referee_calls_a_pole_only_when_the_hull_is_on_it(hull, yaw, depth, hit):
    pole = ('flare_red', 3.0, 0.0, 0.016, 0.8, 1.5)
    assert rp.hits(pole, hull, yaw, depth) is hit


def test_a_gate_is_not_a_thing_to_run_into():
    assert not rp.hits(('final_gate', 3.0, 0.0, 1.5, 1.5, 1.1), (0.0, 3.0), 0.0, -1.0)


def test_a_flare_is_seen_from_four_metres_and_its_height_tells_its_range():
    rays = rp.lens_rays(rp.CONFIG / 'pi_forward_1280x720.json')
    at = lambda m: rp.flare_box(rays, (m, 0.3), 0.016, 0.8, -0.3, (0.0, 0.0), 0.0)  # noqa: E731
    assert at(4.2) is None
    far, near = at(3.8), at(1.9)
    assert far[2] - far[0] < rp.MIN_PX, 'thinner than a model finds'
    assert (near[2] - near[0]) / (far[2] - far[0]) == pytest.approx(2.0, rel=0.05)
