"""Two raw pictures of a pole before a wall, drawn ray by ray through a bent lens and a flat port, the right eye turned: the distance is the
pole's. And what must be refused: plain water, no calibration, pictures of two instants."""
import json
import math
from types import SimpleNamespace

import cv2
import numpy as np
import pytest

from arati_vision.optics import rectifier_for
from arati_vision.stereo_range import Pair, distance

SIZE = 1280, 720
K = [[851.2, 0, 675.4], [0, 858.1, 290.3], [0, 0, 1]]
D = [-.36, .143, .0066, -.0013, -.035]
TURN = cv2.Rodrigues(np.radians([.4, 1.2, -.5]))[0]          # the right eye against the left: a bracket nobody made true
EYE = np.array([.1, .004, -.002])                           # the right lens, in the left one's axes
SAID = {'image_width': SIZE[0], 'image_height': SIZE[1], 'left': {'K': K, 'D': D}, 'right': {'K': K, 'D': D},
        'R': TURN.tolist(), 'T_m': (-TURN @ EYE).tolist(), 'off_px': .3}
_rays = []


def _drawn(metres, side, wall_m=9.):
    """Both raw pictures of a pole 0.05 m wide and 0.8 tall, `metres` ahead and `side` to the right, and its box in the left one."""
    if not _rays:
        rect, k, _ = rectifier_for(K, 'water', D)
        px = np.stack(np.meshgrid(np.arange(SIZE[0]), np.arange(SIZE[1])), -1).reshape(-1, 2).astype(float)
        p = rect.rectify(px)
        _rays.append(np.column_stack([(p[:, 0] - k[0][2]) / k[0][0], (p[:, 1] - k[1][2]) / k[1][1], np.ones(len(p))]))
    cloth = cv2.GaussianBlur(np.random.default_rng(3).integers(40, 215, (900, 1600)).astype(np.float32), (0, 0), 6)
    cloth = (cloth - cloth.mean()) * 8 + 130
    two, box = [], None
    for eye, ray in ((np.zeros(3), _rays[0]), (EYE, _rays[0] @ TURN)):
        at = eye[:2] + ray[:, :2] / ray[:, 2:] * (wall_m - eye[2])
        im = cv2.remap(cloth, ((at[:, 0] + 8) * 100).reshape(SIZE[::-1]).astype(np.float32), ((at[:, 1] + 4.5) * 100).reshape(SIZE[::-1]).astype(np.float32),
                       cv2.INTER_LINEAR, borderMode=cv2.BORDER_REFLECT)
        at = eye[:2] + ray[:, :2] / ray[:, 2:] * (metres - eye[2])
        pole = ((np.abs(at[:, 0] - side) < .025) & (np.abs(at[:, 1]) < .4)).reshape(SIZE[::-1])
        im[pole] = 20
        two.append(np.clip(im, 0, 255).astype(np.uint8))
        if box is None:
            y, x = np.nonzero(pole)
            box = (x.min() + x.max() + 1) / 2, (y.min() + y.max() + 1) / 2, x.max() + 1. - x.min(), y.max() + 1. - y.min()
    return two, box


@pytest.fixture(scope='module')
def pair():
    return Pair(SAID)


@pytest.mark.parametrize('metres, side', [(2., 0.), (2., .7), (4., -1.2), (6., 1.5)])
def test_the_pole_is_where_it_stands(pair, metres, side):
    two, box = _drawn(metres, side)
    far, sd = pair.range(*pair.level(*two), box)
    assert far == pytest.approx(math.hypot(metres, side), rel=.03) and abs(far - math.hypot(metres, side)) < 3 * sd < .5 * metres


def test_a_wrong_turn_in_the_calibration_is_felt(pair):
    """The test above can fail: a quarter of a degree nobody wrote down is metres at 6 m."""
    two, box = _drawn(6., 1.5)
    off = Pair({**SAID, 'R': (cv2.Rodrigues(np.radians([0, .25, 0]))[0] @ TURN).tolist()})
    got = off.range(*off.level(*two), box)
    assert got is None or abs(got[0] - math.hypot(6, 1.5)) > .5


def test_a_gate_is_where_its_posts_are_and_not_where_the_wall_behind_is():
    wall = cv2.GaussianBlur(np.random.default_rng(3).integers(60, 200, (720, 1500), np.uint8), (0, 0), 5)
    f, two = 1200., []
    for eye in (0, 1):
        im = np.roll(wall, -round(eye * f * .1 / 12.), 1)[:, :1280].copy()
        for x in (340, 931):
            cv2.rectangle(im, (x - round(eye * f * .1 / 3.), 150), (x + 9 - round(eye * f * .1 / 3.), 560), 20, -1)
        two.append(im)
    assert distance(*two, (340, 150, 940, 560), f, .1)[0] == pytest.approx(3., rel=.05)


def test_plain_water_has_no_distance():
    plain = np.full((720, 1280), 120, np.uint8)
    assert distance(plain, plain, (600, 200, 640, 500), 1200., .1) is None


@pytest.mark.parametrize('wrong', [{'T_m': [.1, 0, 0]}, {'T_m': [-3., 0, 0]}, {'off_px': -1.}])
def test_eyes_swapped_or_metres_apart_are_no_pair(wrong):
    with pytest.raises(ValueError):
        Pair({**SAID, **wrong})


def test_a_picture_is_paired_with_its_own_instant_and_no_calibration_is_no_node(pair, tmp_path):
    rclpy = pytest.importorskip('rclpy')
    from arati_interfaces.msg import DetectionFrame
    from sensor_msgs.msg import CompressedImage
    from arati_vision.detection.detector import Detection
    from arati_vision.detection.messages import detection_to_msg
    from arati_vision.stereo_node import StereoNode
    from rclpy.parameter import Parameter
    rclpy.init()
    try:
        with pytest.raises(ValueError, match='calibration'):
            StereoNode()
        said = tmp_path / 'pair.json'
        said.write_text(json.dumps(SAID))
        node = StereoNode(parameter_overrides=[Parameter('calibration', value=str(said))])
        out = []
        node.out = SimpleNamespace(publish=out.append)
        two, (cx, cy, w, h) = _drawn(4., .3)

        def shown(picture, ns):
            m = CompressedImage(format='jpeg', data=cv2.imencode('.jpg', picture)[1].tobytes())
            m.header.stamp.sec, m.header.stamp.nanosec = 100, ns
            return m
        found = DetectionFrame(observed=True)
        found.header.stamp.sec, found.header.stamp.nanosec = 100, 500_000_000
        found.detections.append(detection_to_msg(Detection(class_id=0, class_name='flare_red', score=.9, xyxy=(cx - w / 2, cy - h / 2, cx + w / 2, cy + h / 2))))
        node.keep(node.eyes[0], shown(two[0], 500_000_000))
        node.keep(node.eyes[1], shown(two[1], 516_000_000))         # the next one of the right eye
        node.found(found)
        assert not out and node.count['no pair'] == 1
        node.keep(node.eyes[1], shown(two[1], 500_400_000))
        node.last = -1e9
        node.found(found)
        (d,), = (o.detections for o in out)
        assert d.results[0].pose.pose.position.z == pytest.approx(math.hypot(4, .3), rel=.03) and d.results[0].pose.covariance[14] > 0
        node.destroy_node()
    finally:
        rclpy.shutdown()
