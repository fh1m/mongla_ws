"""A flare too thin for a model's box is found by its length, and called by its paint."""
import time

import cv2
import numpy as np
import pytest

from arati_vision.detection.detector import Detection
from arati_vision.detection.flares import NAMES, flares_in, name_of, wanted, with_flares
from arati_vision.detection.poles import Level, find

# Yellow is lit brighter than the water in green, and blue in blue: each still lacks the other.
PAINT = {'flare_red': (40, 40, 200), 'flare_yellow': (40, 200, 220), 'flare_blue': (200, 60, 30),
         'white': (225, 225, 225)}


def _pool(seed=0, noise=2.0):
    """Blue-green water, lighter towards the surface, with a little unevenness."""
    rng = np.random.default_rng(seed)
    down = np.linspace(1.15, 0.75, 480)[:, None, None]
    water = np.full((480, 640, 3), (150.0, 130.0, 35.0)) * down
    water *= 1.0 + 0.04 * cv2.GaussianBlur(rng.normal(size=(480, 640)), (0, 0), 25)[..., None] * 25
    return water, rng, noise


def _with(pole, width, x=300.0, top=225.0, foot=375.0, share=0.5, lean=0.0, seed=0):
    """The pool with one pole; `share` of its own colour is left after the water between."""
    im, rng, noise = _pool(seed)
    rows, cols = np.mgrid[0:480, 0:640].astype(float)
    middle = x + lean * (rows - 300.0)
    on = np.clip(width / 2 + 0.5 - np.abs(cols - middle), 0, 1) * ((rows >= top) & (rows < foot))
    if pole:
        paint = share * np.array(PAINT[pole], float) + (1 - share) * im
        im = im + on[..., None] * (paint - im)
    return np.clip(cv2.GaussianBlur(im, (0, 0), 0.6) + rng.normal(0, noise, im.shape), 0, 255).astype(np.uint8)


@pytest.mark.parametrize('name', NAMES)
@pytest.mark.parametrize('seed', (0, 1))
def test_a_flare_three_pixels_wide_is_found_and_named(name, seed):
    got = flares_in(_with(name, 3.0, x=200 + 90 * seed, lean=0.03, seed=seed), set(NAMES))
    assert [d.class_name for d in got] == [name]
    assert abs(got[0].cx - (200 + 90 * seed)) < 4
    top, foot = got[0].xyxy[1], got[0].xyxy[3]
    assert abs(top - 225) < 10 and abs(foot - 375) < 10
    # Its width is told from its height, so the distance is good to a tenth.
    assert got[0].width == pytest.approx(3.0, rel=0.1)


def test_only_the_flares_asked_for_come_back():
    frame = _with('flare_red', 3.0)
    assert flares_in(frame, {'flare_blue'}) == []
    assert len(flares_in(frame, {'flare_red'})) == 1


def test_a_white_pole_and_an_empty_pool_are_no_flare():
    assert flares_in(_with('white', 4.0), set(NAMES)) == []
    assert flares_in(_with(None, 0.0), set(NAMES)) == []


def test_a_line_on_the_floor_is_not_a_pole():
    # It ends far below a level line of sight; what stands on the floor and is tall does not.
    assert find(_with('flare_red', 3.0, top=320.0, foot=470.0)) == []


def test_a_level_line_of_sight_moves_with_the_hulls_lean():
    level = Level.plain((480, 640))
    assert level.falls((320.0, 240.0))[0] == pytest.approx(0.0, abs=1e-9)
    # Nose up, a level line falls lower in the picture: the same marks are then no floor line.
    nose_up = Level.plain((480, 640), pitch=0.2)
    assert nose_up.falls((320.0, 340.0))[0] < 0.0 < nose_up.falls((320.0, 370.0))[0]
    # Right side down, what is on the right and level with the lens in the picture is below it.
    assert Level.plain((480, 640), roll=0.1).falls((500.0, 240.0))[0] > 0.02
    marks = _with('flare_red', 3.0, top=320.0, foot=470.0)
    assert len(flares_in(marks, set(NAMES), nose_up)) == 1


def _standing(over, far, tall=0.8, banded=False, seed=0):
    """A red pole `tall` m high on the floor `over` m below the lens, `far` m off, and its rows."""
    focal = 0.886 * 640
    top, foot = 240.0 + focal * (over - tall) / far, 240.0 + focal * over / far
    frame = _with('flare_red', max(2.0, focal * 0.016 / far * (1.3 if banded else 1.0)), top=top, foot=foot, seed=seed)
    return frame, top, foot


def test_a_flare_is_told_from_a_gates_leg_by_how_tall_it_stands():
    for over in (0.9, 1.3):
        level = Level.plain((480, 640), over=over)
        frame, top, foot = _standing(over, 3.0)
        got = flares_in(frame, {'flare_red'}, level)
        assert len(got) == 1 and abs(got[0].xyxy[1] - top) < 8 and abs(got[0].xyxy[3] - foot) < 8, over
        leg, *_ = _standing(over, 5.0, tall=1.5, banded=True)
        assert flares_in(leg, {'flare_red'}, level) == [], 'a leg is 1.5 m tall'
        assert len(flares_in(leg, {'flare_red'})) == 1, 'with no height known nothing tells them apart'


def test_a_flare_the_hull_looks_down_on_is_found():
    """Its top is well below a level line of sight then, as a floor line's is: only the height tells."""
    frame, *_ = _standing(1.5, 3.0)
    assert flares_in(frame, {'flare_red'}) == []
    assert len(flares_in(frame, {'flare_red'}, Level.plain((480, 640), over=1.5))) == 1


def test_a_shadow_in_line_with_a_flare_does_not_lengthen_it():
    over, far = 1.2, 3.0
    frame, top, foot = _standing(over, far)
    rows = np.arange(480)
    shadow = (rows >= foot) & (rows < foot + 60)
    dim = frame.astype(float)
    dim[shadow, 298:303] *= 0.93
    got = flares_in(np.clip(dim, 0, 255).astype(np.uint8), {'flare_red'}, Level.plain((480, 640), over=over))
    assert len(got) == 1 and abs(got[0].xyxy[3] - foot) < 12


def test_a_wall_corner_is_not_a_pole():
    im, rng, _ = _pool()
    im[:, 320:] *= 0.8
    assert find(np.clip(im + rng.normal(0, 2.0, im.shape), 0, 255).astype(np.uint8)) == []


@pytest.mark.parametrize('colour, name', [((-0.3, -0.3, 0.2), 'flare_red'), ((-0.3, -0.1, 0.2), 'flare_yellow'),
                                         ((-0.1, -0.25, 0.0), 'flare_blue'), ((-0.01, -0.01, 0.5), None),
                                         ((-0.09, -0.02, 0.53), None), ((-0.7, -0.7, 2.7), 'flare_red')])
def test_the_paint_is_read_from_what_is_missing(colour, name):
    assert name_of(colour) == name


def test_the_search_runs_only_when_a_flare_is_asked_for():
    assert wanted(None) == set() and wanted(['']) == set() and wanted(['gate']) == set()
    assert wanted(['Flare_Red', 'gate']) == {'flare_red'}


def test_a_flare_is_as_wide_as_its_pole_not_as_the_foot_it_stands_on():
    # What the full mission of 2026-12-25 met: the model's box holds the foot plate, and its width
    # read 1.3 m for a flare 4 m away.
    model = Detection(class_id=4, class_name='flare_red', score=0.9, xyxy=(270.0, 100.0, 340.0, 400.0))
    pole = Detection(class_id=0, class_name='flare_red', score=0.6, xyxy=(302.0, 102.0, 308.0, 400.0))
    other = Detection(class_id=0, class_name='flare_red', score=0.6, xyxy=(402.0, 100.0, 408.0, 400.0))
    gate = Detection(class_id=0, class_name='final_gate', score=0.9, xyxy=(100.0, 100.0, 500.0, 400.0))
    got = with_flares([gate, model], [pole, other])
    assert got[0] == gate, 'only a flare is drawn in'
    assert (got[1].xyxy, got[1].class_id, got[1].score) == (pole.xyxy, 4, 0.9)
    assert got[2:] == [other]
    alone = with_flares([model], [])[0]
    assert alone.width == pytest.approx(300.0 / 50.0) and alone.cx == model.cx and alone.height == model.height
    # A pole that is a piece of it (its top lost in glare) is a worse height than the model's.
    piece = Detection(class_id=0, class_name='flare_red', score=0.6, xyxy=(303.0, 250.0, 306.0, 400.0))
    assert with_flares([model], [piece])[0].width == pytest.approx(6.0)


# ── the detector node ──

def _found(node, frame):
    search = node._find_flares(frame)
    return search.result() if search else []


def _node(pitch=0.0, classes=('flare_red',), on=True):
    import time

    from arati_vision.detector_node import DetectorNode
    node = object.__new__(DetectorNode)
    node._flares_on, node._pending_allowlist, node._flare_search = on, list(classes), None
    node._flare_x, node._flare_looks = None, 0
    node._lean, node._over, node._rays = (time.monotonic(), 0.0, pitch), (-np.inf, np.nan, np.nan), None
    node._depth = -np.inf, np.nan
    return node


def test_the_node_searches_only_for_the_flares_its_classes_name():
    frame = _with('flare_red', 3.0)
    assert [d.class_name for d in _found(_node(), frame)] == ['flare_red']
    assert _found(_node(classes=['gate']), frame) == []
    assert _found(_node(classes=[]), frame) == []
    assert _found(_node(on=False), frame) == []


def test_the_node_uses_the_boards_pitch_while_it_is_fresh():
    from sensor_msgs.msg import Imu
    marks, node = _with('flare_red', 3.0, top=320.0, foot=470.0), _node()
    assert _found(node, marks) == []
    msg = Imu()
    msg.orientation.w, msg.orientation.y = float(np.cos(0.1)), float(np.sin(0.1))   # nose up 0.2 rad
    node._on_attitude(msg)
    assert len(_found(node, marks)) == 1
    node._lean = (node._lean[0] - 1.0, *node._lean[1:])
    assert _found(node, marks) == [], 'an old one is not used'
    msg.orientation_covariance[0] = -1.0        # the board gave no attitude
    before = node._lean
    node._on_attitude(msg)
    assert node._lean == before


def test_a_strip_finds_the_same_pole_where_it_stands_in_the_picture():
    frame = _with('flare_red', 3.0)
    whole = flares_in(frame, {'flare_red'})[0]
    near = flares_in(frame, {'flare_red'}, strip=(whole.cx - 70.0, whole.cx + 90.0))[0]
    assert near.cx == pytest.approx(whole.cx, abs=1.0) and near.height == pytest.approx(whole.height, rel=0.05)
    assert flares_in(frame, {'flare_red'}, strip=(whole.cx + 60.0, whole.cx + 220.0)) == []


def test_a_known_flare_is_looked_for_near_there_and_everywhere_each_fourth_time(monkeypatch):
    from arati_vision import detector_node as D
    strips, node, frame = [], _node(), _with('flare_red', 3.0)
    monkeypatch.setattr(D, 'flares_in', lambda f, names, level, strip: strips.append(strip) or [])
    node._flare_x = 300.0
    for _ in range(4):
        node._find_flares(frame).result()
    assert strips == [(220.0, 380.0)] * 3 + [None]
    node._flare_x = None
    node._find_flares(frame).result()
    assert strips[-1] is None


def test_the_joints_of_a_tiled_wall_are_not_flares():
    """The end wall of a pool ahead: 24 to 37 dark lines read as red flares, and the hull swam at them."""
    im, rng, noise = _pool()
    cols, on = np.arange(640.0), np.zeros(640)
    for x in range(12, 640, 17):
        on = np.maximum(on, np.clip(0.5 + 0.5 - np.abs(cols - x), 0, 1))
    im[96:340] *= (1.0 - 0.45 * on)[:, None]
    frame = np.clip(cv2.GaussianBlur(im, (0, 0), 0.6) + rng.normal(0, noise, im.shape), 0, 255).astype(np.uint8)
    assert len([p for p in find(frame) if name_of(p.colour) == 'flare_red']) > 10       # they are seen as poles
    assert flares_in(frame, set(NAMES)) == []


def test_the_node_uses_the_height_the_lens_and_the_lean_it_is_told():
    from sensor_msgs.msg import CameraInfo, Range
    node, over = _node(), 1.3
    leg, *_ = _standing(over, 5.0, tall=1.5, banded=True)
    assert len(_found(node, leg)) == 1
    node._on_height(Range(range=over))
    assert _found(node, leg) == []
    node._over = node._over[0] - 5.0, over, np.nan
    assert len(_found(node, leg)) == 1, 'an old height is not used'
    # In a turn the floor is not measured. It stays where it was, and the hull is 0.4 m higher over it now.
    from arati_interfaces.msg import AratiState
    node._on_state(AratiState(depth_m=-1.0))
    node._on_height(Range(range=over - 0.4))
    node._over = (node._over[0] - 40.0, *node._over[1:])
    node._on_state(AratiState(depth_m=-0.6))
    assert node._height(time.monotonic()) == pytest.approx(over)
    assert _found(node, leg) == []
    node._over = (node._over[0] - 40.0, *node._over[1:])
    assert np.isnan(node._height(time.monotonic())), 'but not for ever'
    # The forward lens looks 70 px above the middle of its picture: a level line falls there, not in the middle.
    node.get_parameter = lambda name: type('P', (), {'value': 'water'})
    info = CameraInfo(k=[425.6, 0.0, 337.7, 0.0, 425.6, 145.2, 0.0, 0.0, 1.0])
    node._on_lens(info)
    level = node._level((480, 640))
    assert level.falls((337.7, 145.2))[0] == pytest.approx(0.0, abs=1e-6)
    assert level.falls((337.7, 240.0))[0] == pytest.approx(94.8 / (425.6 * 1.333), rel=0.03)
