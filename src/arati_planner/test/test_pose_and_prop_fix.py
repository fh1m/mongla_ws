"""The mission-facing half of localization: EXECUTED, not grepped.

Every test here calls the real unbound method with a fake mission, the same
pattern `test_fix_position.py` uses. That matters more than usual for this
surface: `pose()`, `range_to()` and `fix_from_prop()` reached the vehicle
covered only by a reachability test that greps for their names, and a grep
passes whether or not the body raises.
"""
import math
import time

from unittest.mock import MagicMock

import pytest

from arati_localization.course_map import Course, Prop
from arati_planner.arati_dsl import AratiMission
from arati_planner.dsl_position import WhereMixin


@pytest.fixture(autouse=True)
def _lens_at_the_middle(monkeypatch):
    """These cases are the sight line alone; the mount has its own
    (test_a_prop_fix_is_the_hulls_place.py), and so has the filter's heading sigma."""
    from arati_localization import frames
    monkeypatch.setattr(frames, 'load', lambda *a: frames.Offsets(
        downward_cam=None, forward_cam=(0.0, 0.0, 0.0), baro=None))
    monkeypatch.setattr(WhereMixin, '_heading_sigma', lambda self: 0.0)


class _Odom:
    def __init__(self, frame='pool', x=1.5, y=-2.0, z=1.2, yaw_deg=30.0):
        # /arati/odom is NED: position.z is +depth (1.2 m down)
        r = math.radians(yaw_deg) * 0.5
        self.header = type('H', (), {'frame_id': frame})()
        pos = type('P', (), {'x': x, 'y': y, 'z': z})()
        quat = type('Q', (), {'w': math.cos(r), 'x': 0.0,
                              'y': 0.0, 'z': math.sin(r)})()
        inner = type('I', (), {'position': pos, 'orientation': quat})()
        self.pose = type('PP', (), {'pose': inner})()


def _mission(odom=None, warned=None):
    m = MagicMock()
    m._odom = odom
    m._odom_sub = object()          # already subscribed: skip the ROS path
    # A live estimate: its stamp moved just now. Freshness itself is driven
    # for real in test_a_stopped_localiser_gives_no_pose.py; here the fake
    # answers the same question from the same field.
    m._odom_moved = time.monotonic()
    m._odom_fresh = lambda timeout: odom is not None
    m._pose_frame_warned = False
    m.log = MagicMock()
    return m


# --------------------------------------------------------------------------- #
#  pose(): absence is safe, a plausible wrong number is not
# --------------------------------------------------------------------------- #
def test_a_pool_frame_pose_is_returned_and_decoded():
    got = AratiMission.pose(_mission(_Odom(yaw_deg=30.0)))
    assert got is not None
    x, y, z, yaw = got
    assert x == pytest.approx(1.5)
    assert y == pytest.approx(-2.0)
    assert z == pytest.approx(-1.2)     # pose() returns depth negative, as the stack does
    assert yaw == pytest.approx(30.0, abs=1e-6)


def test_an_UNANCHORED_pose_is_withheld():
    """Before the anchor the estimate is in the board's boot frame, so
    comparing it against a course coordinate compares across a rotation. The
    numbers look exactly like a good reading."""
    m = _mission(_Odom(frame='odom'))
    assert AratiMission.pose(m) is None
    assert m.log.warning.called


def test_the_withholding_warning_fires_once_not_every_call():
    m = _mission(_Odom(frame='odom'))
    for _ in range(5):
        AratiMission.pose(m)
    assert m.log.warning.call_count == 1


def test_any_frame_opts_in_to_the_unanchored_reading():
    """A diagnostic may genuinely want to watch the filter converge. Opt-in,
    so it cannot be what a mission does by accident."""
    got = AratiMission.pose(_mission(_Odom(frame='odom')), any_frame=True)
    assert got is not None and got[0] == pytest.approx(1.5)


def test_no_odom_at_all_is_None():
    """With nothing published the call must time out and answer None.

    `timeout=0` still takes the deadline path; a real `Node` is needed because
    the method pumps the executor rather than sleeping (the mission thread owns
    it, so a bare sleep would receive nothing).
    """
    import rclpy
    from rclpy.node import Node

    started = not rclpy.ok()
    if started:
        rclpy.init()
    node = Node('pose_timeout_probe')
    try:
        m = _mission(None)
        m.client = type('C', (), {'node': node})()
        assert AratiMission.pose(m, timeout=0.05) is None
    finally:
        node.destroy_node()
        if started and rclpy.ok():
            rclpy.shutdown()


def test_yaw_decodes_across_the_wrap():
    for deg in (0.0, 89.0, 179.0, -179.0, -90.0):
        got = AratiMission.pose(_mission(_Odom(yaw_deg=deg)))
        assert got[3] == pytest.approx(deg, abs=1e-6)


# --------------------------------------------------------------------------- #
#  range_to(): the pinhole range and its RANGE-DEPENDENT sigma
# --------------------------------------------------------------------------- #
def _ranger(boxes, width_px=640.0, f_px=500.0):
    m = MagicMock()
    m.camera = 'forward'
    m._img_size = {'forward': (width_px, 480.0)}
    # A calibrated pinhole in air: these cases test the range relation alone.
    m._cam_k = {'forward': (f_px, f_px, width_px / 2.0, 240.0)}
    m._cam_d = {}
    m.medium = 'air'
    m._records.return_value = boxes
    return m


def test_range_is_the_pinhole_relation():
    # width_for('gate') is the real table; use a class that is in it.
    from arati_vision.target_geometry import width_for
    w = width_for('gate')
    if w <= 0.0:
        pytest.skip('no gate width in the table')
    # A box of f*W/Z px must read back as Z.
    f_px, z_true = 500.0, 3.0
    px = f_px * w / z_true
    got = AratiMission.range_to(_ranger([('gate', 320.0, 240.0, px, px, 0.9)],
                                         f_px=f_px), 'gate')
    assert got is not None
    z, sigma = got
    assert z == pytest.approx(z_true, rel=1e-6)


def test_sigma_grows_with_the_SQUARE_of_range_where_the_pixels_run_out():
    """`dZ/dw = -Z^2/(fW)`. A constant sigma would tell the filter a 5 m
    reading is as good as a 1 m one, which is how a landmark fix poisons a
    position estimate. Near, what is left is a share of the range: the size itself."""
    from arati_vision.target_geometry import width_for
    w = width_for('gate')
    if w <= 0.0:
        pytest.skip('no gate width in the table')
    f_px = 500.0
    near = AratiMission.range_to(
        _ranger([('gate', 2000.0, 0, f_px * w / 150.0, 10, 0.9)], 4000.0, f_px), 'gate')
    far = AratiMission.range_to(
        _ranger([('gate', 2000.0, 0, f_px * w / 300.0, 10, 0.9)], 4000.0, f_px), 'gate')
    # Twice the range, four times the sigma; and twice it close by.
    assert far[1] / near[1] == pytest.approx(4.0, rel=0.05)
    close, twice = (AratiMission.range_to(_ranger([('gate', 2000.0, 0, f_px * w / z, 10, 0.9)], 4000.0, f_px),
                                          'gate')[1] for z in (1.0, 2.0))
    assert twice / close == pytest.approx(2.0, rel=0.05)


def test_the_LARGEST_box_sets_the_range_not_the_most_confident():
    """Size is what range is read off. A small confident box is a worse range
    than a large doubtful one -- same rule as `identity.pick_structure`."""
    from arati_vision.target_geometry import width_for
    if not width_for('gate') > 0.0:
        pytest.skip('no gate width in the table')
    boxes = [('gate', 320.0, 0, 20.0, 10, 0.99), ('gate', 320.0, 0, 80.0, 10, 0.30)]
    z, _ = AratiMission.range_to(_ranger(boxes), 'gate')
    z_small, _ = AratiMission.range_to(
        _ranger([('gate', 320.0, 0, 20.0, 10, 0.99)]), 'gate')
    assert z < z_small          # the bigger box is the nearer, chosen, range


def test_an_unknown_class_has_no_range():
    assert AratiMission.range_to(_ranger([]), 'not_a_real_prop_xyz') is None


def test_a_class_with_no_box_has_no_range():
    from arati_vision.target_geometry import width_for
    if not width_for('gate') > 0.0:
        pytest.skip('no gate width in the table')
    assert AratiMission.range_to(_ranger([]), 'gate') is None


# --------------------------------------------------------------------------- #
#  fix_from_prop(): one prop pins the hull
# --------------------------------------------------------------------------- #
def _course(**placed):
    props = {}
    for name, xy in placed.items():
        props[name] = Prop(name, x_m=xy[0], y_m=xy[1], detect_class=name,
                           measured=True)
    return Course('t', props)


def _prop_fixer(course, *, offset=0.0, bearing=0.0, rng=(3.0, 0.09)):
    m = MagicMock()
    m._course = course
    m._heading_offset = offset
    m.camera = 'forward'
    m.log = MagicMock()
    m.bearing_to.return_value = bearing
    m.range_to.return_value = rng
    m._publish_fix = MagicMock()
    m._cam_k = {'forward': (500.0, 500.0, 320.0, 240.0)}
    m._img_size = {'forward': (640.0, 480.0)}
    return m


def test_one_prop_at_a_known_bearing_and_range_places_the_hull():
    """The DVL we do not have. `fix_position()` needs TWO props 12 degrees
    apart; one prop of known width at a surveyed position pins the hull on its
    own, which is visible far more often."""
    m = _prop_fixer(_course(gate=(10.0, 0.0)), bearing=0.0, rng=(4.0, 0.16))
    got = AratiMission.fix_from_prop(m, 'gate')
    assert got.ok
    # Due north of us at 4 m, so we are 4 m back along that bearing.
    assert got.x_m == pytest.approx(6.0, abs=1e-6)
    assert got.y_m == pytest.approx(0.0, abs=1e-6)


def test_the_bearing_geometry_is_right_at_ninety_degrees():
    m = _prop_fixer(_course(gate=(5.0, 5.0)), bearing=90.0, rng=(2.0, 0.04))
    got = AratiMission.fix_from_prop(m, 'gate')
    assert got.ok
    assert got.x_m == pytest.approx(5.0, abs=1e-6)
    assert got.y_m == pytest.approx(3.0, abs=1e-6)


def test_the_range_sigma_is_carried_to_the_filter():
    m = _prop_fixer(_course(gate=(10.0, 0.0)), rng=(4.0, 0.16))
    AratiMission.fix_from_prop(m, 'gate')
    _args, kwargs = m._publish_fix.call_args
    assert kwargs['sigma'] == pytest.approx(0.16)


def test_an_unanchored_heading_is_refused():
    m = _prop_fixer(_course(gate=(10.0, 0.0)))
    m._heading_offset = None
    got = AratiMission.fix_from_prop(m, 'gate')
    assert not got.ok and 'anchor_on' in got.reason
    assert not m._publish_fix.called


def test_a_prop_with_no_surveyed_position_is_refused():
    course = Course('t', {'gate': Prop('gate', detect_class='gate')})
    got = AratiMission.fix_from_prop(_prop_fixer(course), 'gate')
    assert not got.ok and 'position' in got.reason


def test_a_prop_that_is_not_visible_is_refused():
    m = _prop_fixer(_course(gate=(10.0, 0.0)))
    m.bearing_to.return_value = None
    got = AratiMission.fix_from_prop(m, 'gate')
    assert not got.ok and 'visible' in got.reason
    assert not m._publish_fix.called


def test_a_prop_with_no_width_has_no_range_and_is_refused():
    m = _prop_fixer(_course(gate=(10.0, 0.0)))
    m.range_to.return_value = None
    got = AratiMission.fix_from_prop(m, 'gate')
    assert not got.ok and 'range' in got.reason


def test_no_course_is_refused_by_name():
    got = AratiMission.fix_from_prop(_prop_fixer(None), 'gate')
    assert not got.ok and 'use_course' in got.reason


def test_a_prop_not_in_the_course_is_refused():
    got = AratiMission.fix_from_prop(_prop_fixer(_course(gate=(1.0, 1.0))),
                                      'slalom')
    assert not got.ok and 'slalom' in got.reason


# --------------------------------------------------------------------------- #
#  place_prop(): the inverse -- trust the hull, place the prop                 #
# --------------------------------------------------------------------------- #
class _Cov:
    """An Odometry whose pose covariance says 0.2 m and 1 deg."""
    def __init__(self):
        c = [0.0] * 36
        c[0] = c[7] = 0.04
        c[35] = math.radians(1.0) ** 2
        self.pose = type('P', (), {'covariance': c})()


def _placer(course, *, hull=(2.0, 0.0), bearing=0.0, rng=(4.0, 0.1)):
    m = _prop_fixer(course, bearing=bearing, rng=rng)
    m._odom = _Cov()
    m.pose.return_value = (hull[0], hull[1], -0.5, 0.0)
    frames = iter(range(1000))
    m.__dict__['_det_capture'] = {}

    def _bearing(*a, **k):
        m.__dict__['_det_capture']['forward'] = (next(frames), 0)
        return bearing
    m.bearing_to.side_effect = _bearing
    return m


def _unmeasured(name, xy=None):
    return Course('t', {name: Prop(name, x_m=None if xy is None else xy[0],
                                   y_m=None if xy is None else xy[1],
                                   detect_class=name, measured=False)})


def test_an_unset_prop_is_PLACED_from_sightings():
    course = _unmeasured('bucket')
    m = _placer(course, hull=(2.0, 0.0), bearing=0.0, rng=(4.0, 0.1))
    got = AratiMission.place_prop(m, 'bucket', samples=4, timeout=2.0)
    assert got.ok, got.reason
    assert (got.x_m, got.y_m) == (pytest.approx(6.0), pytest.approx(0.0))
    # The run now dead-reckons to it.
    assert course.position_of('bucket') == (pytest.approx(6.0), pytest.approx(0.0))
    # And the hull's 0.2 m is in the answer once, not divided by four.
    assert got.sigma_m >= 0.2


def test_a_nominal_one_metre_off_is_moved_and_the_move_is_reported():
    course = _unmeasured('bucket', xy=(7.0, 0.0))
    m = _placer(course)
    got = AratiMission.place_prop(m, 'bucket', samples=4, timeout=2.0)
    assert got.ok and got.prior_offset_m == pytest.approx(1.0)
    assert course.position_of('bucket')[0] == pytest.approx(6.0)


def test_a_SURVEYED_prop_is_checked_and_never_overwritten():
    """A drifted pose must not rewrite the one thing that can correct it."""
    course = _course(bucket=(7.0, 0.0))
    m = _placer(course)
    got = AratiMission.place_prop(m, 'bucket', samples=4, timeout=2.0)
    assert got.ok and got.prior_disagrees
    assert course.position_of('bucket') == (7.0, 0.0)
    assert any('SURVEYED' in str(c) for c in m.log.warning.call_args_list)


def test_place_prop_refuses_an_unanchored_heading():
    m = _placer(_unmeasured('bucket'))
    m._heading_offset = None
    got = AratiMission.place_prop(m, 'bucket', samples=4, timeout=0.5)
    assert not got.ok and 'anchor' in got.reason


def test_one_frame_seen_many_times_counts_once(monkeypatch):
    """The same detection read on several loop passes is ONE sighting; counting
    it again would shrink the noise term with data that does not exist."""
    import arati_planner.dsl_position as dp
    monkeypatch.setattr(dp.rclpy, 'spin_once', lambda *a, **k: None)
    m = _placer(_unmeasured('bucket'))
    m.__dict__['_det_capture'] = {'forward': (1, 0)}
    m.bearing_to.side_effect = None
    m.bearing_to.return_value = 0.0
    got = AratiMission.place_prop(m, 'bucket', samples=4, timeout=0.3)
    assert not got.ok and '1 usable' in got.reason


def test_commit_writes_the_deck_course(tmp_path, monkeypatch):
    monkeypatch.setenv('ARATI_COURSE_DIR', str(tmp_path))
    from arati_localization import course_map
    pkg = tmp_path / 'pkg'
    pkg.mkdir()
    (pkg / 't.yaml').write_text('props:\n  bucket:\n    detect_class: bucket\n')
    monkeypatch.setattr(course_map, '_PKG_COURSES', pkg)
    m = _placer(_unmeasured('bucket'))
    got = AratiMission.place_prop(m, 'bucket', samples=4, timeout=2.0, commit=True)
    assert got.ok
    back = course_map.load_course('t').prop('bucket')
    assert back.x_m == pytest.approx(6.0)
    # A placement is not a tape survey: written unmeasured, with its sigma, so
    # one drifted pose cannot freeze itself into the course for good.
    assert not back.measured and 'sigma' in back.note
    # ...and the next run, from a better pose, refines it.
    nxt = _placer(course_map.load_course('t'), hull=(3.0, 0.0))
    again = AratiMission.place_prop(nxt, 'bucket', samples=4, timeout=2.0, commit=True)
    assert again.ok
    assert course_map.load_course('t').prop('bucket').x_m == pytest.approx(7.0)
