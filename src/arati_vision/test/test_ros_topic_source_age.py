"""A topic camera must not turn an unusable source stamp into new evidence."""
from types import SimpleNamespace

import numpy as np
import pytest

from arati_vision.cameras import ros_topic as R


def _message(stamp=999.75, value=1):
    sec = int(stamp)
    return SimpleNamespace(
        header=SimpleNamespace(stamp=SimpleNamespace(
            sec=sec, nanosec=round((stamp - sec) * 1e9))),
        height=2, width=2, encoding='bgr8', step=6,
        data=bytes([value] * 12))


@pytest.fixture
def camera(monkeypatch):
    clock = SimpleNamespace(wall=1000.0, mono=100.0)
    monkeypatch.setattr(R, 'time', SimpleNamespace(
        time=lambda: clock.wall, monotonic=lambda: clock.mono))
    node = SimpleNamespace(create_subscription=lambda *a, **k: object())
    return R.RosTopicCamera(node=node, topic='/camera'), clock


@pytest.mark.parametrize('stamp', [998.0, 997.0, 1.0, 1000.01, 0.0])
def test_unusable_stamp_cannot_become_arrival_stamped_evidence(camera, stamp):
    cam, _ = camera
    cam._on_image(_message(stamp))
    frame, meta = cam.read()
    assert frame is None and not meta.fresh
    assert not cam.is_healthy()


def test_missing_header_does_not_start_a_camera_stream(camera):
    cam, _ = camera
    msg = _message()
    del msg.header
    cam._on_image(msg)
    assert cam.read()[0] is None


def test_refused_frame_cannot_replace_a_valid_waiting_frame(camera):
    cam, clock = camera
    cam._on_image(_message(value=7))
    clock.mono, clock.wall = 100.1, 1000.1
    cam._on_image(_message(990.0, value=9))
    frame, meta = cam.read()
    assert np.all(frame == 7)
    assert meta.stamp_wall == 999.75
    assert meta.stamp_monotonic == pytest.approx(99.75)


def test_out_of_order_arrival_cannot_evict_the_newest_waiting_capture(camera):
    cam, _ = camera
    cam._on_image(_message(999.75, value=7))
    cam._on_image(_message(999.5, value=9))
    frame, meta = cam.read()
    assert np.all(frame == 7)
    assert meta.stamp_wall == 999.75


def test_valid_capture_keeps_its_age_and_is_consumed_once(camera):
    cam, clock = camera
    cam._on_image(_message())
    clock.mono, clock.wall = 100.5, 1000.5
    frame, meta = cam.read()
    assert frame is not None and meta.fresh
    assert meta.stamp_wall == 999.75
    assert clock.mono - meta.stamp_monotonic == pytest.approx(0.75)
    assert cam.read()[0] is None


def test_duplicate_capture_is_not_a_new_frame_after_clock_adjustment(camera):
    cam, clock = camera
    cam._on_image(_message(value=7))
    assert cam.read()[0] is not None
    # A wall-clock correction changes the wall/monotonic mapping, not which
    # image was exposed. A duplicate must still be refused by source stamp.
    clock.mono, clock.wall = 100.2, 1000.1
    cam._on_image(_message(value=9))
    assert cam.read()[0] is None


def test_a_later_valid_capture_recovers_after_refused_input(camera):
    cam, _ = camera
    cam._on_image(_message(1009.0))
    cam._on_image(_message(value=7))
    frame, meta = cam.read()
    assert np.all(frame == 7) and meta.fresh
    assert cam.is_healthy()


def _jpeg(stamp=999.75, shade=120, broken=False):
    import cv2
    msg = _message(stamp)
    data = cv2.imencode('.jpg', np.full((360, 640, 3), shade, np.uint8))[1].tobytes()
    msg.data = b'not a picture' if broken else data
    return msg


@pytest.mark.parametrize('mono', [False, True])
def test_a_jpeg_topic_serves_what_the_usb_camera_would(camera, mono):
    """In a camera's place: decoded when read, newest only, the bytes passed on."""
    cam, _ = camera
    cam._mono = mono
    cam._on_jpeg(_jpeg(999.70, shade=30))
    newest = _jpeg(999.75, shade=120)
    cam._on_jpeg(newest)
    frame, meta = cam.read()
    assert frame.shape == ((360, 640) if mono else (360, 640, 3))
    assert abs(int(frame.mean()) - 120) <= 2
    assert meta.fresh and meta.jpeg == newest.data and (meta.width, meta.height) == (640, 360)
    assert cam.read()[0] is None


def test_a_broken_jpeg_is_skipped_and_the_next_one_served(camera):
    cam, _ = camera
    cam._on_jpeg(_jpeg(999.70, broken=True))
    frame, meta = cam.read()
    assert frame is None and not meta.fresh
    cam._on_jpeg(_jpeg(999.75))
    assert cam.read()[1].fresh


def test_a_topic_device_path_takes_the_cameras_place(monkeypatch):
    """`topic:/name` keeps the profile's size, rate, frame and one-channel decode."""
    from arati_vision import camera_node as N
    said = {'device_path': 'topic:/sim/downward', 'profile': 'pi_downward', 'name': 'downward',
            'fps': 0, 'mono': True}
    quiet = SimpleNamespace(warning=lambda *_: None, info=lambda *_: None, error=lambda *_: None)
    node = SimpleNamespace(get_parameter=lambda k: SimpleNamespace(value=said[k]),
                           get_logger=lambda: quiet, _asked_controls=lambda c: {})
    monkeypatch.setattr(N, 'make_camera', lambda source, **kw: (source, kw))
    source, kw = N.CameraNode._build_camera(node)
    profile = N.get_profile('pi_downward')
    assert (source, kw['topic'], kw['compressed'], kw['mono']) == ('ros_topic', '/sim/downward', True, True)
    assert (kw['expected_width'], kw['expected_height'], kw['expected_fps'], kw['frame_id']) == (
        profile['width'], profile['height'], profile['fps'], profile['frame_id'])
