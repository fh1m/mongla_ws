"""Preserve driver identity without inventing a physical trigger identity."""
import threading
import time
import json

import numpy as np

from mongla_vision.cameras import v4l2_mailbox as M
from mongla_vision.cameras.camera import FrameMeta
from mongla_vision.capture_metadata import capture_record


def _camera(epoch='open-a'):
    cam = object.__new__(M.V4L2MailboxCamera)
    cam._source_epoch = epoch
    cam._idx, cam._served = 0, -1
    cam._decode_fail = 0
    cam._w, cam._h, cam._fourcc = 4, 2, 'MJPG'
    cam._stop = threading.Event()
    cam._decoder = lambda _: np.zeros((2, 4, 3), np.uint8)
    return cam


def _deliver(cam, seq, flags):
    now = time.monotonic()
    cam._slot = (b'jpeg', now - .010, seq, now - .005, flags)
    return cam.read()[1]


def test_source_sequence_survives_consumer_skips():
    cam = _camera()
    flags = M.V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC | M.V4L2_BUF_FLAG_TSTAMP_SRC_SOE
    first = _deliver(cam, 7, flags)
    second = _deliver(cam, 100, flags)
    assert (first.frame_index, second.frame_index) == (0, 1)
    assert (first.driver_sequence, second.driver_sequence) == (7, 100)
    assert first.source_epoch == second.source_epoch == 'open-a'


def test_each_frame_carries_its_own_flags_not_the_first_frames_flags():
    cam = _camera()
    soe = _deliver(cam, 1, M.V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC
                   | M.V4L2_BUF_FLAG_TSTAMP_SRC_SOE)
    eof = _deliver(cam, 2, M.V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC)
    unknown = _deliver(cam, 3, 0x00020000)
    assert (soe.timestamp_event, eof.timestamp_event, unknown.timestamp_event) == (
        'soe', 'eof', 'unknown')
    assert (soe.timestamp_clock, unknown.timestamp_clock) == ('monotonic', 'unknown')
    assert unknown.driver_flags == 0x00020000


def test_repeated_read_keeps_identity_but_is_not_a_new_observation():
    cam = _camera()
    first = _deliver(cam, 7, M.V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC)
    frame, again = cam.read()
    assert frame is None and not again.fresh
    assert (again.driver_sequence, again.source_epoch) == (7, first.source_epoch)
    assert again.stamp_monotonic == first.stamp_monotonic


def test_pump_preserves_dequeue_flags_before_returning_the_buffer(monkeypatch):
    cam = _camera()
    cam._fd, cam._log = 10, None
    cam._maps = [b'jpeg']
    cam._stamp_source = cam._clock_monotonic = cam._last_seq = None
    cam._captured = cam._consec_fail = cam._dropped_by_driver = cam._skipped = 0
    cam._store_age_sum = cam._store_age_max = 0.0
    cam._new = threading.Event()
    flags = M.V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC | M.V4L2_BUF_FLAG_TSTAMP_SRC_SOE

    def ioctl(_fd, request, buf):
        if request == M.VIDIOC_DQBUF:
            buf.sequence, buf.bytesused, buf.flags = 7, 4, flags
            buf.timestamp.tv_sec = int(time.monotonic())
        else:
            assert request == M.VIDIOC_QBUF
            buf.flags = 0  # the kernel owns what QBUF returns in this struct
            cam._stop.set()

    monkeypatch.setattr(M.fcntl, 'ioctl', ioctl)
    monkeypatch.setattr(M.select, 'select', lambda *a: ([], [], []))
    cam._pump_loop()
    cam._stop.clear()
    meta = cam.read()[1]
    assert meta.driver_flags == flags
    assert meta.timestamp_clock == 'monotonic' and meta.timestamp_event == 'soe'


def test_two_real_opens_get_different_epochs(monkeypatch):
    """Run the constructor; replace only the hardware boundary and pump."""
    monkeypatch.setattr(M.os, 'open', lambda *a: 10)
    monkeypatch.setattr(M.os, 'close', lambda *a: None)
    monkeypatch.setattr(M.V4L2MailboxCamera, '_negotiate',
                        lambda c, w, h, fps, cc: c.__dict__.update(
                            _w=w, _h=h, _fps=fps, _fourcc=cc))
    monkeypatch.setattr(M.V4L2MailboxCamera, '_default_control', lambda *a: None)
    monkeypatch.setattr(M.V4L2MailboxCamera, 'set_controls', lambda *a: {})
    monkeypatch.setattr(M.V4L2MailboxCamera, '_map_buffers', lambda c: None)
    monkeypatch.setattr(M.V4L2MailboxCamera, '_streamon', lambda c: None)
    monkeypatch.setattr(M.V4L2MailboxCamera, '_pump_loop', lambda c: None)
    first, reopened = M.V4L2MailboxCamera(), M.V4L2MailboxCamera()
    first._pump.join()
    reopened._pump.join()
    assert first._source_epoch and reopened._source_epoch
    assert first._source_epoch != reopened._source_epoch


def test_record_keeps_unknown_trigger_and_exposure_evidence_unknown():
    cam = _camera()
    meta = _deliver(cam, 7, M.V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC
                    | M.V4L2_BUF_FLAG_TSTAMP_SRC_SOE)
    record = capture_record(meta, {'source_kind': 'v4l2_mailbox',
                                   'device': '/dev/left', 'fps': 120.0},
                            role='forward', frame_id='forward_optical', stamp_ros_ns=123)
    assert record['driver_sequence'] == 7
    assert record['stamp_ros_ns'] == 123
    assert record['timestamp_event'] == 'soe'
    assert record['trigger_sequence'] is None
    assert record['physical_exposure_verified'] is False
    assert json.loads(json.dumps(record, allow_nan=False)) == record


def test_receipt_only_source_does_not_acquire_driver_evidence():
    record = capture_record(FrameMeta(), {'source_kind': 'webcam', 'fps': float('nan')},
                            role='downward', frame_id='downward', stamp_ros_ns=123)
    assert record['driver_sequence'] is None and record['source_epoch'] is None
    assert record['timestamp_clock'] == record['timestamp_event'] == 'unknown'
    assert record['source_store_monotonic_s'] is None
    assert record['negotiated_mode']['fps'] is None
    json.dumps(record, allow_nan=False)


def test_driver_marked_corrupt_buffer_is_refused_even_if_it_would_decode():
    cam = _camera()
    cam._decode_fail = 0
    decoded = []
    cam._decoder = lambda data: decoded.append(data) or np.zeros((2, 4, 3), np.uint8)
    flags = M.V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC | 0x00000040  # V4L2_BUF_FLAG_ERROR
    meta = _deliver(cam, 7, flags)
    assert not meta.fresh
    assert not decoded
    assert cam._decode_fail == 1
    assert cam.read()[0] is None  # polling one failed buffer is not 30 failures
    assert cam._decode_fail == 1
    valid = _deliver(cam, 8, M.V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC)
    assert valid.fresh and len(decoded) == 1 and cam._decode_fail == 0


def test_persistent_driver_corruption_trips_existing_unusable_frame_health_gate():
    cam = _camera()
    cam._decode_fail = cam._consec_fail = 0
    cam._clock_monotonic, cam._last_ok = True, time.monotonic()
    flags = M.V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC | 0x00000040
    for seq in range(30):
        _deliver(cam, seq, flags)
    assert not cam.is_healthy()
