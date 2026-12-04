"""The negotiated rate is the driver's readback or unknown, never the request (#555)."""
import math

import pytest

from mongla_vision.cameras import v4l2_mailbox as V


def _negotiated(s_parm, g_parm):
    camera = object.__new__(V.V4L2MailboxCamera)
    camera._fd = 99

    def ioctl(_fd, request, record):
        if request == V.VIDIOC_G_FMT:
            record.fmt.pix.width, record.fmt.pix.height = 640, 480
            record.fmt.pix.pixelformat = V._fourcc('MJPG')
        elif request == V.VIDIOC_S_PARM:
            if s_parm is OSError:
                raise OSError('fixture: no timeperframe support')
            record.parm.capture.timeperframe_num, record.parm.capture.timeperframe_den = s_parm
        elif request == V.VIDIOC_G_PARM:
            if g_parm is OSError:
                raise OSError('fixture: no G_PARM')
            record.parm.capture.timeperframe_num, record.parm.capture.timeperframe_den = g_parm

    original = V.fcntl.ioctl
    V.fcntl.ioctl = ioctl
    try:
        camera._negotiate(640, 480, 120, 'MJPG')
    finally:
        V.fcntl.ioctl = original
    return camera._fps


@pytest.mark.parametrize('s_parm,g_parm', [
    (OSError, OSError), (OSError, (0, 0)), ((0, 0), (0, 0)), ((1, 120), OSError),
    ((1, 120), (0, 30)), ((1, 120), (1, 0))])
def test_no_usable_readback_is_an_unknown_rate_not_the_request(s_parm, g_parm):
    assert math.isnan(_negotiated(s_parm, g_parm))


@pytest.mark.parametrize('s_parm,g_parm,want', [
    ((1, 60), (1, 60), 60.0),            # the driver granted less than asked
    (OSError, (1, 30), 30.0),            # S_PARM refused; the running period stands
    ((1, 120), (1001, 30000), 30000 / 1001)])
def test_the_readback_is_what_is_reported(s_parm, g_parm, want):
    assert _negotiated(s_parm, g_parm) == pytest.approx(want)


def test_the_capture_record_carries_an_unknown_rate_as_null():
    from mongla_vision.capture_metadata import _finite
    assert _finite(float('nan')) is None
