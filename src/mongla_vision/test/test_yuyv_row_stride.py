"""Raw camera rows keep the driver's padding out of the decoded image."""
import cv2
import numpy as np
import pytest

from mongla_vision.cameras import v4l2_mailbox as m


def camera(monkeypatch, *, stride=12):
    cam = m.V4L2MailboxCamera.__new__(m.V4L2MailboxCamera)
    cam._fd = 99

    def ioctl(_fd, request, value):
        if request == m.VIDIOC_G_FMT:
            value.fmt.pix.width = 4
            value.fmt.pix.height = 2
            value.fmt.pix.pixelformat = m._fourcc('YUYV')
            value.fmt.pix.bytesperline = stride

    monkeypatch.setattr(m.fcntl, 'ioctl', ioctl)
    cam._negotiate(4, 2, 120, 'YUYV')
    return cam


def rows():
    # Neutral chroma, two different grey rows. Padding is deliberately vivid:
    # reading it as pixels changes both geometry and colour in the second row.
    return np.array([[32, 128, 32, 128, 32, 128, 32, 128],
                     [180, 128, 180, 128, 180, 128, 180, 128]], dtype=np.uint8)


def test_granted_yuyv_stride_is_obeyed(monkeypatch):
    cam = camera(monkeypatch)
    actual = rows()
    payload = actual[0].tobytes() + bytes([255, 0, 255, 0]) + actual[1].tobytes()
    expected = cv2.cvtColor(actual.reshape(2, 4, 2), cv2.COLOR_YUV2BGR_YUYV)
    np.testing.assert_array_equal(cam._decode_yuyv(payload), expected)


@pytest.mark.parametrize('stride', [0, 8])
def test_unpadded_yuyv_is_unchanged(monkeypatch, stride):
    cam = camera(monkeypatch, stride=stride)
    actual = rows()
    expected = cv2.cvtColor(actual.reshape(2, 4, 2), cv2.COLOR_YUV2BGR_YUYV)
    np.testing.assert_array_equal(cam._decode_yuyv(actual.tobytes()), expected)


def test_short_padded_payload_is_refused(monkeypatch):
    cam = camera(monkeypatch)
    # Enough for width * height * 2, but not enough for the last padded row.
    assert cam._decode_yuyv(rows().tobytes()) is None


def test_stride_smaller_than_the_pixel_row_is_refused(monkeypatch):
    with pytest.raises(ValueError, match='stride'):
        camera(monkeypatch, stride=6)
