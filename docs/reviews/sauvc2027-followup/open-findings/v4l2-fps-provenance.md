# Failed V4L2 rate negotiation is reported as the requested negotiated FPS

## Reproduced behavior

`V4L2MailboxCamera._negotiate()` can report the requested FPS as the camera's negotiated FPS when setting the frame period fails or returns an unusable fraction. The value flows through `info()['fps']` into capture metadata `negotiated_mode.fps`, so an unverified 120 fps request can look like driver readback in the qualification record.

Executing the actual negotiation method with only `fcntl.ioctl` substituted produced:

| Driver result for a 120 fps request | Reported FPS |
| --- | ---: |
| `VIDIOC_S_PARM` raises `OSError` | 120.0 |
| `VIDIOC_S_PARM` returns `timeperframe=0/0` | 120.0 |
| `VIDIOC_S_PARM` returns valid `timeperframe=1/60` | 60.0 |

The last row is a valid-control case. This fixture proves a software provenance problem, not the actual frame rate or negotiation support of any installed camera.

## Cause

The request struct is initialized to `1 / requested_fps`. On `S_PARM` failure, the exception is ignored and that same struct is treated as an answer. When the returned numerator or denominator is zero, the code substitutes request values again. There is no independent `G_PARM` readback for either case.

- [Negotiation implementation at audited base](https://github.com/fh1m/mongla_ws/blob/dbc61f00834e5c7dd194dc7eceac61355689df18/src/mongla_vision/mongla_vision/cameras/v4l2_mailbox.py#L442-L452).
- [The capture record labels `info()['fps']` as negotiated mode](https://github.com/fh1m/mongla_ws/blob/dbc61f00834e5c7dd194dc7eceac61355689df18/src/mongla_vision/mongla_vision/capture_metadata.py).
- [Linux V4L2 streaming-parameter contract](https://docs.kernel.org/userspace-api/media/v4l/vidioc-g-parm.html): setting and getting frame intervals are separate operations; a successful setting returns the actual supported period. Drivers may also skip or repeat frames to meet an interval, so even valid driver readback is not proof of unique delivered exposure rate.

## Minimal reproduction

Run with the repository's vision package and its NumPy/OpenCV dependencies available:

```python
from mongla_vision.cameras import v4l2_mailbox as V

camera = object.__new__(V.V4L2MailboxCamera)
camera._fd = 99

def ioctl(fd, request, record):
    if request == V.VIDIOC_G_FMT:
        record.fmt.pix.width = 640
        record.fmt.pix.height = 480
        record.fmt.pix.pixelformat = V._fourcc('MJPG')
    elif request == V.VIDIOC_S_PARM:
        raise OSError('fixture: no timeperframe support')

original = V.fcntl.ioctl
try:
    V.fcntl.ioctl = ioctl
    camera._negotiate(640, 480, 120, 'MJPG')
    print(camera._fps)  # 120.0 despite no successful FPS negotiation
finally:
    V.fcntl.ioctl = original
```

## Acceptance

- Distinguish requested mode, valid driver-reported mode, and measured delivery rate.
- Read back the driver interval where supported; never reinterpret an untouched request or zero fraction as proof of negotiation.
- When no valid interval can be read, preserve unknown FPS in `info()` and JSON capture diagnostics, with a concise diagnostic reason.
- Cover failed `S_PARM`, unusable returned fractions, successful readback at a different rate, and unsupported `G_PARM`.
- Audit the existing formatting and health consumers so an unknown FPS stays unknown instead of becoming a formatting exception or implicit default.
- Keep #522 full-workload measurement and #515 physical trigger/exposure qualification open. A repaired metadata value does not establish sustained capture rate, source age, stereo pairing, or physical exposure timing.
