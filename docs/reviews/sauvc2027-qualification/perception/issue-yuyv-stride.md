# [Perception audit][P2] Raw YUYV decoding treats driver row padding as image pixels

## Reproduced defect

At the PR532 audit base `c01a27c9e1266a9216501e36adf1de88f72cd24a`, `V4L2MailboxCamera._negotiate()` reads the granted dimensions and format but drops `bytesperline`. `_decode_yuyv()` then reshapes the first `width * height * 2` bytes as a tightly packed image. A valid driver buffer with padded rows therefore places padding into the next decoded row and omits real image pixels. This can corrupt both geometry and color without a decode error.

Source: [v4l2_mailbox.py at the audited base](https://github.com/fh1m/mongla_ws/blob/c01a27c9e1266a9216501e36adf1de88f72cd24a/src/mongla_vision/mongla_vision/cameras/v4l2_mailbox.py), `_negotiate` and `_decode_yuyv`.

The [kernel pixel-format contract](https://www.kernel.org/doc/html/latest/userspace-api/media/v4l/pixfmt-v4l2.html) defines `bytesperline` as the distance between adjacent rows. Row padding is not image data.

## Reproduction and correction

`src/mongla_vision/test/test_yuyv_row_stride.py` exercises the production negotiation and decoder with a 4×2 YUYV image, nonzero row padding, and sentinel chroma bytes in that padding. It also covers packed rows, zero driver stride, truncated last-row pixels, and an invalid stride shorter than one row. At the base, 3 tests fail and 2 pass. After using the granted stride, all 5 pass; the combined mailbox/stride slice passes 30 tests.

Prepared correction: `cd520571523e0c4aca9db1de67377d6b578ecd6a`. Store the granted stride; tolerate zero as packed only for compatibility; reject a positive undersized stride; decode a strided view that excludes padding. Do not require unnecessary padding after the final row.

These are source-level regressions with a fake ioctl boundary and real OpenCV conversion. They do not establish that any installed vehicle camera currently emits padded YUYV or verify a physical frame rate.

## Acceptance

- Padded and packed encodings of the same pixels decode identically.
- Truncated pixel data and an impossible stride are refused.
- Existing MJPEG and newest-frame mailbox behavior remain intact.
- Run the actual ROS CI and record installed-device mode/stride separately.

The issue search returned no existing stride finding; this is separate from timestamp-source issue #34 and three-camera architecture issue #515.
