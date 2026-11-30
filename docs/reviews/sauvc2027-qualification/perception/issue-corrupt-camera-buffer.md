# [Perception audit][P2] Driver-marked corrupt V4L2 frames can become fresh perception evidence

## Reproduced defect

The V4L2 capture path does not check `V4L2_BUF_FLAG_ERROR`. A successful `VIDIOC_DQBUF` and a successful JPEG/YUYV decoder therefore suffice to mark a buffer fresh, even when the driver explicitly reports damaged data.

The [kernel buffer contract](https://www.kernel.org/doc/html/latest/userspace-api/media/v4l/buffer.html) documents flag `0x00000040`: dequeue may succeed while data may be corrupt; streaming can continue and the buffer can be reused. Recoverable transport does not mean the damaged pixels should become a navigation observation.

Source: [v4l2_mailbox.py at the audited PR532 base](https://github.com/fh1m/mongla_ws/blob/c01a27c9e1266a9216501e36adf1de88f72cd24a/src/mongla_vision/mongla_vision/cameras/v4l2_mailbox.py), `_pump_loop` and `read`. The capture-provenance extension preserves flags from DQBUF before QBUF; this follow-up makes the consumer act on the error flag.

## Reproduction and correction

Two production-method regression cases in `test_capture_provenance.py` fail before the guard:

1. A buffer flagged ERROR has a decoder that would return valid-shaped pixels. It must not be decoded or marked fresh; repeated reads must not count one failure repeatedly; the next good sequence must recover.
2. Thirty consecutive flagged buffers must trip the existing unusable-frame health gate.

Prepared correction: `cb2c4af2c714873acc941b3fc2bc800b30aad7ad`. Reject before decode, consume the failed sequence once, count it toward the existing unusable-frame health gate, and recover normally on the next valid frame. The combined capture-role, metadata, mailbox and YUYV suite passes 56 source tests after the change.

This demonstrates software admission behavior. No actual damaged camera buffer was induced on the vehicle, and no physical error rate or performance gain is claimed.

The issue search for `V4L2_BUF_FLAG_ERROR` returned no match. This is distinct from row-stride interpretation, timestamp-source semantics (#34), and stereo pairing (#515).
