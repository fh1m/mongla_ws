"""Abstract Camera — every image source implements this.

Contract
--------
read() -> (frame: np.ndarray BGR | None, meta: FrameMeta)
    `frame` is the latest available BGR frame as a HxWx3 uint8 ndarray, or
    None when no fresh sample is ready (camera not yet warmed up, ROS topic
    not published yet, dropped frame, etc). Callers MUST tolerate None on
    every call — never crash, never block waiting for a frame inside a ROS
    timer.

    `meta` is always returned (never None) and carries the wall-clock
    capture time and a frame counter. Even when the frame itself is None
    the meta is useful for "how long since I last saw a frame" diagnostics.

is_healthy() -> bool
    True when the source is currently producing usable frames. Used for
    the startup banner, the diag log line and the reopen watchdog
    (`reopen.py`), which reopens the SAME source -- one source per launch
    is the design. A reopen that returns another source kind is refused by
    camera_node, not used.

info() -> dict
    Snapshot of the source's view of the world: width, height, fps,
    frame_id, source_kind. Used by camera_node to populate
    sensor_msgs/CameraInfo.

close()
    Release any underlying resources (cv2 capture, threads, subscriptions).
    Safe to call multiple times.
"""

from __future__ import annotations

import time
from dataclasses import dataclass, field
from typing import Optional, Tuple

import numpy as np


@dataclass
class FrameMeta:
    """Per-read metadata. Filled in by the source on every read() call.

    `stamp_monotonic` is `time.monotonic()` for when the frame was taken; used
    for FPS and staleness checks. `stamp_wall` is the same instant on the wall
    clock and is what we put on the ROS Image header. How close "taken" is to
    the shutter depends on the source: the V4L2 mailbox (the vehicle's) uses
    the kernel's buffer timestamp; the OpenCV `webcam` source has none and
    stamps when `read()` returns, after the decode (a development source,
    in no launch file).
    """
    frame_index:     int   = 0
    stamp_monotonic: float = field(default_factory=time.monotonic)
    stamp_wall:      float = field(default_factory=time.time)
    width:           int   = 0
    height:          int   = 0
    fresh:           bool  = False     # True iff a NEW frame was returned this call
    # When the SOURCE published this frame internally (v4l2 mailbox only; 0.0
    # elsewhere). Diagnostic. It is what separates "the source was late" from
    # "the consumer was busy" -- indistinguishable in `stamp_monotonic` alone,
    # and telling them apart is the difference between adding buffers and
    # moving work off a thread.
    stamp_store:     float = 0.0
    # The frame exactly as the camera compressed it (MJPG through the v4l2
    # mailbox; empty elsewhere). The operator's video is these bytes, so a
    # browser decodes what the sensor sent and Kutum never encodes a frame.
    jpeg:            bytes = b''
    # Driver evidence, not a stereo-pair or trigger identity. The driver's
    # sequence may skip between reads and resets when a stream is reopened;
    # frame_index above is only this consumer's counter. Unknown sources
    # leave these unset rather than turning receipt time into exposure time.
    driver_sequence: Optional[int] = None
    source_epoch:    str = ''
    driver_flags:    Optional[int] = None
    timestamp_clock: str = 'unknown'
    timestamp_event: str = 'unknown'  # driver-reported SOE / EOF, not scope-verified


class Camera:
    name:        str = 'base'
    source_kind: str = 'abstract'      # 'webcam' / 'v4l2' / 'ros_topic' / 'video_file'

    def read(self) -> Tuple[Optional[np.ndarray], FrameMeta]:
        raise NotImplementedError

    def wait_new(self, timeout: float) -> None:
        """Block until a frame newer than the last `read()` may exist.

        The base answer is a plain sleep; a source that knows when a frame
        lands (the V4L2 mailbox) overrides it with a real wakeup.
        """
        time.sleep(min(timeout, 0.001))

    def is_healthy(self) -> bool:
        return False

    def info(self) -> dict:
        return {
            'name':        self.name,
            'source_kind': self.source_kind,
            'width':       0,
            'height':      0,
            'fps':         0.0,
            'frame_id':    self.name,
        }

    def close(self) -> None:
        pass

    def __repr__(self) -> str:
        return f'<{self.__class__.__name__} name={self.name} kind={self.source_kind}>'
