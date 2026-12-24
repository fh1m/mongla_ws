"""RosTopicCamera — subscribes to a sensor_msgs/Image topic.

Used for an already-publishing source whose header is on the host wall clock.
Historical bag stamps need an explicit replay clock/mapping before this source;
their age cannot establish that they belong to another clock. We hold the latest
capture in a tiny single-slot buffer; reads are
non-blocking and just hand back whatever the subscriber thread last
received. `fresh=True` only when read() consumes a frame that was newer
than the previous read (so the detector can decide whether to re-infer).

Construction needs an rclpy.Node so we can attach the subscription —
the factory passes one in. If you build this outside a node (e.g. in a
test), pass node=None and the source raises on construction with a
helpful message.

A topic can also stand in for a USB camera (`compressed`, asked for with a
`topic:/name` device path): it carries the JPEGs that camera would have sent.
They are decoded in `read()`, newest only and in the caller's thread, and
passed on as `meta.jpeg`, exactly as the V4L2 mailbox does, so everything
after the camera runs as on the vehicle. The simulator is that publisher.
"""

from __future__ import annotations

import threading
import time
from typing import Optional, Tuple

import numpy as np

from .camera import Camera, FrameMeta
from arati_vision import image_msg


# Existing admission window for a topic source. Outside it the source time is
# unusable; an old stamp alone cannot distinguish delay from a different clock.
MAX_TRANSPORT_AGE_S = 2.0


def header_seconds(msg) -> float:
    s = getattr(getattr(msg, 'header', None), 'stamp', None)
    if s is None:
        return float('nan')
    t = float(s.sec) + float(s.nanosec) * 1e-9
    return t if t > 0.0 else float('nan')


class RosTopicCamera(Camera):
    source_kind = 'ros_topic'

    def __init__(self, *, node, topic, frame_id='ros_cam', name='ros_topic',
                 expected_width=0, expected_height=0, expected_fps=30.0,
                 compressed=False, mono=False, logger=None):
        if node is None:
            raise ValueError(
                "ros_topic camera needs node=<rclpy.node.Node>. "
                "Use this source from a ROS node (camera_node), not from "
                "plain Python scripts.")

        from sensor_msgs.msg import CompressedImage, Image
        from rclpy.qos        import qos_profile_sensor_data

        self.name      = str(name)
        self._topic    = str(topic)
        self._frame_id = str(frame_id)
        self._node     = node
        self._log      = logger

        self._lock        = threading.Lock()
        self._landed      = threading.Event()
        self._mono        = bool(mono)
        self._latest      = None     # (frame or JPEG bytes, t_mono, w, h, t_wall)
        self._consumed_at = -1.0     # t_mono of the last frame we returned
        self._idx         = 0
        self._refused_stamps = 0
        self._exp_fps     = float(expected_fps)
        self._exp_w       = int(expected_width)
        self._exp_h       = int(expected_height)

        # SENSOR_DATA (BEST_EFFORT), not a depth-10 RELIABLE queue.
        #
        # Camera publishers -- our camera_node, image_transport, most drivers
        # -- publish BEST_EFFORT. A RELIABLE
        # subscriber is QoS-INCOMPATIBLE with a BEST_EFFORT publisher, and rclpy
        # does not raise: it logs one WARN and then delivers NOTHING, forever.
        # The pipeline comes up clean, every node reports healthy, and the
        # detector sees zero frames. Measured 2026-08-28 against the sim.
        #
        # BEST_EFFORT subscribers accept BOTH kinds of publisher, so this is
        # strictly more permissive -- it does not trade away a real source.
        self._sub = node.create_subscription(
            *((CompressedImage, self._topic, self._on_jpeg) if compressed
              else (Image, self._topic, self._on_image)), qos_profile_sensor_data)

        if self._log:
            self._log.info(f"[CAM  ] subscribed to ros image topic {self._topic!r}")

    def _on_image(self, msg) -> None:
        self._take(msg, lambda: image_msg.to_array(msg, 'bgr8'))

    def _on_jpeg(self, msg) -> None:
        self._take(msg, lambda: bytes(msg.data))

    def _take(self, msg, unpack) -> None:
        mono, wall = time.monotonic(), time.time()
        stamp = header_seconds(msg)
        age = wall - stamp
        if not 0.0 <= age < MAX_TRANSPORT_AGE_S:
            self._refused_stamps += 1
            if self._log and (self._refused_stamps == 1
                              or self._refused_stamps % 100 == 0):
                self._log.warning(
                    f'[CAM  ] refusing topic frame with unusable capture stamp '
                    f'(age={age!r}s, count={self._refused_stamps}); source '
                    'headers must be on this host wall clock')
            return
        try:
            frame = unpack()
        except Exception as exc:
            if self._log:
                self._log.warning(f"[CAM  ] image convert failed: {exc!r}")
            return
        h, w = ((self._exp_h, self._exp_w) if isinstance(frame, bytes)
                else frame.shape[:2])
        with self._lock:
            # Decode completion and arrival order need not be capture order.
            # Compare source stamps, not a wall-to-monotonic mapping that can
            # move when the wall clock is corrected. A duplicate cannot evict
            # the newest pending capture or be offered as a new observation.
            if self._latest is not None and stamp <= self._latest[4]:
                return
            # One instant on both clocks: the header (wall) and the staleness
            # checks (monotonic) describe the same moment.
            self._latest = (frame, mono - age, w, h, stamp)
        self._landed.set()

    def wait_new(self, timeout: float) -> None:
        self._landed.wait(timeout)
        self._landed.clear()

    def _decode(self, payload: bytes):
        import cv2
        return cv2.imdecode(np.frombuffer(payload, np.uint8),
                            cv2.IMREAD_GRAYSCALE if self._mono else cv2.IMREAD_COLOR)

    def read(self) -> Tuple[Optional[np.ndarray], FrameMeta]:
        with self._lock:
            snap = self._latest
            consumed_at = self._consumed_at
        if snap is None:
            return None, FrameMeta(frame_index=self._idx, fresh=False)
        frame, t_mono, w, h, t_wall = snap
        fresh = t_mono > consumed_at
        jpeg = b''
        if fresh and isinstance(frame, bytes):
            jpeg, frame = frame, self._decode(frame)
            if frame is None:                        # not a picture: skipped, never served
                with self._lock:
                    self._consumed_at = t_mono
                return None, FrameMeta(frame_index=self._idx, fresh=False)
            h, w = frame.shape[:2]
        if fresh:
            self._idx += 1
            with self._lock:
                self._consumed_at = t_mono
        meta = FrameMeta(
            frame_index=self._idx,
            stamp_monotonic=t_mono,
            stamp_wall=t_wall,
            width=w,
            height=h,
            fresh=fresh,
            jpeg=jpeg,
        )
        # A frame already served is not returned again, as the Camera contract says.
        return (frame if fresh else None), meta

    def is_healthy(self) -> bool:
        with self._lock:
            snap = self._latest
        if snap is None:
            return False
        return (time.monotonic() - snap[1]) < 2.0

    def info(self) -> dict:
        with self._lock:
            snap = self._latest
        # Zero means "not declared", so it is reported as None, not as a size.
        w, h = ((self._exp_w or None, self._exp_h or None) if snap is None
                else (snap[2], snap[3]))
        return {
            'name':        self.name,
            'source_kind': self.source_kind,
            'topic':       self._topic,
            'width':       w,
            'height':      h,
            'fps':         self._exp_fps or None,
            'frame_id':    self._frame_id,
        }

    def close(self) -> None:
        if self._sub is not None:
            try:
                self._node.destroy_subscription(self._sub)
            except Exception:
                pass
            self._sub = None
