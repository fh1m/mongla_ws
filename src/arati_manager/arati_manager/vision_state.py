"""VisionState -- per-camera subscriber that the vision motion loop reads.

One instance per camera. Owns three topic subscriptions and a small
thread-safe snapshot the closed-loop controller in
`arati_control.motion_vision` reads each tick.

Why this lives in `arati_manager`, not `arati_vision`:
  * It's a manager-process resource (single MAVLink owner, single ROS
    node). Putting it here keeps `arati_vision` free of any motion /
    control coupling.
  * `Arati` consumes it via dependency injection (`vision_state_provider`)
    just like it consumes `yaw_source`, so the control package never
    imports rclpy directly.

Topics consumed (one camera example, `camera='laptop'`):
  /arati/vision/laptop/detections   vision_msgs/Detection2DArray
  /arati/vision/laptop/tracks       vision_msgs/Detection2DArray  (coast only)
  /arati/vision/laptop/camera_info  sensor_msgs/CameraInfo

NOT consumed: `image_raw`. The control host does not decode pixels, and a
subscription costs a full-frame deserialisation per message on the machine
that has to answer a 50 Hz loop. Anything that needs frames -- the HUD, the
console, a recorder -- subscribes on its own.

Public surface (called from the control loop, never spinning):
  largest(class_name)        -> Detection2D | None
  bbox_error(class_name)     -> Sample | None  (ex, ey, h_frac, age_s)
  image_size()               -> (W, H) ints
  is_fresh(stale_after_s)    -> bool
  list_classes()             -> sorted list of class_id strings seen
  close()                    -> tear down subscriptions

Files: this one holds the subscriptions and the cache; vision_choice.py holds
`Sample` and the choice of which box to steer on (`bbox_error`).

Threading model:
  rclpy callbacks fire in the executor thread; the control loop runs
  inside the action callback (a different thread under
  MultiThreadedExecutor). Every read takes `_lock` for the brief moment
  it copies the latest msg pointer.
"""

from __future__ import annotations

from collections import deque
import threading
import time
from typing import List, Optional

from rclpy.node import Node

from sensor_msgs.msg import CameraInfo

from arati_vision import qos
from arati_vision.stamps import capture_monotonic
from arati_vision.detection.stream import StreamGate
from arati_interfaces.msg import DetectionFrame
from vision_msgs.msg import Detection2D

from .vision_choice import (ChoiceMixin, _bbox_center, _hypothesis_class_id, _hypothesis_score,
                            _hypothesis_matches, _valid_detection)

_RATE_WINDOW_S = 2.0


class VisionState(ChoiceMixin):
    """One camera's worth of subscribed-and-cached vision state.

    The control loop always reads ``/arati/vision/<cam>/detections`` --
    the raw detector output, the exact topic the operator HUD overlays.
    The tracker node still runs for the display but is no longer in the
    control path, so a detection on screen is one the controller sees.
    """

    def __init__(self, node: Node, *, camera: str = 'laptop',
                 default_image_size: tuple = (0, 0),
                 logger=None):
        self._node    = node
        self._camera  = camera
        self._log     = logger or node.get_logger()

        self._lock          = threading.RLock()
        self._latest_array: Optional[DetectionFrame] = None
        self._latest_stamp: float = 0.0           # monotonic seconds
        self._evict_warned: bool  = False
        self._stamp_warned: bool  = False        # one-shot, see _capture_monotonic
        # Set on every detections message. A control loop waits on this
        # instead of sleeping a fixed tick, so it acts the moment a new
        # observation exists rather than at the next scheduled poll.
        self._new_sample = threading.Event()
        self._image_size:  tuple  = default_image_size
        # CameraInfo K/D, kept rather than discarded -- see _on_info.
        self._K = None
        self._D = None
        self._info_seen:   bool   = False
        # Detection message counter. This used to count `image_raw`, which
        # meant the CONTROL HOST subscribed to the full 691 kB frame stream
        # to maintain a diagnostic integer -- and it did not even work: the
        # subscription was RELIABLE against a BEST_EFFORT publisher, so it
        # received NOTHING and the counter sat at 0 for ever. See the class
        # docstring; `preflight.wait_vision_state_ready` gated on it.
        self._det_msgs:    int    = 0
        self._det_arrivals = deque(maxlen=512)
        self._rate_started = time.monotonic()
        self._stream_rejected = 0
        self._stream_error = ''
        self._streams = {name: StreamGate() for name in ('detections', 'tracks', 'lock', 'pose')}
        # Coast layer (opt-in, used only when bbox_error(coast_s>0)): the /tracks
        # topic is the coast SOURCE; /detections stays the authoritative primary.
        self._latest_tracks: Optional[DetectionFrame] = None
        self._last_real: dict = {}                # track_id -> (monotonic_t, score) of last REAL detection

        ns = f'/arati/vision/{camera}'
        # From arati_vision.qos -- the same objects the PUBLISHERS use, so the
        # two ends of each link cannot drift apart. They already did once: this
        # class asked for RELIABLE on a BEST_EFFORT image topic and received
        # nothing for ever, silently.
        self._lock_array = None
        self._lock_stamp = 0.0
        self._pose = None            # latest TargetPose msg
        self._pose_stamp = 0.0       # its CAPTURE instant
        self._sub_det   = node.create_subscription(
            DetectionFrame, f'{ns}/detections',   self._on_detections,
            qos.DETECTIONS)
        # Coast source. Cheap to subscribe; only CONSULTED when coast_s>0, so a
        # mission that never sets vision.coast_s behaves exactly as before. If
        # the tracker node isn't running, this simply never delivers and coast
        # silently never engages (degrades to raw-/detections behaviour).
        self._sub_trk   = node.create_subscription(
            DetectionFrame, f'{ns}/tracks',        self._on_tracks,
            qos.DETECTIONS)
        # LADDER source. Same shape as the coast subscription above: cheap to
        # subscribe, only CONSULTED when `lock_s > 0`, and if `lock_node` is not
        # running it simply never delivers and the ladder never engages. A
        # mission that does not opt in behaves exactly as before.
        self._sub_lock  = node.create_subscription(
            DetectionFrame, f'{ns}/lock',          self._on_lock,
            qos.DETECTIONS)
        # 6-DoF target pose. Cheap to subscribe, only consulted by a caller
        # that asks -- an absent lock_node simply never delivers and every
        # squareness gate then refuses, which is the safe direction.
        try:
            from arati_interfaces.msg import TargetPose as _TargetPose
            self._sub_pose = node.create_subscription(
                _TargetPose, f'{ns}/target_pose', self._on_target_pose,
                qos.DETECTIONS)
        except ImportError:
            self._sub_pose = None
        self._sub_info  = node.create_subscription(
            CameraInfo,       f'{ns}/camera_info',   self._on_info,
            qos.CAMERA_INFO)

        self._log.info(
            f"[VST  ] subscribed camera={camera!r} -> "
            f"{ns}/detections (+tracks, +camera_info). "
            f"NOT image_raw -- the control host has no use for pixels.")

    # ------------------------------------------------------------------ #
    #  Subscriber callbacks                                              #
    # ------------------------------------------------------------------ #
    def _on_detections(self, msg: DetectionFrame) -> None:
        stamp = self._capture_monotonic(msg)
        with self._lock:
            if stamp is None:
                self._stream_rejected += 1
                self._stream_error = 'capture clock is invalid; observation refused'
                return
            decision = self._streams['detections'].check(msg)
            if not decision.accepted:
                self._stream_rejected += 1
                self._stream_error = decision.reason
                return
            if decision.changed or not decision.observed:
                self._latest_array = self._latest_tracks = self._lock_array = self._pose = None
                self._latest_stamp = self._lock_stamp = self._pose_stamp = 0.0
                self._last_real.clear()
                self._det_arrivals.clear()
                self._rate_started = time.monotonic()
            if decision.observed:
                self._latest_array = msg
                self._latest_stamp = stamp
                self._det_msgs += 1
                self._det_arrivals.append(time.monotonic())
                self._stream_error = ''
        # Outside the lock: waking a waiter must not make it block on the very
        # lock it is about to need.
        self._new_sample.set()

    def _capture_monotonic(self, msg) -> Optional[float]:
        """The instant the FRAME WAS CAPTURED, on the monotonic clock.

        This used to be `time.monotonic()` at message arrival, and everything
        downstream that believes it reads FRAME AGE was in fact reading AGE
        Since the message landed:

          _freshness       decays the lateral command by it
          the coast ladder 0.10 / 0.40 / 0.80 / 1.00 s are measured in it
          is_new_frame     gates the mid-hold torpedo FIRE on it
          align_stable_frames counts distinct values of it

        None of them could see the capture->inference->transport chain, so the
        whole measured latency -- ~32 ms median, 48 p95 -- was invisible to the
        loop that exists to react to it. `motion_vision` even says "sampled_at
        is the frame's arrival time" in a comment; the consequence was never
        drawn. Same defect as `camera_node` stamping `now()` at publish, one
        layer downstream: a carried truth resampled against a local clock.

        The conversion and its fail-safe live in `arati_vision.stamps`, so the
        detector, the ladder and this all read one implementation -- a second
        copy of the bound is the hazard, not the arithmetic.
        """
        # `getattr`, not `msg.header`: a publisher with no header at all must
        # not take down the subscription callback. Caught by the test for it.
        t, why = capture_monotonic(getattr(msg, 'header', None))
        if why and not self._stamp_warned:
            self._stamp_warned = True
            self._log.warn(
                f'[VST  ] detection {why} -- refusing unknown capture age. '
                f'Check use_sim_time and the clock on the vision host.')
        return None if why else t

    def _on_tracks(self, msg: DetectionFrame) -> None:
        if self._capture_monotonic(msg) is None:
            return
        with self._lock:
            if self._accept_derived('tracks', msg):
                self._latest_tracks = msg if msg.observed else None

    def _accept_derived(self, kind, msg) -> bool:
        """Caller holds _lock; derived evidence must belong to the live detector."""
        primary = self._streams['detections']
        if ((msg.producer_id, msg.generation) != primary.identity
                or msg.model_identity != primary.model_identity):
            return False
        return self._streams[kind].check(msg).accepted

    def _on_info(self, msg: CameraInfo) -> None:
        if msg.width and msg.height:
            with self._lock:
                self._image_size = (int(msg.width), int(msg.height))
                self._info_seen  = True
                # K and D were being received and thrown away. They are what
                # turns a pixel error into a BEARING -- i.e. what gives a
                # control gain units of thrust-per-radian instead of
                # thrust-per-whatever-this-camera-happens-to-be. camera_node
                # rescales K to the streamed resolution before publishing, so
                # this is already correct for the frames the detector saw.
                self._K = list(msg.k) if len(msg.k) >= 9 else None
                self._D = list(msg.d) if msg.d is not None else None

    def calibration(self):
        """(K, D) as published, or (None, None).

        `CameraInfo.k` is all zeros until a calibration file is loaded, so a
        caller must test fx > 0 rather than `k is not None`. `bearing.py` does
        exactly that, falls back to an FOV, and reports which it used.
        """
        with self._lock:
            return (list(self._K) if self._K else None,
                    list(self._D) if self._D else None)

    def _off_axis(self, x, y, width, height):
        """How far a pixel is from where the camera points, in half pictures.

        A camera does not point at the middle of its picture: the forward one's axis is
        35 px right of it, 1.7 degrees, so a target held on the middle is 0.3 m aside at
        10 m. Without a calibration, or with one whose axis is a quarter picture off
        (not this camera's), the middle stands in.
        """
        half_w, half_h = width * 0.5, height * 0.5
        with self._lock:
            K = self._K
        cx, cy = half_w, half_h
        if K and K[0] > 0.0 and abs(K[2] - half_w) < half_w / 2 and abs(K[5] - half_h) < half_h / 2:
            cx, cy = K[2], K[5]
        return (x - cx) / half_w, (y - cy) / half_h

    def px_per_rad(self):
        """Pixels per radian of ray angle at frame centre, in the vehicle's
        medium -- fx * n -- or None when either is unknown.

        The calibration is taken in AIR, and a flat port makes the water ray
        angle 1/n of the air one near the centre, so bare fx under-corrects by
        25 % under water. The index comes from the manager's one medium
        parameter (`_uplink_n`), the same the board uplink uses, so the host
        loop and the board cannot disagree about the optics. No medium source
        means no correction, not a guess of air.
        """
        K, _D = self.calibration()
        n_fn = getattr(self._node, '_uplink_n', None)
        if not K or not (K[0] > 0.0) or not callable(n_fn):
            return None
        return float(K[0]) * float(n_fn())

    # ------------------------------------------------------------------ #
    #  Read API used by the control loop                                 #
    # ------------------------------------------------------------------ #
    def image_size(self) -> tuple:
        with self._lock:
            return self._image_size

    def info_seen(self) -> bool:
        with self._lock:
            return self._info_seen

    def wait_for_sample(self, timeout: float) -> bool:
        """Block until a new detections message lands, or `timeout` elapses.

        This replaces a fixed-rate sleep in the control loop, and the reason
        is the same one that moved `camera_node` off a timer: a fixed-rate
        poll against an asynchronous producer waits, on average, half a period
        for data that had already arrived.

        Measured here: detections land at ~77 Hz (13 ms apart) and the srot
        control loop ticked at 50 Hz (20 ms). Every command was therefore
        computed from an observation up to 13 ms older than the one available,
        ~6.5 ms on average -- a third of the whole detection age, spent
        waiting for a clock.

        Returns True if woken by a new sample, False on timeout. The timeout
        is what keeps the loop's TIME-based work alive -- freshness decay,
        hold timing, the arrival brake, the overall deadline -- when no
        detections are arriving at all, so the loop's floor rate is unchanged
        and only its ceiling moves.
        """
        got = self._new_sample.wait(timeout)
        if got:
            self._new_sample.clear()
        return got

    def is_fresh(self, stale_after: float) -> bool:
        with self._lock:
            if self._latest_array is None:
                return False
            return (time.monotonic() - self._latest_stamp) <= stale_after

    def newest(self):
        """`(when it was taken, monotonic s; [(name, cx, cy, w, h, score)])` of the newest picture
        the detector read, found by the detector and not predicted, or None."""
        with self._lock:
            found, taken = self._latest_array, self._latest_stamp
        if found is None:
            return None
        return taken, [(_hypothesis_class_id(d), *_bbox_center(d.bbox), float(d.bbox.size_x),
                        float(d.bbox.size_y), _hypothesis_score(d))
                       for d in found.detections if _valid_detection(d)]

    def stream(self):
        """Which detector, looking for which classes, the newest picture came from: another list of
        classes is another number (`DetectionFrame.generation`)."""
        with self._lock:
            found = self._latest_array
        return None if found is None else (found.producer_id, int(found.generation))

    def largest(self, class_name: str = '') -> Optional[Detection2D]:
        """Return the largest-area detection matching `class_name`, or None.

        Empty `class_name` matches anything (handy for ad-hoc CLI checks).
        """
        with self._lock:
            detections_array = self._latest_array
        if detections_array is None:
            return None

        best_detection: Optional[Detection2D] = None
        best_area:      float = 0.0
        for detection in detections_array.detections:
            if not _valid_detection(detection):
                continue
            if class_name and not _hypothesis_matches(detection, class_name):
                continue
            area = float(detection.bbox.size_x) * float(detection.bbox.size_y)
            if area > best_area:
                best_area      = area
                best_detection = detection
        return best_detection

    def _on_lock(self, msg) -> None:
        """Latest ladder output. Kept whole; the rung name and confidence ride
        in `class_id`/`score` and the followed class in `Detection2D.id`
        (#74), so nothing here needs to know how many rungs exist."""
        stamp = self._capture_monotonic(msg)
        if stamp is None:
            return
        with self._lock:
            if not self._accept_derived('lock', msg):
                return
            self._lock_array = msg if msg.observed else None
            self._lock_stamp = stamp or 0.0

    def _on_target_pose(self, msg) -> None:
        stamp = self._capture_monotonic(msg)
        if stamp is None:
            return
        with self._lock:
            if not self._accept_derived('pose', msg):
                return
            self._pose = msg
            self._pose_stamp = stamp or 0.0

    def target_pose(self, max_age_s: float = 1.0, class_name: str = ''):
        """The latest 6-DoF target pose, or None if absent/stale/refused.

        With `class_name`, only a pose solved FOR that class (#76): a valid
        pose of the previous target is not a pose of this one, and an
        unlabelled pose cannot be shown to be.
        """
        with self._lock:
            m, t = self._pose, self._pose_stamp
        if m is None or not m.ok:
            return None
        if class_name and getattr(m, 'target_label', '') != class_name:
            return None
        if max_age_s > 0.0 and (time.monotonic() - t) > max_age_s:
            return None
        return m

    def square_within(self, tol_deg: float, max_age_s: float = 1.0,
                      class_name: str = '') -> bool:
        """Is the target square to us within `tol_deg`, ALLOWING for the flip?

        The gate. Both flip branches are legitimate answers, so squareness only
        counts if the WORSE of them is inside tolerance -- reading the point
        estimate alone fires on the lucky branch, which is the exact failure
        this whole path exists to prevent.

        No pose means not square. An absent `lock_node`, an uncalibrated
        camera, a class with no width or a refused decomposition all return
        False. For a firing gate the fail-safe direction is "do not fire", and
        this is the only place that choice is made.
        """
        m = self.target_pose(max_age_s, class_name)
        if m is None:
            return False
        worst = float(m.off_axis_deg) + max(float(m.yaw_spread_deg),
                                            float(m.pitch_spread_deg))
        return worst <= float(tol_deg)

    def tool_offset_px(self, tool: str, max_age_s: float = 1.0,
                       class_name: str = ''):
        """Signed (du, dv) px that puts the target on TOOL's axis, or None.

        The miss equals the offset at every range. An align centres the
        target on the CAMERA axis; a tool mounted elsewhere acts along a
        PARALLEL axis, so the error does not shrink as the hull closes in. A
        10 cm offset misses a 4.75 cm-radius torpedo opening from 1 m and from
        3 m alike -- with a perfectly centred box and a clean fire gate, which
        is why nothing ever reported it.

        The correction is the opposite of a constant: `du = fx*x/Z`, LARGE up
        close, so it needs a live range. That comes from `target_pose`, which
        is metric only since the flat-port refraction fix.

        None when it cannot be computed -- no such tool, no calibration, or no
        pose. The caller then aims the camera exactly as before and warns.
        Guessing a correction would move the aim point with false confidence,
        which is worse than a known-absent one.

        This lives here, not in `arati_control`, because the geometry table is
        in `arati_vision` and control must not depend on it -- the same rule
        that keeps the refractive index out of `bearing.py`.
        """
        try:
            from arati_vision.tool_geometry import pixel_offset
        except ImportError:
            return None
        K, _D = self.calibration()
        if not K or len(K) < 6 or not (K[0] > 0.0 and K[4] > 0.0):
            return None
        m = self.target_pose(max_age_s, class_name)
        if m is None or not getattr(m, 'ok', False):
            return None
        return pixel_offset(tool, fx=float(K[0]), fy=float(K[4]),
                            optical_depth_m=float(getattr(m, 'optical_depth_m', float('nan'))),
                            camera=str(self._camera or ''))

    def obliquity_deg(self, max_age_s: float = 1.0, class_name: str = ''):
        """Worst-case angle between the target's face and our axis, or None.

        The honest primitive under `square_within`, which collapses "no pose"
        and "not square" into one False. That collapse is correct for a FIRING
        gate -- both mean do-not-fire -- and WRONG for anything whose fail-safe
        runs the other way, so callers that need to tell them apart get the
        number and decide for themselves.

        WORST of the flip branches, for the same reason `square_within` uses it:
        both are legitimate answers to a planar pose, and reading the point
        estimate alone believes the lucky one.
        """
        m = self.target_pose(max_age_s, class_name)
        if m is None:
            return None
        return float(m.off_axis_deg) + max(float(m.yaw_spread_deg),
                                           float(m.pitch_spread_deg))

    def list_classes(self) -> List[str]:
        """Sorted list of distinct class_id strings in the latest array."""
        with self._lock:
            detections_array = self._latest_array
        if detections_array is None:
            return []
        seen_class_ids = set()
        for detection in detections_array.detections:
            class_id = _hypothesis_class_id(detection)
            if class_id:
                seen_class_ids.add(class_id)
        return sorted(seen_class_ids)

    def diagnostics(self) -> dict:
        """Snapshot for the [STATE] / [VST  ] log line."""
        with self._lock:
            now = time.monotonic()
            while self._det_arrivals and self._det_arrivals[0] <= now - _RATE_WINDOW_S:
                self._det_arrivals.popleft()
            span = min(_RATE_WINDOW_S, max(now - self._rate_started, 1e-6))
            rate = (None if not self._det_arrivals and now - self._rate_started < _RATE_WINDOW_S
                    else len(self._det_arrivals) / span)
            return {
                'camera':       self._camera,
                'image_size':   self._image_size,
                'info_seen':    self._info_seen,
                'det_msgs':     self._det_msgs,
                'det_hz':       rate,
                'rejected_msgs': self._stream_rejected,
                'stream_error': self._stream_error,
                'last_age_s':   (time.monotonic() - self._latest_stamp
                                 if self._latest_array is not None
                                 else float('inf')),
            }

    # ------------------------------------------------------------------ #
    #  Lifecycle                                                          #
    # ------------------------------------------------------------------ #
    def close(self) -> None:
        """Tear down every subscription, INDEPENDENTLY.

        One `try` around all five meant the first failure skipped the rest --
        and it was failing every time: `_sub_img` is a leftover from when this
        class subscribed to `image_raw`, the attribute no longer exists, and
        the AttributeError landed in the bare `except`. So a subscription was
        never destroyed and nothing said so.

        Every `_sub_*` attribute, not a list: the list missed `_sub_lock` and
        `_sub_pose` when they were added, so each camera switch left two live
        subscriptions behind.
        """
        for name in sorted(k for k in vars(self) if k.startswith('_sub_')):
            sub = getattr(self, name, None)
            if sub is None:
                continue
            try:
                self._node.destroy_subscription(sub)
            except Exception as exc:
                self._log.debug(f"[VST  ] close() {name}: {exc!r}")


# ---------------------------------------------------------------------- #
#  vision_msgs layout helpers (Humble vs Iron+)                          #
# ---------------------------------------------------------------------- #
