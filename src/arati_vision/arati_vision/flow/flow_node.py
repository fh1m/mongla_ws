#!/usr/bin/env python3
"""flow_node -- the bottom camera AS A VELOCITY SENSOR. Our DVL substitute.

Started by `flow:=true` in every vision launch (`vision_pi`, `vision`,
`vision_dual`). It replaced `distance_estimation_node` (in git history) and
folds the two flow paths that had grown apart: the one that was WIRED but had no refusals (`distance_traveled`,
a scalar integral) and the one that had every refusal and NO CONSUMERS
(`flow_velocity`). Neither was usable alone.

Why velocity is the primary output and distance is derived from it.
An accumulated distance grows whether the hull tracks its heading or drifts
sideways, so it cannot answer the question every station-keeping task actually
asks -- "am I moving, which way, and do I still know where I am". It is also an
INTEGRAL: its error grows without bound and a filter cannot consume it, because
fusion needs a quantity with a stationary error rather than a running sum of
one. Velocity is that quantity. `distance_traveled` survives here for the
existing `calc_distance` consumers, but it is now integrated from GATED
velocity -- so it inherits every refusal instead of quietly accumulating noise.

THE GEOMETRY, and the asymmetry the whole design turns on:

    TRANSLATION   dx_px = f * (v / h) * dt      <- scales with range h
    ROTATION      dx_px = f * omega * dt        <- INDEPENDENT of range

Rotation must therefore be removed BEFORE scaling by `h`; scaling a rotation
term by range is meaningless. And the two are separable only because `omega` is
measured independently -- the gyro is not a refinement here, it is the thing
that makes translation recoverable at all.

    v = h * (flow_px/dt - f*omega) / f

What we publish when we do not know. `quality` follows the MAVLink
`OPTICAL_FLOW_RAD` convention where **0 means no valid flow**, and a refused
interval publishes quality 0 and NO velocity. It never publishes 0 m/s for a
measurement it could not make: a confident zero is a measurement, and an
estimator cannot tell it from a real standstill.

THE FILES. `FlowVelocityNode` is one class in seven files (plus its constants),
so each part can be read alone:

    flow_node.py       the node: its state, the flow loop, shutdown
    flow_frame.py      the per-frame pipeline: ripeness, tracking, evaluate
    flow_setup.py      parameters, intrinsics, the input callbacks
    flow_checks.py     every check that may refuse a frame
    turn_witness.py    how much of the hull's turn the gyro correction leaves in
    flow_floor.py      what the floor says: tile-grid heading, lane lines
    flow_dive.py       the floor's depth, measured on the way down (dive_depth.py)
    flow_publish.py    every topic written, and the periodic log
    flow_constants.py  the measured constants, each in measured-bars.md
"""

import math
import sys
import threading
import time
from collections import Counter, deque

from typing import Optional

import cv2

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import (QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy)
from sensor_msgs.msg import Image, Imu, Range
from std_msgs.msg import Float32, Float32MultiArray, String, UInt8
from geometry_msgs.msg import TwistWithCovarianceStamped, Vector3Stamped

from arati_interfaces.msg import FloorHeading, FloorRead, FlowTracks, AratiState
from arati_vision.flow.flow_timing import TimeOffset
from arati_vision.flow.flow_math import (
    DistanceAccumulator,
)
from .flow_velocity import picture_sign
from .flow_constants import (_GYRO_GAIN_FITTED_ON, _GYRO_GAIN_X_DEFAULT,
                             _GYRO_GAIN_Y_DEFAULT, HEIGHT_STALE_S)
from .flow_setup import FlowSetupMixin
from .flow_checks import FlowChecksMixin
from .flow_dive import FlowDiveMixin
from .flow_floor import FlowFloorMixin
from .flow_publish import FlowPublishMixin
from .flow_frame import FlowFrameMixin


class FlowVelocityNode(FlowFrameMixin, FlowSetupMixin, FlowChecksMixin, FlowFloorMixin,
                       FlowDiveMixin, FlowPublishMixin, Node):
    def __init__(self, node_name: str = 'arati_flow_velocity', *,
                 parameter_overrides=None):
        super().__init__(node_name,
                         parameter_overrides=list(parameter_overrides or []))

        self._declare_parameters()

        cam = str(self.get_parameter('camera').value or 'downward').strip()
        self._cam = cam
        self._odom_xy = None
        self._set_floor(self.get_parameter('pool_floor_xyz').value)
        self._set_pool(float(self.get_parameter('pool_depth_m').value),
                       float(self.get_parameter('pool_depth_min_m').value),
                       float(self.get_parameter('pool_depth_max_m').value))
        # Lens below the baro port, body FRD metres, or None = not measured
        # (issue #27; see `flow_math.height_above_floor`).
        from arati_localization import frames as _frames
        frames = _frames.load()
        self._lens_below_baro = frames.baro_to_downward_cam_z()
        self._lens_below_gyro = 0.0 if frames.downward_cam is None else float(frames.downward_cam[2])
        self._medium = str(self.get_parameter('medium').value or 'water').lower()
        f_air = float(self.get_parameter('focal_air_px').value)
        f_water = float(self.get_parameter('focal_water_px').value)
        self._f_px = f_water if self._medium == 'water' else f_air
        # The gyro's only consumer is de-rotation inside flow_velocity
        # (`pitch_rate`/`roll_rate` below): these gains shape the rotational
        # term subtracted afterwards, never tracking. Seeding LK's initial
        # guess from the gyro was measured and rejected (nothing survived the
        # 2 px forward-backward gate).
        self._gx = float(self.get_parameter('gyro_gain_x').value)
        self._gy = float(self.get_parameter('gyro_gain_y').value)
        # Only gains fitted on THIS mount earn the calibrated residual in the
        # published sigma; the defaults on an unchecked hull do not.
        self._picture_sign = picture_sign(self._gx, self._gy)
        self._gains_fitted = (self._gx, self._gy) != (_GYRO_GAIN_X_DEFAULT, _GYRO_GAIN_Y_DEFAULT)
        if not self._gains_fitted:
            self.get_logger().warning(
                f'[FLOW ] de-rotation gains {self._gx:+.3f}/{self._gy:+.3f} are from '
                f'{_GYRO_GAIN_FITTED_ON}')
        self._rot_max = float(self.get_parameter('rot_fraction_max').value)
        self._min_flow = float(self.get_parameter('min_net_flow_px').value)
        self._max_disp = float(self.get_parameter('max_dispersion_ratio').value)
        self._buckets = max(1, int(self.get_parameter('grid_buckets').value))
        self._want_pts = int(self.get_parameter('want_points').value)
        self._target_px = float(self.get_parameter('target_px').value)
        self._max_px = float(self.get_parameter('max_px').value)
        self._max_baseline = float(self.get_parameter('max_baseline_s').value)
        self._max_rot_rad = math.radians(
            float(self.get_parameter('max_rotation_deg').value))
        self._n_rot_anchor = 0
        self._use_planar = bool(self.get_parameter('use_planar_fit').value)
        self._ransac_px = float(self.get_parameter('ransac_px').value)
        self._floor_under_objects = bool(self.get_parameter('floor_under_objects').value)
        self._fb_px = float(self.get_parameter('fb_reject_px').value)
        self._yaw_sign = float(self.get_parameter('yaw_image_sign').value)
        from arati_vision import optics
        self._n_water = float(optics.N_WATER)   # read now, not at import
        self._want_refract = bool(
            self.get_parameter('refractive_rectify').value)
        self._refract = None
        self._yaw_tol = float(self.get_parameter('yaw_cross_check_tol').value)
        self._undistort = bool(self.get_parameter('undistort').value)
        self._intr = None
        # Microseconds, as at camera_node; kept internally in V4L2's 100 us
        # units, which is what `exposure_time_absolute` reports.
        self._exposure_units = float(self.get_parameter('exposure_us').value) / 100.0
        self._stamp_src = str(self.get_parameter('stamp_source').value).lower()
        if self._stamp_src not in ('soe', 'eof'):
            self.get_logger().warn(
                f'[FLOW ] stamp_source={self._stamp_src!r} is neither soe nor '
                f'eof: NO exposure correction is applied, because a guess is '
                f'a whole exposure wrong in one direction or the other.')
        self._mid = bool(self.get_parameter('stamp_at_midpoint').value)
        self._td_estimate = bool(self.get_parameter('estimate_time_offset').value)
        self._td = float(self.get_parameter('time_offset_s').value)
        self._td_est = TimeOffset(max_lag_s=0.20)
        self._td_last_fit = 0.0
        self._td_n = 0
        self._td_max = abs(float(self.get_parameter('time_offset_max_s').value))
        self._td_min_q = float(
            self.get_parameter('time_offset_min_quality').value)
        self._td_rejected = 0
        # Issue #32: Scaled to the frames that arrive, not to a constant.
        # This loaded the calibration for a hard-coded 640x360 whatever the
        # camera sent: at 1280x720 f was half its true value and EVERY velocity
        # and distance read 2x, with no error -- `from_json`'s own comment calls
        # it "a clean 2x error nobody sees". The first frame's shape now decides
        # (`_on_image`), and a frame of any other size later is refused.
        self._cal_path = str(self.get_parameter('calibration').value or '').strip()
        self._profile = str(self.get_parameter('profile').value or '').strip()
        if not self._cal_path and self._profile:
            from arati_vision.calibration.binding import calibration_for_profile
            self._cal_path = calibration_for_profile(self._profile)
            if self._cal_path:
                self.get_logger().info(
                    f'[FLOW ] calibration auto-bound from profile '
                    f'{self._profile!r}: {self._cal_path}')
        self._allow_uncal = bool(self.get_parameter('allow_uncalibrated').value)
        self._cal_problem = self._calibration_problem()
        self._publish_calibration_state()
        self._f_water = f_water
        self._intr_wh = None
        self._n_wrong_size = 0
        self._n_median_fallback = 0
        self._n_no_common_motion = 0
        self._n_two_planes = 0
        self._control_held = Counter()
        self._n_yaw_disagree = 0
        # What the last planar fit measured; NaN when it did not run or failed.
        self._last_yaw_img = float('nan')
        self._dive_on = bool(self.get_parameter('dive_floor').value)
        self._setup_dive()
        self._depth_hist = deque(maxlen=16)
        self._state_stamp_warned = False

        ns = f'/arati/vision/{cam}'
        img_qos = QoSProfile(depth=1,
                             reliability=QoSReliabilityPolicy.BEST_EFFORT)
        # `direct_feed`: composed beside the downward camera, which hands every
        # frame over by reference (`submit_frame`). The topic path stays for a
        # standalone node and for replay, where a bag is the camera.
        self._direct = bool(self.get_parameter('direct_feed').value)
        if not self._direct:
            self.create_subscription(Image, f'{ns}/image_raw', self._on_image,
                                     img_qos)
        self.create_subscription(Vector3Stamped, '/arati/imu_rates',
                                 self._on_rates, 50)
        self.create_subscription(Imu, '/arati/imu', self._on_attitude, 50)
        self.create_subscription(AratiState, '/arati/state', self._on_state,
                                 10)
        from arati_interfaces.msg import LocalizationState
        self.create_subscription(LocalizationState, '/arati/localization/state',
                                 self._on_loc_state, 10)
        # Where the height comes from, latched, so a mission runner can refuse
        # to start a run whose velocity sensor would refuse every interval.
        self._pub_hsrc = self.create_publisher(
            String, '/arati/flow/height_source',
            QoSProfile(depth=1, reliability=QoSReliabilityPolicy.RELIABLE,
                       durability=QoSDurabilityPolicy.TRANSIENT_LOCAL))
        self._hsrc_last = None
        self.create_timer(1.0, self._publish_height_source)
        ctrl_qos = QoSProfile(depth=1, reliability=QoSReliabilityPolicy.RELIABLE,
                              durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, f'{ns}/distance_control',
                                 self._on_control, ctrl_qos)

        self._pub_vel = self.create_publisher(
            TwistWithCovarianceStamped, f'{ns}/velocity', 10)
        self._control_velocity_enabled = False
        self._control_velocity_time = 0.0
        self._pub_control_vel = self.create_publisher(
            TwistWithCovarianceStamped, f'{ns}/control_velocity',
            QoSProfile(depth=2, reliability=QoSReliabilityPolicy.BEST_EFFORT))
        self.create_subscription(String, '/arati/flow/control_velocity_request',
                                 self._on_control_velocity_request, 2)
        self._pub_quality = self.create_publisher(UInt8, f'{ns}/flow_quality', 10)
        # The floor's grid orientation, absolute in the POOL frame modulo 90
        # degrees. Its own topic rather than folded into the velocity message,
        # because it is a different quantity measured at a different rate and a
        # consumer wanting one rarely wants the other.
        self._pub_grid = self.create_publisher(FloorHeading, f'{ns}/floor_grid_deg', 10)
        # Height above the floor, when the floor itself says so. It was measured
        # here to scale velocity and then thrown away, while every floor task
        # (a bin drop, a floor search, a sloped SAUVC floor) wants exactly this
        # rather than depth below the surface. Published ONLY from the tile
        # grating: the pool_depth path is depth minus a typed constant, which
        # is not a measurement of the floor at all. Absent means unknown.
        self._pub_floor_h = self.create_publisher(Range, f'{ns}/floor_height', 10)
        self._pub_lane = self.create_publisher(FloorHeading, f'{ns}/lane_heading_deg', 10)
        self._pub_dist = self.create_publisher(Float32, f'{ns}/distance_traveled', 10)
        self._pub_debug = self.create_publisher(Float32MultiArray,
                                                f'{ns}/distance_debug', 10)
        # The pairs each accepted interval measured, for an operator to see
        # the floor being tracked (Batighor's `flow` layout). Built only while
        # someone subscribes.
        self._pub_tracks = self.create_publisher(FlowTracks, f'{ns}/flow_tracks', 5)
        # Where on the picture the grating and the lane were read (floor_read.py),
        # for Batighor to draw. Built only while someone subscribes.
        self._pub_read = self.create_publisher(FloorRead, f'{ns}/floor_read', 5)
        self._read_msg = FloorRead
        # Whether the velocity is on the calibration or on the focal
        # parameters (#80). Latched: it changes at most once, at the first
        # frame, and localization must know it whenever it starts.
        self._pub_cal = self.create_publisher(String, f'{ns}/flow_calibration',
                                              ctrl_qos)

        self._acc = DistanceAccumulator()
        self._distance_incomplete = False
        self._distance_intervals = 0
        self._rate_buf: deque = deque(maxlen=128)
        self._yaw_rate_buf: deque = deque(maxlen=128)
        self._depth_m = None
        self._depth_t = None
        self._yaw_deg = None
        self._last_height = None
        self._tile_m = float(self.get_parameter('tile_m').value)
        self._tile_period_s = float(self.get_parameter('tile_period_s').value)
        self._tile_decimate = int(self.get_parameter('tile_decimate').value)
        if self._tile_m > 0.0 and self._tile_decimate < 2:
            # Not slower, blind: at full resolution a blurred, noisy grid's
            # peak spreads past the share the grating demands, and it refused
            # every angle 0-85 deg; x2 and x3 read every one within 0.2 deg
            # (measured-bars 99).
            raise ValueError(f'tile_decimate={self._tile_decimate}: the tile grating '
                             f'needs 2 or more; at 1 it refuses every real floor')
        self._tile_next_t = 0.0
        self._tile_height = None          # last height read off the floor
        self._tile_angle = None           # grid orientation, absolute mod 90
        self._tile_warned = False
        # The grating height against the barometric one, over a window rather
        # than per frame. See `_read_the_floor`.
        from .scale_check import ScaleCrossCheck
        self._scale_x = ScaleCrossCheck()
        self._lane_lines = bool(self.get_parameter('lane_lines').value)
        self._lane_angle = None           # lane heading, pool frame mod 180

        # The ANCHOR, not the previous frame: flow is measured frame-to-
        # anchor and the anchor is replaced only when a measurement is emitted.
        self._anchor_gray = None
        self._anchor_pts = None
        self._anchor_t = None
        self._frame_i = 0
        self._n_tracks = 0
        self._last_quality = 0
        self._last_reason = 'no frames yet'
        self._last_log = time.monotonic()
        self._n_ok = 0
        self._n_refused = 0

        # The frame path is a one-deep mailbox and a worker thread, not the
        # executor. The bottom camera runs at 211 Hz and one LK interval costs
        # ~8 ms on one core, so the node cannot and should not process every
        # frame -- it must process the NEWEST one and drop the rest. A queue
        # would hand the worker a fossil record; this hands it the latest
        # frame and reports how many it skipped.
        #
        # Threading is worth it because the work genuinely overlaps: OpenCV
        # releases the GIL for the duration of goodFeaturesToTrack and
        # calcOpticalFlowPyrLK, so LK runs on another core while this process
        # keeps servicing callbacks.
        self._slot = None                       # (gray, capture_t, seq)
        self._slot_lock = threading.Lock()
        self._slot_evt = threading.Event()
        self._dropped = 0
        self._seq = 0
        self._stop = threading.Event()
        self._worker = threading.Thread(target=self._flow_loop, daemon=True,
                                        name='flow')
        self._setup_still()
        self._worker.start()
        self._still_worker.start()
        self._dive_worker.start()

        ok, why = self._scale_ready()
        if self._intr is not None:
            self.get_logger().info(f'[FLOW ] {self._intr}')
        self.get_logger().info(
            f'[FLOW ] camera={cam!r} medium={self._medium!r} '
            f'f={self._f_px:.1f}px (air {f_air:.1f} / water {f_water:.1f})  '
            f'port={"RECTIFIED" if self._refract is not None else "single-f"}  '
            f'pool_depth={self._pool_depth:.2f}m  '
            f'gyro_gain=({self._gx:+.3f},{self._gy:+.3f})  picture top='
            f'{"bow" if self._picture_sign > 0 else "stern"}')
        if not ok:
            # Loud, and it refuses rather than running: the two scale terms are
            # clean multipliers on every number this node emits.
            self.get_logger().error(
                f'[FLOW ] VELOCITY PATH DISABLED -- {why}. Set it explicitly '
                f'(-p pool_depth_m:=<metres> -p medium:=air|water). A default '
                f'here would turn an unknown SCALE into a confident wrong '
                f'speed, which is invisible in every plot downstream.')
        elif self._cal_problem:
            self.get_logger().warning(
                f'[FLOW ] UNCALIBRATED by request -- {self._cal_problem}. '
                f'Velocity runs on one focal length and the frame centre '
                f'(3.08 % axis asymmetry measured in this state); the sigma '
                f'and {self._pub_cal.topic_name} say so.')

        # Last: rclpy runs set-callbacks on declare_parameter too. The
        # baseline ceiling is read every frame (flow_frame); the other
        # knobs build the front end once.
        from ..live_params import apply_live
        apply_live(self, {
            'max_baseline_s': lambda v: setattr(self, '_max_baseline', float(v)),
            # The venue's floor, from the course a mission names
            # (`arati.use_course`). Read per frame by `_scale_ready` and the
            # height, so a new value scales the next interval.
            'pool_depth_m': lambda v: self._set_pool(float(v), self._pool_lo,
                                                     self._pool_hi, live=True),
            'pool_depth_min_m': lambda v: self._set_pool(
                self._pool_depth, float(v), self._pool_hi, live=True),
            'pool_depth_max_m': lambda v: self._set_pool(
                self._pool_depth, self._pool_lo, float(v), live=True),
            'pool_floor_xyz': self._set_floor,
        })

    def _on_control_velocity_request(self, msg) -> None:
        self._control_velocity_time = time.monotonic()
        self._control_velocity_enabled = msg.data == 'enabled'

    def height_source(self) -> str:
        """'tiles', 'dive', 'survey', 'survey, no position', 'pool_depth' or 'none'."""
        if getattr(self, '_tile_height', None) is not None:
            return 'tiles'
        if getattr(self, '_floor_source', '') == 'tiles' and self._floor_by_tiles(time.monotonic()) is not None:
            return 'tiles'
        if self._dive_floor() is not None and getattr(self, '_floor_source', '') in ('dive', 'none'):
            return 'dive'
        if getattr(self, '_floor_pts', None):
            odom = getattr(self, '_odom_xy', None)
            from arati_localization.localization_publish import ODOM_MAX_AGE_S
            fresh = (odom is not None
                     and 0.0 <= time.monotonic() - odom[3] <= ODOM_MAX_AGE_S)
            return 'survey' if fresh else 'survey, no position'
        if math.isfinite(self._pool_depth) and self._pool_depth > 0.0:
            return 'pool_depth'
        return 'none'

    def _publish_height_source(self) -> None:
        src = self.height_source()
        if src != self._hsrc_last:
            self._hsrc_last = src
            self._pub_hsrc.publish(String(data=src))
            # Two call sites: rclpy refuses one line that changes severity.
            if src == 'none':
                self.get_logger().warn(
                    f'[FLOW ] height source: {src}'
                    + (' -- every interval is refused until a course or pool_depth_m '
                       'gives the floor' if src == 'none' else ''))
            else:
                self.get_logger().info(
                    f'[FLOW ] height source: {src}'
                    + (' -- every interval is refused until a course or pool_depth_m '
                       'gives the floor' if src == 'none' else ''))

    def _set_pool(self, depth: float, lo: float, hi: float, *,
                  live: bool = False) -> None:
        """The floor depth and the range a sloping floor spans.

        `_floor_sigma_m` is the RMS of what the ASSUMED depth gets wrong for
        a floor anywhere in [lo, hi]: with a = lo - d and b = hi - d, uniform
        gives sqrt((a^2 + ab + b^2) / 3). Not the range's own spread -- the
        typed depth is often measured at one end (the dock), not the middle.
        Not a measurement of this venue either: the honest size of
        "somewhere in the range the venue states".
        """
        if live and not (math.isfinite(depth) and depth > 0.0):
            raise ValueError(f'pool_depth_m={depth!r}: a floor depth must be '
                             f'a positive number of metres')
        self._pool_depth, self._pool_lo, self._pool_hi = depth, lo, hi
        a, b = lo - depth, hi - depth
        self._floor_sigma_m = (math.sqrt(max(0.0, (a * a + a * b + b * b) / 3.0))
                               if all(map(math.isfinite, (a, b))) else 0.0)
        self._range_sigma_m = self._floor_sigma_m
        if depth > 0.0 and self._floor_sigma_m == 0.0 and not (lo == lo and hi == hi):
            # Not invented: no spread is added, and the operator is told the
            # velocity's covariance treats the typed depth as exact.
            self.get_logger().warn(
                f'[FLOW ] pool depth {depth:.2f} m with no floor range: the '
                f'velocity covariance carries none of the floor\'s spread. Set '
                f'pool_depth_min_m / pool_depth_max_m or the course\'s pool range.')
        if live:
            self.get_logger().info(
                f'[FLOW ] pool depth {depth:.2f} m (range {lo:.2f}-{hi:.2f}, '
                f'floor sigma {self._floor_sigma_m:.2f} m), set live')

    # ── worker ──────────────────────────────────────────────────────────────
    def _flow_loop(self) -> None:
        while not self._stop.is_set():
            if not self._slot_evt.wait(timeout=0.25):
                continue
            with self._slot_lock:
                item = self._slot
                self._slot = None
                self._slot_evt.clear()
            if item is None:
                continue
            frame, t, seq = item
            try:
                # Grey and the size gate here, on this thread, so a frame the
                # worker would have dropped is never converted, and the
                # camera's capture thread never pays for flow.
                gray = (cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
                        if frame.ndim == 3 else frame)
                if not self._admit_frame_size((int(gray.shape[1]),
                                               int(gray.shape[0]))):
                    continue
                self._process(gray, t, seq)
            except Exception as exc:            # never let the thread die
                if not self.context.ok():
                    return          # the node shut down mid-frame: a stop, not a fault
                self.get_logger().error(f'[FLOW ] worker: {exc!r}')

    def _vz_down(self) -> Optional[float]:
        """Vertical speed, POSITIVE DOWNWARD, from the depth series.

        Depth is negative below the surface here, so descending makes it more
        negative and `-d(depth)/dt` is positive going down -- which is the sign
        that makes a descent GROW the image, matching the divergence.

        None once the newest depth is older than HEIGHT_STALE_S: the history
        keeps its last samples when depth stops, and a speed differenced from
        them is not this moment's (audit vl_12 F12-9). The stamps are host
        monotonic (flow_setup._on_state).
        """
        if len(self._depth_hist) < 4:
            return None
        (t0, d0), (t1, d1) = self._depth_hist[0], self._depth_hist[-1]
        if time.monotonic() - t1 > HEIGHT_STALE_S:
            return None
        span = t1 - t0
        if span < 0.2:
            return None
        return -(d1 - d0) / span

    def destroy_node(self):
        self._stop.set()
        self._slot_evt.set()
        try:
            self._worker.join(timeout=1.0)
            self._still_worker.join(timeout=1.0)
            self._dive_worker.join(timeout=1.0)
        except Exception:
            pass
        return super().destroy_node()


def main(args=None):
    from arati_runtime.orphan import die_with_parent
    die_with_parent()        # an orphan holds devices and duplicates topics
    rclpy.init(args=args)
    node = FlowVelocityNode()
    from arati_runtime.params_file import refuse_unknown
    try:
        refuse_unknown(node)       # bringup.yaml `nodes:` typos stop here
        from arati_runtime.spin import spin
        spin(node)
    except KeyboardInterrupt:
        pass
    except ExternalShutdownException:
        # SIGTERM / SIGINT delivered through rcl rather than to Python. On
        # ROS 2 Jazzy this is the NORMAL path when the launch or an operator
        # stops the node, and letting it propagate prints a ten-frame stack
        # trace on an ordinary Ctrl+C -- which on a pool deck at night reads
        # as a crash in the sensor you are about to trust.
        pass
    finally:
        from arati_runtime.spin import deaf_to_ctrl_c
        deaf_to_ctrl_c()      # a second Ctrl-C must not interrupt the teardown
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()
    sys.exit(0)
