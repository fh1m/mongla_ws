"""FlowVelocityNode, part 1 of 5: parameters, camera intrinsics, and the input callbacks.

Everything here runs before or beside the per-frame pipeline: it decides what the
node knows about its camera and the hull, never what the floor is doing.
"""
import math
import os
import time
import numpy as np
from sensor_msgs.msg import Image
from std_msgs.msg import String
from geometry_msgs.msg import Vector3Stamped
from arati_interfaces.msg import AratiState
from arati_localization.localization_publish import ODOM_MAX_AGE_S
from arati_vision.flow.flow_math import Intrinsics
from arati_vision.optics import RefractiveRectifier
from arati_vision.stamps import capture_monotonic
from arati_vision import image_msg
from .flow_constants import (  # noqa: F401
    FLOW_TD_MEASURED_S,
    FOCAL_PARAMS_WIDTH,
    _F_AIR_PX,
    _F_WATER_PX,
    _GYRO_GAIN_X_DEFAULT,
    _GYRO_GAIN_Y_DEFAULT,
)


class FlowSetupMixin:
    """Methods of `FlowVelocityNode`; see `flow_node.py` for the node."""

    def _declare_parameters(self) -> None:
        """Every ROS parameter this node reads, with its default.

        One place to look for a knob; values are read in __init__.
        """
        self.declare_parameter('camera', 'downward')
        self.declare_parameter('direct_feed', False)
        # NaN, not 4.0. A default pool depth is a scale factor nobody sets
        # deliberately multiplying every output -- the same shape as the
        # 50-vs-72 cm height error that produced an 83 % scale gap on the
        # bench. Absence must refuse, not guess.
        self.declare_parameter('pool_depth_m', float('nan'))
        # The floor is not one number (issue #35). `pool_depth_m` multiplies
        # every velocity, and real venues slope (TRANSDEC ~1.2 -> 5 m) or step.
        # State the venue's shallowest and deepest floor and the published
        # sigma carries the scale error that range implies; left at NaN, the
        # floor is declared flat at `pool_depth_m` -- an explicit claim, not a
        # silent one. Tile height, when it is seen, replaces both.
        self.declare_parameter('pool_depth_min_m', float('nan'))
        self.declare_parameter('pool_depth_max_m', float('nan'))
        # The floor surveyed at points, flat [x, y, depth, x, y, depth, ...] in
        # the course's pool frame, depth positive. With it, and a pool-frame
        # position from localization, the height is taken from the floor UNDER
        # the hull rather than from one typed depth (flow_math.floor_depth_at).
        # Given by the course a mission or the deck names; empty = not surveyed.
        self.declare_parameter('pool_floor_xyz', [0.0])
        self.declare_parameter('medium', 'water')          # 'air' | 'water'
        self.declare_parameter('focal_air_px', _F_AIR_PX)
        self.declare_parameter('focal_water_px', _F_WATER_PX)
        self.declare_parameter('gyro_gain_x', _GYRO_GAIN_X_DEFAULT)
        self.declare_parameter('gyro_gain_y', _GYRO_GAIN_Y_DEFAULT)
        self.declare_parameter('rot_fraction_max', 0.80)
        # Correct the FLAT PORT instead of averaging over it. Default ON in
        # water: a single f_water is exact only at the radius it was fitted
        # at, and the residual is a 1-2.8 % ANISOTROPIC scale error -- larger
        # than the whole error budget for a pool leg. Verified to recover the
        # true velocity to 0.000 % against forward-simulated port physics.
        self.declare_parameter('refractive_rectify', True)
        # No `water_refractive_index` parameter here (issue #37, B22's rule).
        # Flow had its own; PnP, the lock and the DSL read `optics.N_WATER`.
        # Overriding it at the pool for salt water made flow and pose disagree
        # about the same port. One constant, `optics.N_WATER`, read by all.
        self.declare_parameter('min_net_flow_px', 0.5)
        self.declare_parameter('max_dispersion_ratio', 5.0)
        self.declare_parameter('grid_buckets', 4)
        self.declare_parameter('want_points', 80)
        # Adaptive keyframe baseline. Emit a velocity once this much image
        # displacement has accumulated against the anchor, rather than once
        # per frame. See `_track` for why, and measured-bars for the numbers.
        self.declare_parameter('target_px', 8.0)
        self.declare_parameter('max_px', 25.0)
        self.declare_parameter('max_baseline_s', 0.75)
        # Re-anchor on accumulated rotation, not only on displacement and
        # time. Measured on this camera's own floor texture (see below).
        self.declare_parameter('max_rotation_deg', 6.0)
        # Planar rigid fit. A downward camera on a flat floor sees ONE body
        # move, so all the points measure the same four numbers. Measured
        # against a median, truth exact: with 1.5 deg of rotation in an
        # interval the median reports 4.79 px of translation that did not
        # happen, the fit 0.055 px.
        self.declare_parameter('use_planar_fit', True)
        self.declare_parameter('ransac_px', 2.0)
        # A prop on the floor is nearer, so it moves faster in the picture. When the
        # view is two flat planes, measure the farther one (two_planes.py). OFF
        # follows whichever holds more of the points.
        self.declare_parameter('floor_under_objects', True)
        # Forward-backward rejection. LK reports convergence, not correctness:
        # over a tiled pool floor it converges confidently one tile off.
        self.declare_parameter('fb_reject_px', 2.0)
        # Sign relating IMAGE rotation to the vehicle's yaw. MOUNT-SPECIFIC:
        # it depends which way the camera is clocked in the hull, so it is
        # calibrated once against the gyro and then monitored, never assumed.
        self.declare_parameter('yaw_image_sign', -1.0)
        self.declare_parameter('yaw_cross_check_tol', 0.25)
        # THE CALIBRATION, not a focal length. fx != fy, the principal point is
        # not the frame centre, and the lens distorts -- and all three are
        # axis-dependent, which is why they showed up as a 3 % asymmetry
        # between forward/back and lateral on real 30 cm slides.
        self.declare_parameter('calibration', '')
        # The camera HARDWARE profile. With no `calibration` passed, the file
        # whose `applies_to` names it is used -- the same lookup camera_node
        # makes (calibration/binding.py), so the two cannot read different
        # lenses.
        self.declare_parameter('profile', '')
        # A missing or invalid calibration REFUSES velocity (#80). It used to
        # fall back to one focal length and the frame centre and publish with
        # the calibrated sigma -- a 3 % scale error nothing downstream could
        # see. Setting this runs on the focal parameters anyway, and the
        # published sigma and the calibration status both say so.
        self.declare_parameter('allow_uncalibrated', False)
        self.declare_parameter('undistort', True)
        # TIMING. Each of these is larger than the residual the estimator
        # removes, so they are corrected deterministically first.
        # Half of this is added to each stamp (`exposure_correction_s`).
        # Microseconds, the same unit as camera_node's parameter of this
        # name. 0, the default and what every launch leaves, applies nothing.
        self.declare_parameter('exposure_us', 0.0)
        # Which instant the camera driver stamps (V4L2 TSTAMP_SRC). 'soe' is
        # what `uvcvideo` sets -- both vehicle cameras -- and the camera node
        # logs what the driver actually reports at stream start (issue #34).
        self.declare_parameter('stamp_source', 'soe')
        self.declare_parameter('stamp_at_midpoint', True)
        self.declare_parameter('estimate_time_offset', True)
        self.declare_parameter('time_offset_s', FLOW_TD_MEASURED_S)
        # A bound on td, because it is not only a diagnostic. Once td
        # shifts every velocity stamp, a spurious correlation peak actively
        # CORRUPTS the output instead of logging a warning -- and the slew
        # makes a wrong value persist across windows. The plausible range is
        # bounded by physics we have measured: transport jitter p2p 35 ms,
        # half-exposure 7.85 ms, and one adaptive baseline 750 ms. Anything
        # past 150 ms is not a link delay, it is a bad peak.
        self.declare_parameter('time_offset_max_s', 0.15)
        self.declare_parameter('time_offset_min_quality', 0.5)
        # The floor's own tile, as a third height source. `pool_depth_m` is,
        # by this node's own admission below, "the one input nobody measures
        # carefully" -- and height is a clean multiplier on every velocity we
        # emit. A tiled floor carries its own scale: `h = f * tile_m / pitch_px`
        # needs no pool depth, no barometer and no vz estimate.
        #
        # `tile_m` is 0.0 = OFF, because a tile size is a VENUE constant. Our
        # pool is not the competition's, and a wrong tile size does not fail --
        # it scales every height by the ratio of the two, silently. Measure it
        # on deck and set it; unset means this stays quiet.
        self.declare_parameter('tile_m', 0.0)
        self.declare_parameter('tile_period_s', 0.5)      # 2 Hz; it moves slowly
        self.declare_parameter('tile_decimate', 3)
        # Lane-line heading (mod 180) for the yaw drift bound. OFF: a path
        # marker is also a dark band. See `_read_the_lane`.
        self.declare_parameter('lane_lines', False)
        # Sun-caustic handling: erode the floor when the top-hat score says the
        # sun is painting it, refuse a bare floor under caustics, and check the
        # tracker against the whole picture (flow_light.py). ON by
        # default; OFF tracks the raw floor always (an A/B switch, and the right
        # setting in an indoor pool where the detector has nothing to find).
        self.declare_parameter('caustic_suppression', True)
        # Measure the floor's depth on the way down (flow_dive.py), and scale the
        # speed on it when it is surer than the course or `pool_depth_m`. ON; OFF
        # uses only what was typed (an A/B for the water day).
        self.declare_parameter('dive_floor', True)
        # Control flow through yaw turns and arcs: a window turning past
        # CONTROL_FLOW_MAX_ROTATION_RAD is measured with a rotation fit instead of
        # refused, so the board is not left on its model for every turn. ON; OFF
        # restores the refusal (an A/B for the water day, bead dygp).
        self.declare_parameter('control_flow_turns', True)

    # ── scale sanity ────────────────────────────────────────────────────────
    def _scale_ready(self):
        """Both scale terms known? Returns (ok, why_not)."""
        if ((not math.isfinite(self._pool_depth) or self._pool_depth <= 0.0)
                and not self._floor_pts
                and getattr(self, '_tile_height', None) is None
                and self._floor_by_tiles(time.monotonic()) is None
                and self._dive_floor() is None):
            return False, ('no height source: no pool depth, no surveyed floor '
                           '(the course\'s pool:, or pool_depth_m) and no dive yet '
                           'to measure one')
        if self._medium not in ('air', 'water'):
            return False, f'medium={self._medium!r} is not air|water'
        if self._f_px <= 0.0:
            return False, 'focal length is not positive'
        if self._cal_problem and not self._allow_uncal:
            return False, (f'no valid calibration: {self._cal_problem} '
                           f'(allow_uncalibrated:=true runs on the focal '
                           f'parameters, with a wider sigma)')
        return True, ''

    def _calibration_problem(self) -> str:
        """Why the calibration cannot be used for this camera, or ''.

        Checked before any frame arrives, so the refusal is in the startup
        log. The frame's aspect ratio is checked later, in `_load_intrinsics`,
        because only the first frame knows it.
        """
        import json
        cal = self._cal_path
        if not cal:
            return 'none was passed (-p calibration:=<json>)'
        try:
            with open(cal) as fh:
                d = json.load(fh)
            if not (d.get('camera_matrix') or d.get('K')):
                return f'{cal!r} has no camera_matrix'
        except Exception as exc:                         # noqa: BLE001
            return f'{cal!r} is unreadable ({exc})'
        # The lens model is air-side: refraction is applied after it, from
        # optics.N_WATER. A calibration taken through water already holds the
        # port, and correcting it again would count the water twice.
        medium = str(d.get('medium', 'air')).strip().lower()
        if medium != 'air':
            return (f'{cal!r} was calibrated in {medium!r}; this node needs '
                    f'the dry lens and applies the port itself')
        # Bound to a camera profile in its own metadata (B-75). A file for
        # another lens scales every velocity by the ratio of the two.
        names = [str(a) for a in (d.get('applies_to') or ())]
        if not names:
            return f'{cal!r} names no camera (applies_to)'
        cam, prof = self._cam, self._profile
        if not any(a == cam or a == prof or a.endswith('_' + cam) for a in names):
            return f'{cal!r} describes {names}, not the {cam!r} camera'
        return ''

    def _publish_calibration_state(self) -> None:
        """Latched: 'calibrated', or 'uncalibrated: <why>'. Read by localization.

        The file is named by its basename: an operator reads this on a panel a
        few hundred pixels wide, and the whole path is in the node's log.
        """
        pub = getattr(self, '_pub_cal', None)
        if pub is not None:
            why = self._cal_problem
            if why and self._cal_path:
                why = why.replace(repr(self._cal_path), repr(os.path.basename(self._cal_path)))
            pub.publish(String(data='calibrated' if not why else f'uncalibrated: {why}'))

    # ── capture -> mailbox (callback thread, must never block) ──────────────
    def _load_intrinsics(self, width: int, height: int) -> None:
        """Scale the calibration -- or the focal parameters -- to WxH (#32)."""
        cal, f_water = self._cal_path, self._f_water
        if not self._cal_problem:
            self._cal_problem = self._aspect_problem(cal, width, height)
        if self._cal_problem:
            self._publish_calibration_state()
            self._scale_focal_params(width, height, self._cal_problem)
            return
        if cal:
            try:
                self._intr = Intrinsics.from_json(cal, width, height)
                if self._medium != 'water':
                    self._f_px = self._intr.fx
                elif self._want_refract:
                    # The intrinsics stay in air, deliberately. The lens and
                    # its distortion coefficients are AIR-SIDE properties,
                    # calibrated with the camera dry; the water is in front of
                    # the port, not inside the lens. Scaling K to f_water
                    # before undistortPoints -- which the previous code did --
                    # divides by an fx 1.44x too large, so the radial model is
                    # evaluated at 1/1.44 of the true normalised radius and
                    # applies only **45 % of the needed correction**, leaving
                    # up to 4.16 px at the frame edge. That is half an
                    # adaptive baseline of pure error, and it exists ONLY in
                    # water mode, which has never run.
                    #
                    # Correct order: undistort the LENS in air, rectify the
                    # PORT, then measure with f_ref.
                    self._refract = RefractiveRectifier(
                        self._intr.fx, self._intr.fy,
                        self._intr.cx, self._intr.cy, n=self._n_water)
                    self._f_px = self._refract.f_ref
                else:
                    # Rectification off: keep the old single-focal-length
                    # behaviour so the two paths can be A/B'd, and say what it
                    # costs rather than leaving it to be discovered.
                    # f_water is stated for FOCAL_PARAMS_WIDTH; fx is already
                    # scaled to this frame.
                    k = f_water * (float(width) / FOCAL_PARAMS_WIDTH) / self._intr.fx
                    self._intr.fx *= k
                    self._intr.fy *= k
                    self._f_px = self._intr.fx
                    self.get_logger().warning(
                        '[FLOW ] refractive_rectify=false in WATER: a single '
                        'focal length is exact only at the radius it was '
                        'fitted at (1-2.8 % anisotropic scale error), and '
                        'undistortion runs with a water-scaled K that applies '
                        '~45 % of the lens correction. Both measured.')
            except Exception as exc:
                self.get_logger().error(
                    f'[FLOW ] calibration {cal!r} unreadable ({exc}); falling '
                    f'back to a single focal length and the frame centre, '
                    f'which measured a 3 % axis asymmetry on the bench')
                # The fallback is the no-calibration path, all of it. It used
                # to leave whatever had been built before the failure -- an
                # `_intr` with no rectifier behind it -- and an `_f_px` still at
                # FOCAL_PARAMS_WIDTH, so a 640-wide stream read a focal length
                # for some other width and every velocity came out scaled by
                # the ratio. (Cloud audit, 2026-11-07.)
                self._intr = None
                self._refract = None
                self._cal_problem = f'{cal!r} failed to load ({exc})'
                self._publish_calibration_state()
                self._scale_focal_params(width, height, self._cal_problem)
        if self._intr is not None:
            self.get_logger().info(f'[FLOW ] intrinsics scaled to the first '
                                   f'frame, {width}x{height}: {self._intr}')

    @staticmethod
    def _aspect_problem(cal, width: int, height: int) -> str:
        """A calibration scales to any size of the SAME aspect ratio, or ''.

        `Intrinsics.from_json` scales x and y separately, which is right for a
        resize and silently wrong for a crop: a 1280x720 file on 640x480
        frames would stretch fy by 1.33 and no number would look odd.
        """
        import json
        try:
            with open(cal) as fh:
                d = json.load(fh)
            cw, ch = int(d.get('image_width') or 0), int(d.get('image_height') or 0)
        except Exception as exc:                         # noqa: BLE001
            return f'{cal!r} is unreadable ({exc})'
        if cw <= 0 or ch <= 0:
            return f'{cal!r} does not say what size it was taken at'
        if abs((width / height) / (cw / ch) - 1.0) > 0.01:
            return (f'{cal!r} was taken at {cw}x{ch} and the frames are '
                    f'{width}x{height}: a different aspect ratio is a crop, '
                    f'which scaling cannot undo')
        return ''

    def _scale_focal_params(self, width: int, height: int, why: str) -> None:
        """No usable calibration: the focal parameters are for FOCAL_PARAMS_WIDTH."""
        k = float(width) / FOCAL_PARAMS_WIDTH
        self._f_px *= k
        self.get_logger().warning(
            f'[FLOW ] {why}: focal parameters scaled x{k:.3f} '
            f'from {FOCAL_PARAMS_WIDTH:.0f} px wide to the {width}x{height} '
            f'frames actually arriving')

    def _admit_frame_size(self, wh) -> bool:
        """First frame: scale the intrinsics to it. Later: refuse any other size.

        Refused, not rescaled mid-run: the anchor, the baseline and every
        buffered point are in the OLD pixel units (issue #32).
        """
        if self._intr_wh is None:
            self._load_intrinsics(*wh)
            self._intr_wh = tuple(wh)
            return True
        if tuple(wh) == self._intr_wh:
            return True
        if self._n_wrong_size % 100 == 0:
            self.get_logger().error(
                f'[FLOW ] frame {wh[0]}x{wh[1]} != the {self._intr_wh[0]}x'
                f'{self._intr_wh[1]} the intrinsics were scaled for -- REFUSING '
                f'it (a mid-run resolution change). Restart flow.')
        self._n_wrong_size += 1
        return False

    def _reset_lk(self) -> None:
        self._anchor_gray = None
        self._anchor_pts = None
        self._anchor_t = None
        self._n_ok = 0
        self._n_refused = 0

    # ── inputs ──────────────────────────────────────────────────────────────
    def _on_rates(self, msg: Vector3Stamped) -> None:
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        # x=pitch, y=roll, z=yaw (rad/s). The yaw channel was published and
        # read by nothing; it is what makes the image/gyro cross-check below
        # possible without adding a sensor.
        self._rate_buf.append((t, float(msg.vector.x), float(msg.vector.y)))
        self._yaw_rate_buf.append((t, float(msg.vector.z)))

    def _set_floor(self, flat) -> None:
        """Surveyed floor points from a flat [x, y, depth, ...] list.

        A length that is not a multiple of three, or a non-positive depth, is
        refused rather than trimmed: a mis-typed survey is a wrong height.
        A single 0.0 is the declared default and means "none".
        """
        vals = [float(v) for v in (flat or [])]
        if vals == [0.0]:
            vals = []
        if len(vals) % 3:
            raise ValueError(f'pool_floor_xyz has {len(vals)} numbers; it is '
                             f'x, y, depth triples')
        pts = [tuple(vals[i:i + 3]) for i in range(0, len(vals), 3)]
        if any(not (math.isfinite(d) and d > 0.0) for _, _, d in pts):
            raise ValueError('pool_floor_xyz: every floor depth must be a '
                             'positive number of metres')
        self._floor_pts = pts
        if pts:
            self.get_logger().info(
                f'[FLOW ] floor surveyed at {len(pts)} points, '
                f'{min(p[2] for p in pts):.2f}-{max(p[2] for p in pts):.2f} m: '
                f'height follows the floor under the hull once localization '
                f'is anchored and has a prop position fix')

    def _on_loc_state(self, msg) -> None:
        """Pool position for the floor model, only once it IS a pool position.

        A heading anchor turns the frame to `pool`, but only the AXES: the
        origin stays where the filter started until a prop position fix moves
        it (`RIEKF.rotate_world_yaw`). Reading the survey at that origin would
        be a confident wrong floor, so the survey is used only when the state
        is anchored AND at least one position fix has been fused. Before then
        `_floor_depth_now` scales on the middle of the surveyed depths with
        their spread.
        """
        if not (msg.usable and msg.frame == 'pool' and msg.anchored and msg.fixes > 0
                and math.isfinite(msg.x_m) and math.isfinite(msg.y_m)):
            self._odom_xy = None
            return
        # A position with no spread cannot weigh the floor's gradient; the
        # survey's own spread is then the honest sigma, not an invented 1 m.
        if not (math.isfinite(msg.sigma_xy_m) and msg.sigma_xy_m >= 0.0):
            self._odom_xy = None
            return
        wall_now = time.time()
        captured, why = capture_monotonic(
            getattr(msg, 'header', None), max_age_s=ODOM_MAX_AGE_S)
        if why:
            self._odom_xy = None
            return
        stamp = msg.header.stamp
        source_wall = float(stamp.sec) + float(stamp.nanosec) * 1e-9
        # Match the manager's localization admission: a bounded source-clock
        # lead consumes freshness budget; it cannot mint a fresh pose at receipt.
        captured -= max(0.0, source_wall - wall_now)
        if source_wall <= getattr(self, '_odom_wall', -math.inf):
            return
        self._odom_wall = source_wall
        self._odom_xy = (float(msg.x_m), float(msg.y_m), float(msg.sigma_xy_m),
                         captured)

    def _on_state(self, msg: AratiState) -> None:
        """Depth, stamped when it was MEASURED rather than when it arrived.

        The sixth instance, in the package that owns the fix. `stamps.py`
        records four prior cases of "the clock was read at the wrong place";
        `flow_position` integrating on arrival time was the fifth. This is the
        same defect on the depth series: `_vz_down` differences these instants,
        so the host's transport jitter (sd 6.67 ms, p2p 35.12 ms, all of it
        USB/UART scheduling) went straight into a vertical speed.

        The manager now stamps `/arati/state` from the board's own clock, so
        the honest instant is on the message. `capture_monotonic` maps it into
        this process's monotonic domain and says so when it cannot.
        """
        t, why = capture_monotonic(msg.header)
        if why and not self._state_stamp_warned:
            self._state_stamp_warned = True
            self.get_logger().warning(
                f'[FLOW ] depth stamps fall back to arrival time ({why}). '
                f'vz is then differenced over arrival instants and carries the '
                f'transport jitter, which reads as vertical motion that is not '
                f'happening.')
        if not np.isnan(msg.depth_m):
            self._depth_m = float(msg.depth_m)
            # The measurement's own instant, already on this host's monotonic
            # clock: a depth's age is now minus when the board took it.
            self._depth_t = t
            self._depth_hist.append((t, self._depth_m))
            if self._dive_on:           # on the frames' clock, metres down
                self._dive_depth.append((t + time.time() - time.monotonic(), -self._depth_m))
        # NaN means the board has no heading now, so neither does this node:
        # holding the last one rotated the distance by a heading nobody had.
        self._yaw_deg = float(msg.yaw_deg) if math.isfinite(msg.yaw_deg) else None
        self._yaw_t = t  # measurement time in this host's monotonic domain

    def _on_control(self, msg: String) -> None:
        cmd = str(msg.data or '').strip().lower()
        if cmd.startswith('start'):
            lateral = cmd.endswith('lateral')
            # With no heading at the start, the whole run integrates in the
            # BODY frame (axis 0, yaw 0 throughout): mixing a heading that
            # arrives later against an axis that was never measured would
            # rotate the distance by a number nobody saw. Said, not hidden.
            self._acc_heading = self._yaw_deg is not None
            yaw = self._yaw_deg if self._acc_heading else 0.0
            if not self._acc_heading:
                self.get_logger().warn(
                    '[FLOW ] distance started with no heading: it is measured '
                    'along the BODY axis, so a turn during it is not removed')
            self._acc.start(math.radians(yaw), lateral)
            self._distance_incomplete = False
            self._distance_intervals = 0
            self._reset_lk()
            self.get_logger().info(
                f'[FLOW ] ACTIVE axis_yaw={yaw:.1f} '
                f'{"lateral" if lateral else "axial"}')
        elif cmd == 'stop':
            d = self._acc.stop()
            if getattr(self, '_distance_intervals', 0) == 0:
                self._distance_incomplete = True
            if self._distance_incomplete:
                d = math.nan
            self._publish_distance(d)
            self.get_logger().info(
                f'[FLOW ] STOPPED total={d:+.3f}m  '
                f'({self._n_ok} intervals used, {self._n_refused} refused)')

    def _on_image(self, msg: Image) -> None:
        try:
            # A mono camera's image is already what flow reads: no round trip
            # through three channels.
            frame = image_msg.to_array(
                msg, None if msg.encoding == 'mono8' else 'bgr8')
        except Exception as exc:
            self.get_logger().warning(f'[FLOW ] image decode failed: {exc!r}')
            return
        self._take(frame, msg.header)

    # -- composed intake (`direct_feed`) ------------------------------------ #
    def wants_frame(self) -> bool:
        """Every frame: the worker keeps the newest and counts the rest, and
        the speed flow can follow scales with the rate it is fed."""
        return True

    def submit_frame(self, frame_bgr, header) -> None:
        """A decoded frame from the camera in this process, by reference.

        Runs on the camera's capture thread, so it only fills the slot. The
        camera decodes a new array per frame, so holding it is safe.
        """
        self._take(frame_bgr, header)

    def _take(self, frame, header) -> None:
        # The capture stamp, never `now()`. dt is the denominator of every
        # velocity here, and re-stamping on arrival makes it the scheduler's
        # jitter rather than the shutter interval. This stack has shipped that
        # bug three times.
        t = header.stamp.sec + header.stamp.nanosec * 1e-9
        if t <= 0.0:
            # The frames' own clock: camera stamps and the gyro's are wall
            # time, so a monotonic fallback put this frame on another clock.
            t = time.time()
        with self._slot_lock:
            if self._slot is not None:
                self._dropped += 1
            self._seq += 1
            self._slot = (frame, t, self._seq)
        self._slot_evt.set()
