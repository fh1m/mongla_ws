"""Where the vehicle is: bearings, ranges, position fixes and the fused pose.

The course and the anchored heading are in dsl_heading.py.

Mixed into `AratiMission` (arati_dsl.py), which owns the client, the
node and the caches these methods read.
"""
from __future__ import annotations

import time

import rclpy

from .model_context import ClassRef

from .dsl_detections import SeeMixin

# Without CameraInfo the principal point is assumed at the image centre. The
# forward camera's sits 26 px off it, a 1.264 deg aiming bias (measured-bars,
# the forward camera entry), so a fix built from an uncalibrated bearing
# carries that much more angle error.
UNCALIBRATED_BEARING_SIGMA_DEG = 1.264


def reach_m(sigma_m: float, tolerance_m: float, scale_sigma: float) -> float:
    """How far the hull can fly on flow before its position sigma passes
    `tolerance_m`, from `sigma_m` now. Pure.

    The filter floors its horizontal sigma at
    sqrt(sigma_fix^2 + (scale_sigma x distance)^2) (B-136), and `go_to`
    stops LOST when that passes the tolerance. This is the scale term alone,
    so it is the most the hull gets: per-frame noise only shortens it. From a
    0.15 m fix at the 0.5 m default, 13.2 m.

    Invalid input is NaN, never a number (issue #311): every argument must be
    finite, `sigma_m` and `scale_sigma` non-negative, `tolerance_m` positive.
    A zero scale error never grows the sigma, so the reach is infinite.
    """
    import math
    vals = (sigma_m, tolerance_m, scale_sigma)
    if not (all(math.isfinite(float(v)) for v in vals)
            and sigma_m >= 0.0 and tolerance_m > 0.0 and scale_sigma >= 0.0):
        return float('nan')
    if sigma_m >= tolerance_m:
        return 0.0
    if scale_sigma == 0.0:
        return float('inf')
    return math.sqrt(tolerance_m ** 2 - sigma_m ** 2) / scale_sigma


class WhereMixin:
    # In-water horizontal FOV per camera, used ONLY when that camera has not
    # published a calibrated CameraInfo. Derived from the committed calibration
    # files through the flat port (`optics.fov_air_to_water`):
    #   downward  Microdia global shutter, fx 1027.87 @1280: 63.8 air -> 46.7 water
    #   forward   DECXIN AR0234 at 1280x720, which is a centre CROP of the
    #             1920-wide sensor (measured on Kutum 2026-12-03, scale 1.000):
    #             fx 1366.7 from the vendor's 4.1 mm lens and 3.0 um pixels,
    #             50.2 air -> 37.1 water. A vendor focal, not a calibration:
    #             replace it when the pair is calibrated.
    # Per camera, never one shared value: the lenses differ, and the downward
    # camera's 46.7 applied to the forward one reads every range 17 % long and
    # every bearing 13 % short, with nothing logging a fault.
    HFOV_WATER_DEG_BY_CAMERA = {'forward': 37.1, 'downward': 46.7}
    UNCALIBRATED_BEARING_SIGMA_DEG = UNCALIBRATED_BEARING_SIGMA_DEG

    def _optics(self, camera):
        """(fx, fy, cx, cy, width, height) in AIR from CameraInfo, or None."""
        ks = getattr(self, '_cam_k', None)
        sizes = getattr(self, '_img_size', None)
        if not isinstance(ks, dict) or not isinstance(sizes, dict):
            return None
        k, wh = ks.get(camera), sizes.get(camera)
        if not k or not wh or not wh[0]:
            return None
        return (*k, float(wh[0]), float(wh[1]))

    def _fov_optics(self, camera):
        """(fx, fy, cx, cy, width, height) in AIR from the camera's measured FOV.

        The stand-in for CameraInfo before it arrives (start-up, a replay with
        no camera_info): the focal of the committed calibration, square pixels
        and the principal point at the centre. What it cannot know is where the
        principal point really is, which `UNCALIBRATED_BEARING_SIGMA_DEG` and
        `floor_range`'s refusal account for.
        """
        import math as _math
        from arati_vision.optics import fov_water_to_air
        sizes = getattr(self, '_img_size', None)
        wh = sizes.get(camera) if isinstance(sizes, dict) else None
        w, h = (float(wh[0]), float(wh[1])) if wh and wh[0] else (640.0, 480.0)
        table = WhereMixin.HFOV_WATER_DEG_BY_CAMERA
        hfov_air = fov_water_to_air(float(table.get(str(camera), table['forward'])))
        fx = (w / 2.0) / _math.tan(_math.radians(hfov_air / 2.0))
        return fx, fx, w / 2.0, h / 2.0, w, h

    def _water_camera(self, camera):
        """(rectifier, K_rect) for `camera`: its live CameraInfo, else its FOV.

        A flat port has no single focal length. The in-water focal grows with
        field angle (forward camera at 640 px: ~567 px at the centre, ~634 at the
        edge), so ANY one focal -- the old shared 46.7 deg (Snell), or a per-camera FOV --
        is wrong by up to ~12 % somewhere in the frame. Rectified pixels ARE a
        pinhole at `K_rect`, which is the model `lock_node` and `pnp_node` use;
        the DSL now uses the same one instead of a second copy. Without
        CameraInfo the same port model runs on `_fov_optics`, so only the
        principal point is a guess, never the refraction (B-108).
        """
        o = WhereMixin._optics(self, camera) or WhereMixin._fov_optics(self, camera)
        from arati_vision.optics import rectifier_for
        fx, fy, cx, cy, _w, _h = o
        medium = getattr(self, 'medium', 'water')
        medium = medium if isinstance(medium, str) else 'water'
        D = (getattr(self, '_cam_d', None) or {}).get(camera)
        rect, K_rect, _note = rectifier_for(
            [[fx, 0.0, cx], [0.0, fy, cy], [0.0, 0.0, 1.0]], medium, D)
        if rect is None:                # air, no lens model: K is the pinhole
            class _Identity:
                @staticmethod
                def rectify(pts):
                    return pts
            rect = _Identity()
        return rect, K_rect

    def _calibrated(self, camera) -> bool:
        """True when `camera`'s optics come from a live CameraInfo."""
        return WhereMixin._optics(self, camera) is not None

    def hfov_water_deg(self, camera: str | None = None) -> float:
        """In-water horizontal FOV of `camera`: its live calibration, else its fallback."""
        import math as _math
        from arati_vision.optics import fov_air_to_water
        cam = camera or getattr(self, 'camera', 'forward')
        o = WhereMixin._optics(self, cam)
        if o is not None:
            fx, _fy, _cx, _cy, w, _h = o
            return fov_air_to_water(2.0 * _math.degrees(_math.atan(w / 2.0 / fx)))
        return float(WhereMixin.HFOV_WATER_DEG_BY_CAMERA.get(
            str(cam), WhereMixin.HFOV_WATER_DEG_BY_CAMERA['forward']))

    def _box_row(self, prop_class, camera, default):
        """Image row of the box `where_offset` read -- the largest one."""
        name = str(getattr(prop_class, 'class_name', prop_class)).strip().lower()
        boxes = [r for r in self._records(camera, 1.0) if r[0] == name]
        if not boxes:
            return float(default)
        return float(max(boxes, key=lambda r: r[3] * r[4])[2])

    def bearing_to(self, prop_class: str, *, camera: str | None = None,
                   hfov_deg: float | None = None) -> float | None:
        """Bearing from the hull to a visible prop, in WORLD terms. None if unseen.

        Pixel to angle, then relative to absolute through the anchored
        heading. The box centre is unprojected in full -- lens off, then the
        port, then the pinhole at `K_rect` (issue #24) -- from the live
        CameraInfo, or before it arrives from the camera's FOV with the
        principal point at the centre (B-108). Only an explicit `hfov_deg`
        takes the linear FOV reading of `where_offset`.

        Unanchored, the number returned is relative to boot, so a fix built
        from it is in a rotated frame. `fix_position` says so rather than
        letting the frames silently mix.
        """
        off = self.where_offset(prop_class, camera=camera)
        if off is None:
            return None
        cam = camera or getattr(self, 'camera', 'forward')
        wc = None if hfov_deg is not None else WhereMixin._water_camera(self, cam)
        if wc is not None:
            import math as _math
            rect, K_rect = wc
            w = (WhereMixin._optics(self, cam) or WhereMixin._fov_optics(self, cam))[4]
            u = (float(off) + 1.0) * w / 2.0
            # The box's own row, not the principal row (issue #24). Lens and
            # port are both RADIAL, so where a point lands horizontally depends
            # on how far it is from the centre in BOTH axes. Reading every box
            # on row cy undid them for a point that was not there.
            v = WhereMixin._box_row(self, prop_class, cam, K_rect[1][2])
            name = str(getattr(prop_class, 'class_name', prop_class)).strip().lower()
            boxes = [r for r in self._records(cam, 1.0) if r[0] == name]
            if boxes:
                big = max(boxes, key=lambda r: float(r[3]))
                edges = rect.rectify([[big[1] - big[3] / 2.0, big[2]],
                                      [big[1] + big[3] / 2.0, big[2]]])
                # Rectify first, then take the midpoint. Refraction is
                # nonlinear: rectifying the raw box centre bends the bearing
                # away from the centre whose width supplies range_to().
                u_r = 0.5 * (float(edges[0][0]) + float(edges[1][0]))
            else:
                u_r = float(rect.rectify([[u, v]])[0][0])
            # Azimuth of a pinhole ray is atan(x/f) whatever its height.
            rel = _math.degrees(_math.atan((u_r - K_rect[0][2]) / K_rect[0][0]))
            # The heading of that frame, not of now (issue #37): mid-turn
            # the detection is a detector latency old, and the hull has
            # turned since by yaw_rate x latency.
            then = self.absolute_heading() - SeeMixin._turned_since(self, cam)
            return (then + rel) % 360.0
        half = float(hfov_deg if hfov_deg is not None
                     else WhereMixin.hfov_water_deg(self, camera)) / 2.0
        return (self.absolute_heading() + float(off) * half) % 360.0

    def fix_position(self, *, props: list | None = None,
                     camera: str | None = None) -> object:
        """Where we are in the pool, from bearings to props we can see.

        The course is the landmark field. A team that could not localise
        underwater added obstacles to their pool to make features, and wrote
        the approach off because a venue will not let you. That is backwards:
        the competition course is the densest set of surveyed, known-size,
        already-detected objects we will ever operate in. The thing they had to
        fake is what the venue hands us.

        Needs a loaded course for the positions, two visible props whose
        positions were measured, and enough angle between them. Returns a
        `Fix` whose `ok` is False with a stated reason -- a thin geometry is
        refused rather than reported with a big residual, because two nearly
        parallel sight lines still cross, just far away and wrongly.
        """
        import dataclasses as _dc

        from arati_localization.resection import Fix, fix_from_bearings

        course = getattr(self, '_course', None)
        if course is None:
            return Fix(False, reason='no course loaded: call use_course(<name>)')
        if getattr(self, '_heading_offset', None) is None:
            return Fix(False, reason='heading is not anchored, so bearings are '
                                     'relative to boot and a fix would be in a '
                                     'rotated frame. anchor_on(<prop>) first.')
        positions, sightings = {}, {}
        for name, prop in course.props.items():
            if props is not None and name not in props:
                continue
            if not prop.has_position:
                continue
            cls = prop.detect_class or name
            bearing = self.bearing_to(cls, camera=camera)
            if bearing is None or not WhereMixin._whole(self, cls, camera or self.camera):
                continue        # cut off by the side, its middle is not the prop's
            positions[name] = (float(prop.x_m), float(prop.y_m))
            sightings[name] = bearing
        got = fix_from_bearings(sightings, positions)
        if got.ok:
            # The bearings cross at the lens.
            x, y, mount = WhereMixin._hull_from_lens(self, camera or self.camera, got.x_m, got.y_m)
            got = _dc.replace(got, x_m=x, y_m=y)
            # Feed the filter, not just the log: `update_position` is the only
            # thing that bounds horizontal drift, and this fix is its only
            # source. Best-effort: a missing localization node must not fail a
            # mission step.
            self._publish_fix(got.x_m, got.y_m, sigma=mount or None,
                              camera=camera or self.camera)
            self.log.info(
                f'[FIX  ] pool position ({got.x_m:+.2f}, {got.y_m:+.2f}) m from '
                f'{got.used} props, residual {got.residual_m:.3f} m, '
                f'spread {got.separation_deg:.0f} deg')
        else:
            self.log.warning(f'[FIX  ] no position fix: {got.reason}')
        return got

    def pose(self, *, timeout: float = 2.0, any_frame: bool = False):
        """Where the filter thinks we are: `(x_m, y_m, depth_m, yaw_deg)` or None.

        The mission-facing read of `/arati/odom`. None when the localization
        node is not running, has not published yet, or -- the part that
        matters -- when its answer is not yet in the POOL frame.

            here = arati.pose()
            if here and here[0] > 4.0:
                arati.turn(180)

        A position can exist and be wrong in two ways, and neither looks any
        different from a good reading at this interface. pose() returns None
        for the first only:

          * before the heading is anchored the estimate is in the board's boot
            frame, so comparing it against a course coordinate is a comparison
            in a rotated frame. The node says so in `header.frame_id` -- it
            publishes `odom` until an anchor arrives and `pool` after -- and
            this reads that field rather than trusting the numbers.
          * with no velocity aiding the position runs away. pose() does NOT
            catch this one: it checks freshness and frame only, never the
            filter's quality. A mission that steers on a position reads
            `localization()` and its `usable` flag instead. Measured on the
            vehicle with flow absent and ZUPT off: 635 m in 95 s, while the
            node published a healthy-looking pose at 10 Hz throughout. The
            node warns in ITS log; a mission holding a bare tuple cannot hear
            that, which is this repo's recurring defect with the roles
            reversed -- an honest producer and a deaf consumer.

        Returning None rather than a tuple is the same rule already applied to
        a NaN yaw in `_effective_yaw_deg`: absence is safe, a plausible wrong
        number is not.

        `any_frame=True` returns the unanchored reading anyway, for a
        diagnostic that genuinely wants to watch the filter converge. It is
        opt-in precisely so it cannot be the thing a mission does by accident.

        And None when the estimate has stopped moving: the localiser gone (it
        restarts three times, then stays down), or its inputs gone. The node
        publishes on a timer whether or not anything arrives, so the age runs
        from the last time the STAMP moved, under the same bound the lock's
        loop closure uses (`ODOM_MAX_AGE_S`). Without it the last pose ever
        received was returned for the rest of the run.

        Pairs with `fix_position()` / `fix_from_prop()`, which push a resected
        position INTO the filter; this reads the fused result back out.
        """
        import math
        if not self._odom_fresh(timeout):
            return None
        frame = str(self._odom.header.frame_id)
        if frame != 'pool' and not any_frame:
            if not self._pose_frame_warned:
                self._pose_frame_warned = True
                self.log.warning(
                    f'[LOCAL] pose() withheld: the filter is publishing in '
                    f'{frame!r}, not the pool frame. anchor_on(<prop>) makes '
                    f'it absolute. (pose(any_frame=True) to read it anyway.)')
            return None
        p = self._odom.pose.pose.position
        q = self._odom.pose.pose.orientation
        yaw = math.degrees(math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                                      1.0 - 2.0 * (q.y * q.y + q.z * q.z)))
        # /arati/odom is NED: z is +depth, and this API returns depth negative.
        return (float(p.x), float(p.y), -float(p.z), yaw)

    def _odom_fresh(self, timeout: float) -> bool:
        """True when `self._odom` is a live estimate, waiting up to `timeout`.

        Pumps the executor every call, so a newer message waiting in the queue
        replaces the cached one before anything reads it.
        """
        import time as _t
        from nav_msgs.msg import Odometry
        from arati_localization.localization_publish import ODOM_MAX_AGE_S
        node = self.client.node
        if self._odom_sub is None:
            self._odom_moved = None

            def _keep(msg):
                st = msg.header.stamp
                stamp = (int(st.sec), int(st.nanosec))
                if self._odom is None or stamp != getattr(self, '_odom_stamp', None):
                    self._odom_stamp = stamp
                    self._odom_moved = _t.monotonic()
                self._odom = msg
            self._odom_sub = node.create_subscription(
                Odometry, '/arati/odom', _keep, 10)

        def fresh():
            moved = getattr(self, '_odom_moved', None)
            return (self._odom is not None and moved is not None
                    and _t.monotonic() - moved <= ODOM_MAX_AGE_S)

        # Pump rather than sleep: the mission thread owns this executor, so a
        # bare sleep here would spin the clock and receive nothing.
        rclpy.spin_once(node, timeout_sec=0.0)
        deadline = _t.monotonic() + float(timeout)
        while not fresh() and _t.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
        return fresh()

    def localization(self, *, timeout: float = 1.0):
        """The localization state, or None when the localiser is not publishing.

            s = arati.localization()
            if s is None or not s.usable:
                log(f'localization not usable: {s.reason if s else "not running"}')

        The fields are `LocalizationState`'s: `usable` and `reason` answer "can
        I steer on it"; `x_m`, `y_m`, `depth_m`, `yaw_deg` in `frame`;
        `sigma_xy_m`; `aiding`; `motion`; the input ages and counts. Read
        straight from the topic (no action goal), fresh by arrival under
        `ODOM_MAX_AGE_S`: a localiser that stopped reads None, not its last word.
        """
        import time as _t
        from arati_interfaces.msg import LocalizationState
        from arati_localization.localization_publish import ODOM_MAX_AGE_S
        node = self.client.node
        if getattr(self, '_loc_sub', None) is None:
            self._loc, self._loc_rx = None, 0.0

            def _keep(msg):
                self._loc, self._loc_rx = msg, _t.monotonic()
            self._loc_sub = node.create_subscription(
                LocalizationState, '/arati/localization/state', _keep, 10)

        def fresh():
            return (self._loc is not None
                    and _t.monotonic() - self._loc_rx <= ODOM_MAX_AGE_S)
        rclpy.spin_once(node, timeout_sec=0.0)
        deadline = _t.monotonic() + float(timeout)
        while not fresh() and _t.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
        return self._loc if fresh() else None

    def travel(self, *, timeout: float = 1.0):
        """How far and how fast, by the downward camera; None when nobody publishes it.

            start = arati.travel()
            arati.move_distance(target=2.0)
            leg = arati.travel().since(start)       # None if the path restarted between
            log(f'{leg.forward_m:.2f} m forward, {leg.right_m:.2f} m right')

        A `flow_path.Travel`: `vx_mps` and `vy_mps` are the camera's speed now
        (forward, right), `board_vx_mps` and `board_vy_mps` the board's own model;
        `measuring` says whether the camera sees the floor now. A leg with
        `blind_s` over 0 means that not all of it was measured. Waits for a reading made after the call.
        """
        from arati_control.flow_path import Travel
        node = self.client.node
        self._follow_path()
        asked, deadline = time.time(), time.monotonic() + float(timeout)
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
            got = self._travel_msg
            if got is not None and got['t'] >= asked:
                return Travel.of(got, got.get('board'))
        return None

    def _follow_path(self) -> None:
        """Subscribe to the downward camera's path (idempotent)."""
        if getattr(self, '_travel_sub', None) is not None:
            return
        import json
        from collections import deque
        from std_msgs.msg import String
        self._travel_msg, self._travel_hist = None, deque(maxlen=40)

        def _keep(msg):
            self._travel_msg = json.loads(msg.data)
            self._travel_hist.append(self._travel_msg)
        self._travel_sub = self.client.node.create_subscription(
            String, '/arati/flow_path/status', _keep, 10)

    def travel_at(self, t: float | None = None):
        """`travel()` as it was nearest to the time `t`, or the newest, without waiting for one."""
        from arati_control.flow_path import Travel
        self._follow_path()
        got = (self._travel_msg if t is None else
               min(self._travel_hist, key=lambda g: abs(g['t'] - t), default=None))
        return Travel.of(got) if got else None

    def follow(self, way, *, speed: float = 0.3, seconds: float = 120.0, depth: float | None = None, bow: str = 'along',
               avoid: bool = False) -> bool:
        """Swim a line, one smooth curve through its points. True when it was swum to its end.

            arati.follow('warmup')                            a way drawn on the pool map and kept by that name; 'drawn' is the last one
            arati.follow([(3, 0), (5, 2), (8, 2)])            metres ahead and to the right of where the hull is now
            arati.follow([(3, 0, -1.5), (5, 2)], speed=0.2)   and a depth, negative below the surface

        A point is `(ahead, right, depth, heading, speed)`; the last three may be left out or None. `depth`: for the whole line.
        `bow`: 'along' the line, 'hold' (the way it points now) or 'points' (each point's heading, degrees from now, + right).
        The line is swum as it was drawn; `avoid=True` goes round what must not be touched (`keep_clear`).
        """
        from arati_control import line

        from .client import MoveFailed, MoveRejected
        if not isinstance(way, str):
            way = line.text(line.parse(way))            # a wrong point is the mission's mistake: said before anything is sent
        given = {} if depth is None else {'target': float(depth)}
        try:
            self._send('follow', way=way, speed_mps=float(speed), timeout=float(seconds), bow=str(bow), avoid=bool(avoid), **given)
            return True
        except (MoveFailed, MoveRejected) as exc:
            if getattr(exc, 'code_name', '') in ('ABORTED', 'PREEMPTED'):
                raise
            self.log.warning(f'[LINE ] not swum to its end: {exc}')
            return False

    def go_to(self, x_m: float, y_m: float, *, tolerance: float = 0.5,
              duration: float = 60.0, gain: float = 30.0, keep_mode: bool = False):
        """Drive to pool point (x_m, y_m) on the localization estimate.

        Returns the Move result: `.success` is arrived, `.final_value` the
        metres left. Refused before any thrust when localization is not usable
        or its position is not known to within `tolerance` -- anchor first,
        and fix position from a prop if the sigma has grown.

        Plan a fix every ~10 m: the sigma grows with distance since the last
        one (`reach_m`), and a leg longer than the reach starts and then stops
        LOST partway. That is warned here, before any thrust, not refused: a
        fix taken on the way resets it.
        """
        import math
        from arati_localization.inekf import FLOW_SCALE_SIGMA
        here = self.localization(timeout=0.0)
        if here is not None and here.usable and math.isfinite(here.x_m):
            leg = math.hypot(float(x_m) - here.x_m, float(y_m) - here.y_m)
            reach = reach_m(here.sigma_xy_m, float(tolerance), FLOW_SCALE_SIGMA)
            if math.isfinite(reach) and leg > reach:
                self.log.warning(
                    f'[LOCAL] go_to: a {leg:.1f} m leg from sigma '
                    f'{here.sigma_xy_m:.2f} m reaches at most {reach:.1f} m '
                    f'before the {float(tolerance):.2f} m tolerance stops it '
                    f'LOST; fix position from a prop on the way')
        from .client import MoveFailed
        try:
            return self._send('go_to', x_m=float(x_m), y_m=float(y_m),
                              tolerance_m=float(tolerance),
                              duration=float(duration), gain=float(gain),
                              keep_mode=bool(keep_mode))
        except MoveFailed as exc:
            # Not arriving is an answer a mission acts on (B-183). An abort, a refusal
            # or no result at all is not: a mission must not fly on past those.
            if exc.result is None or exc.code_name not in ('FAILED', 'TIMEOUT'):
                raise
            return exc.result

    def go_to_prop(self, prop: str, *, standoff: float = 1.0,
                   tolerance: float = 0.5, duration: float = 60.0,
                   gain: float = 30.0):
        """Drive to `standoff` metres short of a course prop, along the line
        from here. Refuses a prop with no position (`position_of` raises) and
        needs a usable estimate for "here"; returns the Move result, or None
        when either is missing (logged).
        """
        import math
        course = getattr(self, '_course', None)
        if course is None:
            self.log.warning('[LOCAL] go_to_prop: use_course(<name>) first')
            return None
        try:
            px, py = course.position_of(prop)
        except (KeyError, ValueError) as exc:
            self.log.warning(f'[LOCAL] go_to_prop({prop!r}): {exc}')
            return None
        here = self.localization()
        if here is None or not here.usable:
            self.log.warning(f'[LOCAL] go_to_prop({prop!r}): localization not '
                             f'usable: {here.reason if here else "not running"}')
            return None
        dx, dy = px - here.x_m, py - here.y_m
        d = math.hypot(dx, dy)
        k = max(d - float(standoff), 0.0) / d if d > 0.0 else 0.0
        return self.go_to(here.x_m + k * dx, here.y_m + k * dy,
                          tolerance=tolerance, duration=duration, gain=gain)

    def motion(self, *, timeout: float = 1.0):
        """Is the hull moving the way it is being told to?

        `'ok'` | `'blocked'` | `'unknown'`, or None when localization is not
        running. `'blocked'` means thrust is commanded and the floor is not
        moving: against a prop, snagged, or a thruster is dead.

            arati.vision.move('gate', fwd=80)
            if arati.motion() == 'blocked':
                arati.move_back(duration=2)

        A timed move reports success whether or not the hull went anywhere.
        This is the only reading that can tell them apart without a detection.
        `'unknown'` is common and honest: no flow, no learned model, or a board
        primitive running (the host does not know its demand). Treat unknown as
        "no evidence", never as "ok".

        The topic is latched and published on change, so the last word of a
        localiser that has since died would read forever. The answer is given
        only while `/arati/odom` is live (`pose()`'s freshness rule).
        """
        import time as _t
        from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
        from std_msgs.msg import String
        node = self.client.node
        if getattr(self, '_motion_sub', None) is None:
            self._motion = None

            def _keep(msg):
                self._motion = str(msg.data)
            latched = QoSProfile(depth=1, reliability=QoSReliabilityPolicy.RELIABLE,
                                 durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
            self._motion_sub = node.create_subscription(
                String, '/arati/localization/motion', _keep, latched)
        deadline = _t.monotonic() + float(timeout)
        while self._motion is None and _t.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
        # Pump once more so a change since the last call is seen.
        rclpy.spin_once(node, timeout_sec=0.0)
        if self._motion is None or not self._odom_fresh(timeout):
            return None
        return self._motion

    def floor_height(self, *, max_age_s: float = 1.0, timeout: float = 1.0):
        """Height above the floor in metres, from the floor's own tiles, or None.

        Measured by the downward camera off the tile grating (`tile_m` must be
        set for the venue), NOT depth minus a typed pool depth. None when no
        tiles are visible or the last reading is older than `max_age_s`:
        a stale height reads as a fresh one to every comparison.

            h = arati.floor_height()
            if h is None:
                ...                     # no tiles in view: do not guess
            elif h < 0.6:
                ...                     # too close to the floor for the drop
        """
        import time as _t
        from sensor_msgs.msg import Range
        node = self.client.node
        if getattr(self, '_floor_h_sub', None) is None:
            self._floor_h = None

            def _keep(msg):
                self._floor_h = (float(msg.range), _t.monotonic())
            self._floor_h_sub = node.create_subscription(
                Range, '/arati/vision/downward/floor_height', _keep, 10)
        deadline = _t.monotonic() + float(timeout)
        while self._floor_h is None and _t.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
        rclpy.spin_once(node, timeout_sec=0.0)
        if self._floor_h is None:
            return None
        h, rx = self._floor_h
        # Monotonic on both sides: a wall-clock step back made an old reading
        # look fresh (issue #312).
        return h if _t.monotonic() - rx <= float(max_age_s) else None

    def flare_order(self, *, timeout: float = 0.0, max_age_s: float = 3.0):
        """The flare order the operator sent over LoRa this mission, or None.

        Returns a tuple of colour names, e.g. ('red', 'blue', 'yellow'). Blocks up to
        `timeout` seconds for one to arrive (0 = just look). None when no order has been
        received, when the manager stopped republishing it more than `max_age_s` ago,
        or when the board latched it BEFORE this mission started -- a practice order
        still in the board's RAM must never stand in for this run's.

            order = arati.flare_order(timeout=45.0)   # hold at the listen station
            if order is None:
                ...                                    # no order: bump all, earn 20 each
        """
        import json
        import time as _t
        from std_msgs.msg import String
        from rclpy.qos import QoSProfile, DurabilityPolicy
        node = self.client.node
        if getattr(self, '_flare_sub', None) is None:
            self._flare = None

            def _keep(msg):
                try:
                    d = json.loads(msg.data)
                    self._flare = (tuple(d['colours']), float(d['latched_at']), _t.time())
                except (ValueError, KeyError, TypeError):
                    pass
            self._flare_sub = node.create_subscription(
                String, '/arati/flare_order', _keep,
                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

        def _current():
            if self._flare is None:
                return None
            colours, latched_at, rx = self._flare
            if latched_at < self._mission_start_wall or _t.time() - rx > float(max_age_s):
                return None
            return colours

        deadline = _t.monotonic() + float(timeout)
        rclpy.spin_once(node, timeout_sec=0.0)
        while _current() is None and _t.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
        return _current()

    def _cut_off(self, camera: str, box) -> bool:
        """Whether a box runs out of the side of the picture, so its width and its middle are
        the picture's and not the prop's. False when the picture's size is unknown."""
        from arati_control.motion_vision.control import EDGE_MARGIN     # in half-widths
        from arati_vision.box_place import cut_off
        width = float((getattr(self, '_img_size', None) or {}).get(camera, (0.0,))[0])
        return cut_off(box[1], box[3], width, EDGE_MARGIN)

    def _whole(self, prop_class: str, camera: str) -> bool:
        """Whether the prop's largest box is all in the picture (True when none is known)."""
        boxes = [r for r in self._records(camera, 1.0) if r[0] == str(prop_class).strip().lower()]
        return not boxes or not WhereMixin._cut_off(self, camera, max(boxes, key=lambda r: float(r[3])))

    def range_to(self, prop_class: str, *, camera: str | None = None,
                 stale_after: float = 1.0, width_m: float | None = None):
        """Horizontal radial metres to a visible prop, or None, and its sigma.

        `width_m` is the prop's real width when `target_geometry` has none.

        Returns `(range_m, sigma_m)`, from the prop's real width and height (`target_geometry`)
        and its box in pixels, each weighted by how well it reads (`arati_vision.box_place`).
        For the level forward camera this
        axial depth becomes horizontal range `r = Z * sqrt(1 + (X/Z)^2)`.
        A face turned away is narrower, not shorter: the height carries it. None for a prop
        cut off by the side of the picture: its box is narrower than the prop,
        so it would read as further away than it is.

        The sigma grows with the square of the range where the pixels run out, so a far
        reading weighs less than a near one in the filter that takes it.
        """
        from arati_vision.target_geometry import width_for

        if isinstance(prop_class, ClassRef):
            prop_class = prop_class.class_name
        real_w = float(width_m) if width_m else width_for(str(prop_class))
        if not real_w > 0.0:          # NaN: no committed width
            return None
        cam = camera or self.camera
        if cam != 'forward':
            # A downward optical axis measures height, not horizontal range.
            # No measured camera-to-pool attitude is available on this path.
            return None
        self._subscribe_detections(cam)
        self._pump_detections(cam)
        target = str(prop_class).strip().lower()
        boxes = [r for r in self._records(cam, stale_after) if r[0] == target]
        if not boxes:
            return None
        # The LARGEST box, not the most confident -- size is what the range is
        # read off, and a small confident box is a worse range than a large
        # doubtful one. Same rule as `identity.pick_structure`.
        got = WhereMixin._box_place(self, cam, max(boxes, key=lambda r: float(r[3])), real_w)
        return got[:2] if got else None

    def _box_place(self, cam: str, big, real_w: float):
        """`(range_m, sigma_m, degrees right of the lens)` of one box, or None."""
        # Without CameraInfo the same model runs on the FOV focal (B-108): the guessed principal
        # point moves a box's field angle, not its size, so the range keeps its sigma and the
        # bearing pays (`fix_from_prop`).
        import math as _math
        from arati_vision.box_place import box_place
        from arati_vision.target_geometry import height_for
        if WhereMixin._cut_off(self, cam, big):
            return None
        size = (getattr(self, '_img_size', None) or {}).get(cam) or (0.0, 0.0)
        got = box_place(*WhereMixin._water_camera(self, cam), big[1:5], real_w, height_for(big[0]), float(size[1]))
        return got and (got.range_m, got.sd_m, _math.degrees(got.bearing))

    def floor_range(self, target: str, *, plane_below_m: float, pitch_deg: float,
                    camera: str | None = None,
                    plane_sigma_m: float = 0.0, stale_after: float = 1.0):
        """Metres to a target standing on (or hanging from) a known plane.

        Returns `(range_m, sigma_m)` like `range_to`, or None. Needs NO prop
        width: the ray through the box's foot meets the floor at one point.
        `plane_below_m` = floor depth under the target minus the camera's
        depth (positive); pass a negative value for a surface-hung target and
        its TOP edge is used instead. Use when `range_to` has nothing to say --
        unknown width, or a box cut by the frame side -- and take whichever
        sigma is smaller when both answer. Detail and failure modes:
        `arati_localization.floor_plane`.

        Both geometry arguments are required, on purpose. Pitch is the
        dominant error term (17 cm per degree at h 1 m, R 3 m), and the bench
        hull read +1.77 deg nose-up, so a silent level-camera default would be
        a ~30 cm bias no test sees. `pitch_deg` is the optical axis BELOW
        horizontal: mount pitch minus the hull's nose-up pitch (forward camera
        on a hull pitched 1.77 deg nose-up: `pitch_deg=-1.77`).

        SIGNS. Depths here are negative below the surface, and getting the
        subtraction backwards yields a NEGATIVE plane, which is read as a
        surface-hung target -- a confident wrong answer, not a refusal:

            hull = arati.pose()[2]                   # e.g. -0.60
            plane_below_m = abs(-1.60) - abs(hull)    # floor 1.60 m -> 1.00

        It needs the camera's CameraInfo and returns None without it: the
        principal row is a pitch offset (6 deg on the forward camera), and a
        centred guess would be a confident metre wrong at 3 m.

        A box touching the frame edge on the side we read is REFUSED: the
        foot is outside the image and the box edge is not the foot, which would
        return a confident range to the frame border.
        """
        from arati_localization.floor_plane import intersect

        if isinstance(target, ClassRef):
            target = target.class_name
        cam = camera or self.camera
        self._subscribe_detections(cam)
        self._pump_detections(cam)
        name = str(target).strip().lower()
        boxes = [r for r in self._records(cam, stale_after) if r[0] == name]
        if not boxes:
            return None
        _, cx, cy, w, h, _ = max(boxes, key=lambda r: r[3] * r[4])
        img_w, img_h = self._img_size.get(cam, (0.0, 0.0))
        img_w, img_h = (img_w or 640.0), (img_h or 480.0)
        v = cy + h / 2.0 if plane_below_m > 0.0 else cy - h / 2.0
        if v >= img_h - 2.0 or v <= 2.0:
            return None
        # The foot through the port, then the pinhole at K_rect -- which also
        # carries the calibrated principal point: the forward camera's cy sits
        # 70 px above centre at 720 p, ~6 deg of pitch, about a metre at 3 m.
        # That is why no calibration is a refusal here, not a centred guess.
        if not WhereMixin._calibrated(self, cam):
            self.log.warning(f'[RANGE] floor_range({name!r}): {cam} has no CameraInfo, '
                             f'so its principal row is unknown; no range')
            return None
        rect, K_rect = WhereMixin._water_camera(self, cam)
        cx, v = (float(x) for x in rect.rectify([[cx, v]])[0])
        f_px, fy_px = float(K_rect[0][0]), float(K_rect[1][1])
        pcx, pcy = float(K_rect[0][2]), float(K_rect[1][2])
        hit = intersect(cx, v, fx=f_px, fy=fy_px, cx=pcx, cy=pcy,
                        plane_below_m=float(plane_below_m),
                        pitch_deg=float(pitch_deg),
                        plane_sigma_m=float(plane_sigma_m))
        return None if hit is None else (hit.range_m, hit.sigma_m)

    # Half the hull's 0.702 m: as far as a lens can be from the middle.
    UNMEASURED_LENS_SIGMA_M = 0.35

    def _lens_on_hull(self, camera: str):
        """`(ahead, right, sigma)` of a camera from the hull's reference point, metres.
        sigma is 0 when `frames.yaml` has the mount, else what not knowing it costs."""
        from arati_localization import frames
        at = getattr(frames.load(), f'{camera}_cam', None)
        return (at[0], at[1], 0.0) if at else (0.0, 0.0, WhereMixin.UNMEASURED_LENS_SIGMA_M)

    def _hull_from_lens(self, camera: str, x: float, y: float):
        """`(x, y, sigma)` of the hull whose lens is at pool `(x, y)`: the filter wants the
        hull, and a camera only ever measures from its own lens."""
        import math
        ahead, right, sigma = WhereMixin._lens_on_hull(self, camera)
        yaw = math.radians(self.absolute_heading() - SeeMixin._turned_since(self, camera))
        s, k = math.sin(yaw), math.cos(yaw)
        return x - ahead * k + right * s, y - ahead * s - right * k, sigma

    def _heading_sigma(self) -> float:
        """The filter's own one-sigma on heading, radians; 0 when it is not running."""
        import math
        if not self._odom_fresh(0.2):
            return 0.0
        return math.sqrt(max(float(self._odom.pose.covariance[35]), 0.0))

    def fix_from_prop(self, prop: str, *, camera: str | None = None):
        """Pool position from ONE surveyed prop: range and bearing together.

        This is the DVL we do not have. `fix_position()` needs TWO props
        with 12 degrees between them, because bearings alone cannot fix a
        range -- and two props are visible together far less often than one.
        Adding the range collapses that requirement: a single prop of known
        width at a surveyed position pins the hull completely.

        Everything it needs already existed separately and was never combined:
        the surveyed position from the course map, the absolute bearing from
        the anchored heading, and the range from the width table. The
        arithmetic is one line; the capability is the difference between
        localising when the course cooperates and localising whenever anything
        is in view.

        Returns a `Fix`. Publishes to the filter on success, with the
        range-derived sigma rather than a constant.
        """
        import math as _m
        from arati_localization.resection import Fix

        course = getattr(self, '_course', None)
        if course is None:
            return Fix(False, reason='no course loaded: call use_course(<name>)')
        if getattr(self, '_heading_offset', None) is None:
            return Fix(False, reason='heading is not anchored, so the bearing '
                                     'is relative to boot and the fix would be '
                                     'in a rotated frame. anchor_on(<prop>) first.')
        p = course.props.get(prop)
        if p is None:
            return Fix(False, reason=f'{prop!r} is not in course {course.name!r}')
        if not p.has_position:
            return Fix(False, reason=f'{prop!r} has no measured position; a '
                                     f'prop we cannot place cannot place us')
        cls = p.detect_class or prop
        yaw_sigma = WhereMixin._heading_sigma(self)
        bearing = self.bearing_to(cls, camera=camera)
        if bearing is None:
            return Fix(False, reason=f'{cls!r} is not visible right now')
        got = self.range_to(cls, camera=camera)
        if got is None:
            return Fix(False, reason=f'no range to {cls!r}: no width for it, or the side of the '
                                     f'picture cuts it off')
        rng, sigma = got
        cam = camera or self.camera
        note = ''
        if not WhereMixin._calibrated(self, cam):
            # The bearing rests on a centred principal point: its bias, at
            # this range, is a position error across the line of sight.
            across = rng * _m.radians(WhereMixin.UNCALIBRATED_BEARING_SIGMA_DEG)
            sigma = _m.hypot(sigma, across)
            note = ', uncalibrated: no CameraInfo'
        # The lens sits one range BACK along the bearing from the prop, and the hull behind it.
        # A heading error swings that whole line, so it costs range times angle across it.
        rad = _m.radians(bearing)
        x, y, mount = WhereMixin._hull_from_lens(self, cam, float(p.x_m) - rng * _m.cos(rad),
                                                 float(p.y_m) - rng * _m.sin(rad))
        sigma = _m.hypot(sigma, rng * yaw_sigma, mount)
        note += ', camera mount not measured' if mount else ''
        self._publish_fix(x, y, sigma=sigma, camera=cam)
        self.log.info(
            f'[FIX  ] pool position ({x:+.2f}, {y:+.2f}) m from {prop!r} at '
            f'{rng:.2f} m bearing {bearing:.0f} deg (sigma {sigma:.2f} m{note})')
        return Fix(True, x_m=x, y_m=y, used=1, residual_m=0.0,
                   separation_deg=0.0)

    def place_prop(self, prop: str, *, samples: int = 8, timeout: float = 8.0,
                   camera: str | None = None, commit: bool = False):
        """Where `prop` actually is, from repeated sightings. The inverse of
        `fix_from_prop`: trust the hull, place the prop.

        Collects up to `samples` sightings (one per new detection frame) of
        range, bearing and the filter's pose, and fuses them with
        `prop_placement.place`. That keeps the hull's own error out of the
        average: it is common to every sighting, so it enters once.

        A measured prop is checked, never overwritten. A surveyed position
        that disagrees with the placement beyond its 99 % ellipse is logged as
        a disagreement and left alone. Overwriting would let a drifted pose
        rewrite the one thing that can correct it, and the next `fix_from_prop`
        would agree with the drift. An UNMEASURED prop (unset, a rulebook
        nominal, or an earlier placement) takes the placement for the rest of
        the run. With `commit=True` it is also written to the deck course file
        through `course_survey`, still as unmeasured and with its sigma in the
        note, so the next run starts from it and may refine it; only a tape
        survey makes a prop measured.

        Returns a `Placement` (`ok`, `x_m`, `y_m`, `cov`, `sigma_m`,
        `prior_offset_m`, `prior_disagrees`, `reason`).
        """
        import dataclasses
        import math as _m
        import time as _t

        from arati_localization.prop_placement import Placement, Sighting, place

        course = getattr(self, '_course', None)
        if course is None:
            return Placement(False, reason='no course loaded: call use_course(<name>)')
        if getattr(self, '_heading_offset', None) is None:
            return Placement(False, reason='heading is not anchored, so bearings '
                                           'are relative to boot. anchor_on(<prop>) first.')
        key = str(prop).strip().lower()
        p = course.props.get(key)
        if p is None:
            return Placement(False, reason=f'{prop!r} is not in course {course.name!r}')
        cls = p.detect_class or key
        cam = camera or self.camera
        sightings, last_frame, cov_xy, yaw_sd = [], None, None, None
        deadline = _t.monotonic() + float(timeout)
        # Commands nothing, so it needs no abort check: it only reads, and the
        # timeout bounds it.
        while len(sightings) < int(samples) and _t.monotonic() < deadline:
            here = self.pose(timeout=0.2)
            bearing = self.bearing_to(cls, camera=cam)
            got = self.range_to(cls, camera=cam)
            frame = self.__dict__.get('_det_capture', {}).get(cam)
            if here is None or bearing is None or got is None or frame == last_frame:
                rclpy.spin_once(self.client.node, timeout_sec=0.05)
                continue
            last_frame = frame
            c = self._odom.pose.covariance
            ahead, right, mount = WhereMixin._lens_on_hull(self, cam)
            s, k = _m.sin(_m.radians(here[3])), _m.cos(_m.radians(here[3]))
            cov_xy = ((c[0] + mount ** 2, c[1]), (c[6], c[7] + mount ** 2))
            yaw_sd = _m.degrees(_m.sqrt(max(float(c[35]), 0.0)))
            sightings.append(Sighting(hull_xy=(here[0] + ahead * k - right * s,
                                               here[1] + ahead * s + right * k), range_m=got[0],
                                      range_sigma_m=got[1], bearing_deg=bearing))
        if cov_xy is None:
            return Placement(False, reason=f'{cls!r} was never seen whole, with a pool-frame '
                                           f'pose, in {timeout:.0f} s')
        prior = (float(p.x_m), float(p.y_m)) if p.has_position else None
        if not WhereMixin._calibrated(self, cam):
            # Every bearing shares the centred principal point's bias, like
            # the hull's own yaw error, so it joins that term (B-108).
            yaw_sd = _m.hypot(yaw_sd, WhereMixin.UNCALIBRATED_BEARING_SIGMA_DEG)
            self.log.warning(f'[PLACE] {key}: {cam} has no CameraInfo; bearings '
                             f'carry {WhereMixin.UNCALIBRATED_BEARING_SIGMA_DEG} deg more')
        res = place(sightings, hull_cov_xy=cov_xy, yaw_sigma_deg=yaw_sd, prior_xy=prior)
        if not res.ok:
            self.log.warning(f'[PLACE] {key}: {res.reason}')
            return res
        where = (f'({res.x_m:+.2f}, {res.y_m:+.2f}) m, sigma {res.sigma_m:.2f} m '
                 f'from {res.n} sightings')
        if p.measured:
            if res.prior_disagrees:
                self.log.warning(
                    f'[PLACE] {key}: seen at {where}, {res.prior_offset_m:.2f} m from '
                    f'its SURVEYED position -- beyond the 99 % ellipse. Kept the '
                    f'survey; either the pose has drifted or the survey is wrong.')
            else:
                self.log.info(f'[PLACE] {key}: seen at {where}; agrees with the survey')
            return res
        course.props[key] = dataclasses.replace(
            p, x_m=res.x_m, y_m=res.y_m,
            note=f'placed from {res.n} sightings, sigma {res.sigma_m:.2f} m')
        moved = ('' if prior is None else
                 f', {res.prior_offset_m:.2f} m from the nominal')
        self.log.info(f'[PLACE] {key}: placed at {where}{moved}')
        if commit:
            from arati_localization.course_survey import survey
            path = survey(course.name, key, {'x': res.x_m, 'y': res.y_m},
                          measured=False,
                          note=f'placed from {res.n} sightings, sigma {res.sigma_m:.2f} m')
            self.log.info(f'[PLACE] {key}: written to {path}')
        return res

    def _publish_fix(self, x_m: float, y_m: float,
                     sigma: float | None = None, camera: str | None = None) -> None:
        """Hand a resected pool position to the invariant filter.

        A topic rather than a direct call, because the filter runs in its own
        process on its own thread and the mission is a client. Lazily created,
        same pattern as `_publish_active_camera`.
        """
        try:
            from geometry_msgs.msg import PointStamped
            if getattr(self, '_fix_pub', None) is None:
                self._fix_pub = self.client.node.create_publisher(
                    PointStamped, '/arati/localization/fix', 10)
            m = PointStamped()
            m.header.stamp = self.client.node.get_clock().now().to_msg()
            # When the fix came from a camera frame, stamp it with THAT frame's
            # capture time: the hull was there then, not at publish time.
            cap = self.__dict__.get('_det_capture', {}).get(camera) if camera else None
            if cap and (cap[0] or cap[1]):
                m.header.stamp.sec, m.header.stamp.nanosec = cap
            m.header.frame_id = 'pool'
            m.point.x = float(x_m)
            m.point.y = float(y_m)
            # z carries the sigma. PointStamped has no covariance field and
            # inventing a message type for one float is worse than documenting
            # this; the filter reads it back the same way. <= 0 means "use the
            # node's default", so a caller that has no sigma is not forced to
            # invent one.
            m.point.z = float(sigma if sigma is not None else 0.0)
            self._fix_pub.publish(m)
        except Exception as exc:            # noqa: BLE001 -- best-effort
            self.log.warning(f'[FIX  ] fix not published to the filter: {exc}')

    def image_width(self, camera: str) -> float:
        """Width of the picture a camera's boxes are in, in pixels; 640 until one has come."""
        return float((getattr(self, '_img_size', None) or {}).get(camera, (640.0,))[0])

    def focal_px(self, width_px: float = 640.0, *, camera: str | None = None) -> float:
        """In-water focal length of `camera`, DERIVED from its field of view.

        `fx = (W/2) / tan(HFOV/2)` with the camera's own in-water FOV
        (`hfov_water_deg`). For the downward camera at 640 px that is 741 px,
        which the flow node independently reports; the forward camera is 634 px.
        """
        import math as _math
        return (float(width_px) / 2.0) / _math.tan(
            _math.radians(WhereMixin.hfov_water_deg(self, camera) / 2.0))
