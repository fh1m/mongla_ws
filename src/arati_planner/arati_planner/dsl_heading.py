"""The course and the heading: load the prop priors, and anchor the boot-relative yaw on one.

Mixed into `AratiMission` (arati_dsl.py), which owns the client, the node
and the caches these methods read. `WhereMixin` (dsl_position.py) reads
`self._course`, which `use_course` sets here.
"""
from __future__ import annotations

import time as _time

import rclpy
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSDurabilityPolicy

from .dsl_support import FUSED_POSE_MAX_AGE_S

COURSE_TOPIC = '/arati/course'     # the course a mission flies, latched


class HeadingMixin:
    def use_course(self, name: str):
        """Load the prop priors for a course. Returns the `Course`.

        The prior half of perceive-then-move: dead-reckon to roughly where a
        prop should be and let perception take the last few metres. A mission
        that searches for every prop from scratch spends its run turning.

        Deck-first search (`ARATI_COURSE_DIR`, then `~/arati/deck/courses`, then
        the package), so a course re-measured at the venue beats one committed
        months earlier without a rebuild. Unmeasured props are named in the log
        rather than left to be discovered by driving to them::

            arati.use_course('robosub26')
            arati.anchor_on('gate')          # the course supplies the bearing

        The course's `pool:` depth goes to optical flow, live: it is the
        venue's floor, so it belongs to the course the mission names rather
        than to a launch argument typed before the water. A course with no
        depth leaves flow on what it was started with, and says so.
        """
        from arati_localization.course_map import load_course

        course = self._course = load_course(name)
        unmeasured = course.unmeasured()
        unset = [n for n in unmeasured if not course.props[n].has_position]
        guessed = [n for n in unmeasured if n not in unset]
        self.log.info(f'[CRSE ] {course.name} loaded from {course.source} '
                      f'({len(course.props)} props)')
        if unset:
            self.log.warning(
                f'[CRSE ] no position for: {", ".join(unset)}. Those props refuse '
                f'a dead-reckon and the mission must search for them.')
        if guessed:
            self.log.warning(
                f'[CRSE ] NOT taped for this pool: {", ".join(guessed)}. Their '
                f'positions are a nominal or a placement, and a dead-reckon to '
                f'one arrives only as near as that guess.')
        self._course_floor_to_flow(course)
        self._check_course_classes()
        self._say_course(course.name)
        return course

    def _say_course(self, name: str) -> None:
        """The course this mission flies, on `COURSE_TOPIC`, latched.

        Batighor's map draws the deck's course until a mission names its own,
        and then that one: a map of the wrong pool is worse than none.
        Best-effort: a report never stops a mission.
        """
        try:
            from rclpy.qos import DurabilityPolicy, QoSProfile
            from std_msgs.msg import String
            pub = self.__dict__.get('_course_pub')
            if pub is None:
                pub = self.client.node.create_publisher(
                    String, COURSE_TOPIC,
                    QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
                self.__dict__['_course_pub'] = pub
            pub.publish(String(data=str(name)))
        except Exception as exc:            # noqa: BLE001 -- see the docstring
            self.log.warning(f'[CRSE ] {name}: not published ({exc})')

    def model_classes(self, camera: str, *, timeout: float = 0.5):
        """The classes the running model(s) on `camera` can emit, or None.

        From the detector's latched `model_classes` topic: what the model CAN
        say, not the allowlist. None when no detector on that camera has said
        (not launched, or still loading).
        """
        import time as _t
        from rclpy.qos import (QoSDurabilityPolicy, QoSProfile,
                               QoSReliabilityPolicy)
        from std_msgs.msg import String
        node = self.client.node
        subs = self.__dict__.setdefault('_model_classes', {})
        if camera not in subs:
            subs[camera] = None
            latched = QoSProfile(depth=1, reliability=QoSReliabilityPolicy.RELIABLE,
                                 durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)

            def _keep(msg, c=camera):
                subs[c] = {s for s in msg.data.split(',') if s} or None
            self.__dict__.setdefault('_model_class_subs', []).append(
                node.create_subscription(String, f'/arati/vision/{camera}/model_classes',
                                         _keep, latched))
        deadline = _t.monotonic() + float(timeout)
        rclpy.spin_once(node, timeout_sec=0.0)
        while subs[camera] is None and _t.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
        return subs[camera]

    def _check_course_classes(self) -> list:
        """Warn on every course prop no running model can emit. Returns them.

        A course naming `red_pipe` while the model emits `gate` and `shark`
        gives a mission that searches, aligns and anchors on a class that
        never arrives, and reports each as "not seen". Checked when the course
        loads and again on every model switch.
        """
        course = getattr(self, '_course', None)
        if course is None:
            return []
        known = [self.model_classes(c) for c in ('forward', 'downward')]
        known = [k for k in known if k]
        if not known:
            self.log.info('[CRSE ] no detector has published its classes yet: '
                          'the course classes are not checked against a model')
            return []
        emits = set().union(*known)
        blind = sorted(n for n, p in course.props.items()
                       if (p.detect_class or n) not in emits)
        if blind:
            self.log.warning(
                f'[CRSE ] {course.name}: no running model emits '
                + ', '.join(f'{n} ({course.props[n].detect_class or n})' for n in blind)
                + f'. The models emit {sorted(emits)}. set_model a model that '
                f'does, or fix detect_class in the course.')
        return blind

    def _course_floor_to_flow(self, course) -> None:
        pool = course.pool_depth()
        floor = course.pool_floor()
        if pool is None and not floor:
            self.log.warning(
                f'[CRSE ] {course.name} gives no pool depth and no floor survey: '
                f'flow keeps the height it was launched with. Set pool: depth_m '
                f'(and floor: points where it slopes) in '
                f'~/arati/deck/courses/{course.name}.yaml.')
            return
        # Every field this course governs is set, the ones it omits included:
        # a field left out kept the previous course's survey and bounds
        # (issue #315). Flow reads [0.0] as no survey and NaN as no bound. A
        # live depth must be a positive number, so a survey-only course sends
        # the survey alone; the survey then sets the height wherever it applies.
        params = {'pool_floor_xyz': [float(v) for p in floor for v in p] if floor else [0.0]}
        if pool is None:
            depth = float('nan')
        else:
            depth, lo, hi = pool
            params.update(pool_depth_m=float(depth), pool_depth_min_m=float(lo),
                          pool_depth_max_m=float(hi))
        try:
            self.set_node('flow', **params)
        except Exception as exc:                         # noqa: BLE001
            # Flow off or not up yet: the mission still has its course, and
            # the operator must know the floor never reached the velocity.
            self.log.warning(f'[CRSE ] the course floor was NOT given to '
                             f'flow: {exc}')
            return
        self.log.info(f'[CRSE ] flow\'s floor now from {course.name}: '
                      + (f'pool depth {depth:.2f} m' if depth == depth else 'no single depth')
                      + (f', {len(floor)} surveyed floor points' if floor else ''))

    def anchor_on(self, prop: str, *, camera: str | None = None,
                  timeout: float = 6.0):
        """Anchor the heading on a course prop, taking its bearing from the map.

        One number, one place. A prop's face bearing is what an absolute
        heading needs AND what approaching it from the front needs. Passing it
        by hand at each call site is how the two come to disagree, so this
        reads it from the loaded course and refuses if it was never measured --
        a guessed bearing writes a wrong heading zero, and every later turn
        inherits it.
        """
        course = getattr(self, '_course', None)
        if course is None:
            raise RuntimeError(
                'anchor_on() needs a course: call use_course(<name>) first')
        bearing = course.bearing_of(prop)      # raises when unmeasured
        # The bearing is THIS prop's, so the pose must be too: a fused pose of
        # another prop would write a heading zero off by the angle between
        # their faces (#76). Unknown when the course names no detect class.
        return self.anchor_heading(bearing_deg=bearing, camera=camera,
                                   timeout=timeout,
                                   target_class=course.prop(prop).detect_class or '')

    def anchor_heading(self, *, bearing_deg: float, camera: str | None = None,
                       timeout: float = 6.0, target_class: str = '') -> object:
        """Re-zero the heading against a prop whose world bearing is known.

        What this buys. The BNO is deliberately magnetometer-free, so its yaw
        is relative to wherever the board booted: drift under 0.01 deg/min, and
        an arbitrary zero. Every mission that says `turn(90)` means 90 from
        boot, so a hull powered on at a different angle flies a different course
        from the same file. A prop the rulebook fixes the orientation of is a
        heading reference already in the pool.

        `bearing_deg` is the compass bearing the prop's FACE points along, which
        is per-COURSE knowledge -- where this gate was installed -- and not a
        property of the class. A mission with a course file should call
        `anchor_on()`, which reads the bearing from that one copy. A typed
        bearing here can disagree with the course file, so use it only when no
        course is loaded::

            a = arati.anchor_heading(bearing_deg=270)   # typed: gate faces west
            if a.ok:
                arati.turn(arati.absolute_to_relative(90))   # true east

        Consumes the FUSED pose, never a raw one: the planar flip would write a
        heading wrong by twice the off-axis angle, and every later turn would
        inherit it. Returns an `Anchor` whose `ok` is False with a stated
        reason rather than a number, and does NOT change what `turn()` means --
        a mission opts in by converting explicitly.

        `target_class` restricts it to a pose solved for that class (#76);
        `anchor_on` always passes the course's own `detect_class`.
        """
        from arati_localization.heading_anchor import anchor_from

        cam = str(camera or self.camera).strip().lower()
        fused = self._wait_fused_pose(cam, timeout=timeout,
                                      target_class=target_class)
        if fused is None:
            from arati_localization.heading_anchor import Anchor
            return Anchor(False, reason=f'no fused pose on {cam} within '
                                        f'{timeout:.0f}s')
        if fused.decided and (fused.capture_stamp is None
                              or fused.vehicle_yaw_deg is None):
            from arati_localization.heading_anchor import Anchor
            return Anchor(False, reason='no capture-paired board yaw for the fused pose')
        got = anchor_from(fused, fused.vehicle_yaw_deg, float(bearing_deg))
        if got.ok:
            self._heading_offset = got.offset_deg
            # Tell the filter. Until this line the anchor was a mission-local
            # variable: `absolute_heading()` used it, `bearing_to()` used it,
            # and the estimator -- the one component whose whole output is
            # labelled with a frame -- never heard about it. Its attitude came
            # from the board, which is boot-relative or magnetic, so
            # `/arati/odom` claimed a pool frame it had no way to be in, and
            # flow would have dead-reckoned off along that unmeasured offset.
            # Same no-caller defect as the filter itself, one layer up.
            self._publish_heading(got.absolute_deg, fused.vehicle_yaw_deg,
                                  fused.capture_stamp)
            self.log.info(
                f'[ANCH ] heading anchored: paired relative {fused.vehicle_yaw_deg:.1f} is truly '
                f'{got.absolute_deg:.1f} (offset {got.offset_deg:+.1f}, '
                f'{got.support} frames, rule={got.rule})')
        else:
            self.log.warning(f'[ANCH ] heading NOT anchored: {got.reason}')
        return got

    def start_at(self, x_m: float = 0.0, y_m: float = 0.0, target: float = 0.0,
                 *, tolerance: float = 0.3):
        """Say where the hull was put down, before any prop is seen.

        The course files put the origin at the start with bearing 0 ahead, so
        `arati.start_at()` on the start mark is enough for `go_to`, `where` and
        `absolute_heading` to speak pool. Raises when localization does not
        answer with that pose. `target` is the bearing it faces, degrees.
        """
        got = self._send('start_at', x_m=float(x_m), y_m=float(y_m), target=float(target),
                         tolerance_m=float(tolerance))
        self._heading_offset = float(got.final_value)
        return got

    def _publish_heading(self, absolute_deg: float, board_yaw_deg: float,
                         capture_stamp: tuple) -> None:
        """Hand the anchored world heading to the invariant filter.

        Volatile: a restarted localizer needs a new observation. The paired
        headings preserve the correction across transport delay without
        combining an old absolute heading with today's raw board yaw.
        """
        try:
            from arati_interfaces.msg import HeadingAnchor
            if getattr(self, '_heading_pub', None) is None:
                qos = QoSProfile(
                    depth=1,
                    reliability=QoSReliabilityPolicy.RELIABLE,
                    durability=QoSDurabilityPolicy.VOLATILE)
                self._heading_pub = self.client.node.create_publisher(
                    HeadingAnchor, '/arati/localization/heading', qos)
            msg = HeadingAnchor()
            msg.header.frame_id = 'pool'
            msg.header.stamp.sec, msg.header.stamp.nanosec = capture_stamp
            msg.board_yaw_deg = float(board_yaw_deg)
            msg.absolute_yaw_deg = float(absolute_deg)
            self._heading_pub.publish(msg)
        except Exception as exc:            # noqa: BLE001 -- best-effort
            self.log.warning(f'[ANCH ] heading not published to the filter: {exc}')

    def absolute_heading(self) -> float:
        """The hull's heading in WORLD terms, or the relative one if unanchored.

        Passing through unanchored is deliberate: a mission written against
        boot-relative headings keeps working exactly as before, and silently
        changing what every existing `turn()` means would be far more dangerous
        than making the conversion explicit.
        """
        from arati_localization.heading_anchor import apply_offset
        return apply_offset(self.head(), getattr(self, '_heading_offset', None))

    def absolute_to_relative(self, absolute_deg: float) -> float:
        """A WORLD heading -> the number to hand `turn()`.

        `turn()` speaks the hull's own relative frame and this does not change
        that. Unanchored, it is the identity -- so a mission can be written in
        world headings and still run on a hull that never saw its landmark,
        just without the correction.
        """
        off = getattr(self, '_heading_offset', None)
        if off is None or off != off:
            return float(absolute_deg)
        return float(absolute_deg) - float(off)

    def _wait_fused_pose(self, camera: str, *, timeout: float,
                         target_class: str = ''):
        """Latest DECIDED fused pose for `camera`, or None.

        Subscribes lazily: a mission that never anchors pays nothing, and a
        stack launched without `lock:=true` has no such topic to subscribe to.
        """
        from arati_interfaces.msg import TargetPose
        from arati_localization.heading_anchor import paired_yaw
        self._subscribe_detections(camera)   # identity and stamped board history

        subs = getattr(self, '_fused_subs', None)
        if subs is None:
            subs = self._fused_subs = {}
            self._fused_pose = {}
        if camera not in subs:
            topic = f'/arati/vision/{camera}/target_pose_fused'
            # Stored WITH its arrival instant (monotonic): the fuser publishes on
            # every input pose, so silence means the camera or solver stopped.
            subs[camera] = self.client.node.create_subscription(
                TargetPose, topic,
                lambda msg, c=camera: self._fused_pose.__setitem__(
                    c, (msg, _time.monotonic())), 10)
            self.log.info(f'[ANCH ] listening on {topic}')
        from arati_localization.pose_cluster import Fused

        def fresh():
            """The cached message if it arrived within FUSED_POSE_MAX_AGE_S.

            ISSUE #57: this returned whatever was cached, however old. After
            the camera or solver stopped, `anchor_heading` paired a fused yaw
            from minutes ago with the hull's heading NOW -- a heading zero off
            by however far the hull had turned since.
            """
            entry = self._fused_pose.get(camera)
            if entry is None:
                return None
            msg, arrived = entry
            stream = getattr(self, '_det_streams', {}).get(camera)
            if (stream is None
                    or stream.identity != (msg.producer_id, msg.generation)
                    or stream.model_identity != msg.model_identity
                    or camera not in getattr(self, '_det_models', {})):
                return None     # a pose from a retired/reset model is no anchor
            if target_class and getattr(msg, 'target_label', '') != target_class:
                return None                     # another prop's pose (#76)
            stamp = msg.header.stamp
            t = float(stamp.sec) + float(stamp.nanosec) * 1e-9
            now = self.client.node.get_clock().now().nanoseconds * 1e-9
            return msg if (t > 0.0
                           and 0.0 <= now - t <= FUSED_POSE_MAX_AGE_S
                           and _time.monotonic() - arrived <= FUSED_POSE_MAX_AGE_S) else None

        def decided(msg):
            """A fresh ok pose with its capture-paired board yaw, or None."""
            if msg is None or not msg.ok:
                return None
            st = msg.header.stamp
            yaw = paired_yaw(getattr(self, '_yaw_hist', ()),
                             float(st.sec) + float(st.nanosec) * 1e-9,
                             max_gap_s=FUSED_POSE_MAX_AGE_S)
            if yaw is None:
                return None        # wait for the board sample after capture
            return Fused(decided=True, yaw_deg=float(msg.yaw_deg),
                         range_m=float(msg.range_m),
                         support=int(msg.n_points),
                         spread_deg=float(msg.yaw_spread_deg),
                         rule=str(msg.reason),
                         capture_stamp=(int(st.sec), int(st.nanosec)),
                         vehicle_yaw_deg=yaw)

        deadline = _time.monotonic() + float(timeout)
        while _time.monotonic() < deadline:
            rclpy.spin_once(self.client.node, timeout_sec=0.05)
            got = decided(fresh())
            if got is not None:
                return got
        # A refusal is an answer. The fuser publishes ok=False WITH the
        # reason -- for a mirror pair, both candidate yaws (issue #55). Timing
        # out as "no fused pose" would throw that away; hand it back instead.
        msg = fresh()
        got = decided(msg)       # timeout=0 never entered the loop (issue #314)
        if got is not None:
            return got
        if msg is not None:
            return Fused(decided=False, reason=('no capture-paired board yaw'
                         if msg.ok else str(msg.reason)))
        entry = self._fused_pose.get(camera)
        label = getattr(entry[0], 'target_label', '') if entry is not None else ''
        if entry is not None and target_class and label != target_class:
            return Fused(decided=False, reason=(
                f'the fused pose on {camera} is of {label or "an unlabelled target"!r}, '
                f'not {target_class!r}: refusing to anchor on another prop'))
        if entry is not None:
            return Fused(decided=False, reason=(
                f'last fused pose on {camera} is '
                f'{_time.monotonic() - entry[1]:.1f}s old (> '
                f'{FUSED_POSE_MAX_AGE_S:.1f}s): the camera or solver stopped'))
        return None
