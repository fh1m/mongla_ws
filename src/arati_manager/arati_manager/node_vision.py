"""The vision side of the node: the vision state the verbs read, and the uplinks to the board.

Mixed into `AUVManagerNode` (auv_manager_node.py), which owns the board,
the publishers and the state these methods read.
"""
from __future__ import annotations

import math
import time

from arati_control.bearing import bearing_from_normalised
from arati_control.fc.srot_protocol import uplink_class_num as srot_uplink_class_num
from arati_vision import wait_vision_state_ready

from .vision_state import VisionState


class VisionLinkMixin:
    def _vision_state_for(self, camera: str, *, preflight: bool = True):
        """Return (and build on first call) the VisionState for `camera`.

        The control loop reads ``/detections`` directly (the topic the HUD
        shows); the tracker keeps running for display only. Subscriptions
        stay alive for the rest of the process lifetime so repeat vision_*
        goals don't pay the preflight wait twice. The FIRST build for a
        camera requires a live detection (``require_detection``) so a goal
        fails fast with a clear "no boxes" rather than silently chasing an
        empty cache.
        """
        cache_key = camera

        with self._vision_lock:
            if preflight:
                self._health_vision_camera = camera
            cached = self._vision_states.get(cache_key)
            if cached is not None:
                return cached
            self.get_logger().info(
                f'[VST  ] building VisionState for camera={camera!r}')
            vstate = VisionState(self, camera=camera,
                                 logger=self.get_logger())

        # Preflight outside the lock — it just polls VisionState's diags.
        # The FIRST build waits (up to 10 s) for a live detection so the
        # pipeline has time to warm up before the loop starts. The loop
        # itself tolerates no-detection (grace -> LOST -> DSL fallback), so
        # we cache the state either way and never pay this wait twice.
        # The uplink timer skips it: it runs on `timer_group` beside telemetry,
        # health and the board-link tick, and the wait froze `/arati/state`
        # for 10 s. It needs no warm-up -- with no box it sends nothing, which
        # is its loss signal.
        if preflight:
            try:
                wait_vision_state_ready(
                    vstate, timeout=10.0, require_detection=True,
                    log=self.get_logger())
            except Exception as exc:
                self.get_logger().warning(
                    f'[VST  ] preflight for {camera!r} did not pass within '
                    f'10s: {exc!r}; first goal starts cold (loop will search '
                    f'via its fallback)')

        with self._vision_lock:
            # Check again under lock in case a concurrent goal built the same state.
            if cache_key not in self._vision_states:
                self._vision_states[cache_key] = vstate
            winner = self._vision_states[cache_key]
        # The loser is closed, not dropped (issue #21). Two concurrent first
        # goals for one camera each built a VisionState; the second was simply
        # not inserted, and its subscriptions stayed alive for the life of the
        # process.
        if winner is not vstate:
            try:
                vstate.close()
            except Exception as exc:          # noqa: BLE001 -- best effort
                self.get_logger().warning(
                    f'[VST  ] duplicate VisionState for {camera!r} not '
                    f'closed: {exc!r}')
        return winner

    def _live_vision_state(self):
        """A VisionState from the pool, or None before any vision goal has run.

        This exists because `self.vision` never did. `_detection_rate_hz`
        read `getattr(self, 'vision', None)` and nothing on this class ever
        assigns `self.vision` -- VisionStates live in the `_vision_states` pool,
        keyed by camera. So the read always missed, the rate was always None,
        and the `detector` reporter -- which IS registered -- could only ever
        say UNKNOWN. The D16 signal it was built to carry (an aborted detector
        keeps every topic alive; only the RATE changes) never fired once.

        The defensive `getattr` is what hid it: a missing attribute returned a
        plausible None instead of raising, so the reporter degraded silently
        into a reporter that cannot report.

        Preference order: the pool is usually one entry; when a mission has
        touched both cameras, prefer 'forward' as the mission camera and fall
        back to whatever is there. Absence stays None -- the reporters render
        that as UNKNOWN, which is the honest answer before any goal has run.
        """
        with self._vision_lock:
            pool = self._vision_states
            if not pool:
                return None
            selected = getattr(self, '_health_vision_camera', None)
            return pool.get(selected) or pool.get('forward') or next(iter(pool.values()))

    def _detection_rate_hz(self):
        """Detections per second, or None if we are not subscribed at all.

        The signal D16 needed. A detector that aborts stays alive with every
        topic present; the rate is the only thing that changes, and nothing was
        watching it.
        """
        vs = self._live_vision_state()
        if vs is None:
            return None
        try:
            return float(vs.diagnostics()['det_hz'])
        except Exception:                       # noqa: BLE001
            return None

    def _publish_flare_order(self) -> None:
        """Republish the board's latched flare order, if it has one.

        Nothing is published until an order exists; a mission reads silence as "no
        order", never a default. latched_at is the retained host-wall estimate from
        one coherent board triplet. Republishing cannot move a previous latch forward.
        """
        if self.flare_order_publisher is None:
            return
        order = self.fc.flare_order()
        if order is None:
            return
        import json
        msg = self._String()
        msg.data = json.dumps({'colours': list(order['colours']),
                               'nonce': order['nonce'], 'latched_at': order['latched_at']})
        self.flare_order_publisher.publish(msg)
        key = (order['colours'], order['nonce'])
        if key != self._flare_key:
            self._flare_key = key
            self.get_logger().info(
                f"[ORDER] flare order {'-'.join(order['colours'])} "
                f"nonce {order['nonce']} (latched {order['age_s']:.1f} s ago)")

    def _vision_uplink_tick(self) -> None:
        """Send ONE LANDING_TARGET for the currently selected target, or nothing.

        Sending nothing is the loss signal. `VISION_API.md` §1 has no "lost"
        flag -- a detector that sees nothing simply stops sending, and the board
        ages the last bearing out. So this must not re-send a stale sample to
        "hold" a target: that is indistinguishable from a live one on the wire
        and defeats the board's staleness timer, which is the whole safety
        mechanism on this path. Hence the early returns rather than a cached
        last-good value.
        """
        cam = str(self.get_parameter('vision_uplink_camera').value).strip()
        # Say so ON CHANGE. Without this the operator sets the parameter, gets
        # a success, and has nothing telling them whether anything started --
        # which is indistinguishable from the startup-only bug this replaced.
        if cam != getattr(self, '_uplink_cam_logged', None):
            self._uplink_cam_logged = cam
            self.get_logger().info(
                f'[VIS  ] uplink camera -> {cam!r}' if cam else
                '[VIS  ] uplink idle (vision_uplink_camera cleared)')
        if not cam:
            return
        vstate = self._vision_state_for(cam, preflight=False)
        if vstate is None:
            return
        want = str(self.get_parameter('vision_uplink_class').value).strip()
        sample = vstate.bbox_error(want)
        if sample is None:
            return
        w, h = vstate.image_size()
        K, D = vstate.calibration()
        # The index comes from `arati_vision.optics`, which exists to be
        # "the ONE place the water refractive index lives" (B22). `bearing.py`
        # lives in arati_control, which must NOT depend on arati_vision -- so
        # the caller supplies it rather than the library holding a second copy.
        b = bearing_from_normalised(
            sample.ex, sample.ey, sample.w_frac, sample.h_frac,
            width=w, height=h, K=K, D=D, n_medium=self._uplink_n())
        if b is None:
            # No calibration and no FOV: refuse rather than invent a bearing.
            # An uncalibrated guess on this wire is a confident wrong heading.
            if not getattr(self, '_uplink_warned', False):
                self._uplink_warned = True
                self.get_logger().warn(
                    f'[VIS  ] uplink idle: {cam} has no usable CameraInfo.k and no '
                    f'FOV, so a pixel offset cannot become a bearing. Set the '
                    f'camera_node `calibration` param.')
            return
        if not b.calibrated and not getattr(self, '_uplink_fov_warned', False):
            self._uplink_fov_warned = True
            self.get_logger().warn(
                '[VIS  ] uplink using the FOV fallback, not the calibration: '
                'bearings carry the linear-approximation error (up to ~2.5 deg '
                'on our measured lens, and ~1.3 deg at frame centre from the '
                'off-axis principal point).')
        try:
            # The frozen class map, not the detector's own index: `class_id` is
            # a property of whichever model is loaded and means something
            # different for every one. Our two senders disagreed about this
            # field -- this tick sent a hardcoded 0 while the uplink check sent
            # `d.class_id` -- so neither was a wire contract.
            self.fc.send_landing_target(
                b,
                target_num=srot_uplink_class_num(
                    getattr(sample, 'class_name', '') or want),
                coasted=bool(getattr(sample, 'coasted', False)),
                gap_age_s=float(getattr(sample, 'age_s', 0.0) or 0.0),
                board_capture_s=self._board_capture_s(sample))
        except Exception as exc:                      # noqa: BLE001
            self.get_logger().warn(f'[VIS  ] landing_target send failed: {exc}')

    def _on_odom_uplink(self, msg) -> None:
        """Forward one RIEKF body velocity to the board, stamped on ITS clock.

        The odom stamp is the filter's latest INPUT instant on this host's wall
        clock (localization maps every input through the same board<->host
        fit), so the inverse lands it on the board's `time_boot_ms` base.
        Nothing is sent until that fit is good: an unstamped velocity would be
        integrated at the wrong instant.
        """
        vel_on = bool(self.get_parameter('velocity_uplink').value)
        flow = self.fc.ingests_flow()
        if flow and not self.get_parameter('position_uplink').value:
            return
        if not getattr(self, '_imu_clock_ok', False):
            if not flow:
                self._vel_uplink_status('no board clock fit yet' if vel_on else 'off')
            return
        why = self._odom_uplink_refusal(msg)
        if why:
            if why != getattr(self, '_odom_uplink_why', ''):
                self._odom_uplink_why = why     # once per reason, not per sample
                self.get_logger().warning(f'[POS  ] odometry not uplinked: {why}')
            if not flow:
                self._vel_uplink_status(f'not sent: {why}' if vel_on else 'off')
            return
        self._odom_uplink_why = ''
        host_s = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self._odom_uplink_last_s = host_s
        if bool(self.get_parameter('position_uplink').value):
            self._send_position_uplink(msg, self._imu_clock.to_board(host_s))
        if not vel_on:
            self._vel_uplink_status('off')
            return
        if flow:
            # This board estimates for itself and takes the camera's flow
            # (`_on_flow_uplink`). Our filter's velocity coasts on the IMU the
            # board already has, and the board refuses it.
            return
        cov = msg.twist.covariance
        try:
            sent = self.fc.send_speed_estimate(
                float(msg.twist.twist.linear.x), float(msg.twist.twist.linear.y),
                float(cov[0]), float(cov[7]),
                self._imu_clock.to_board(host_s))
        except Exception as exc:                            # noqa: BLE001
            self.get_logger().warn(f'[VEL  ] speed_estimate send failed: {exc}')
            self._vel_uplink_status(f'send failed: {exc}')
            return
        if not sent:
            self._vel_uplink_status('refused by the sender: non-finite value or '
                                    'non-positive variance')
            return
        self._vel_uplink_echo(msg)
        self._vel_uplink_n += 1
        if self._vel_uplink_n == 1:
            self.get_logger().info(
                '[VEL  ] velocity uplink live: RIEKF body velocity -> board '
                '(VISION_SPEED_ESTIMATE, board-clock stamped)')

    def _control_flow_request_tick(self) -> None:
        from std_msgs.msg import String
        active = self.fc.ingests_flow() and bool(self.get_parameter('velocity_uplink').value)
        self.control_flow_request_publisher.publish(String(data='enabled' if active else 'off'))
        if active and not self._imu_clock_ok:
            self._vel_uplink_status('no board clock fit yet')
        elif active and time.monotonic() - getattr(self, '_vel_uplink_sent_mono', 0.0) > 0.4:
            self._vel_uplink_status('waiting for a calibrated downward camera sample')

    def _on_flow_uplink(self, msg) -> None:
        """Forward one downward-camera flow measurement to a board that asked.

        Only a board that announces FLOW_CAP gets it. The stamp is the flow
        node's effective capture instant on this host's clock, mapped to the
        board's through the same fit as everything else; a sample the board
        could not use for settlement, or one stamped ahead of now, is
        not sent.
        """
        from arati_control.fc import srot_protocol as sp
        if not bool(self.get_parameter('velocity_uplink').value):
            return
        if not self.fc.ingests_flow():
            return                       # the odometry path owns the status then
        if not getattr(self, '_imu_clock_ok', False):
            self._vel_uplink_status('no board clock fit yet')
            return
        if msg.header.frame_id != 'arati':
            self._vel_uplink_status(f'not sent: flow frame {msg.header.frame_id!r}, needs body arati')
            return
        host_s = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        from arati_vision.stamps import capture_monotonic
        _, why = capture_monotonic(msg.header, skew_tol_s=0.0,
                                   max_age_s=sp.FLOW_CONTROL_MAX_AGE_S)
        if why:
            self._vel_uplink_status(f'not sent: flow sample {why}')
            return
        if host_s <= getattr(self, '_flow_uplink_last_s', 0.0):
            return
        cov = msg.twist.covariance
        from arati_control.fc.srot_uplink import remove_lever_arm
        from arati_control.flow_path import rates_at
        arm = self._flow_lever_arm()
        vx, vy, arm_why = remove_lever_arm(
            float(msg.twist.twist.linear.x), float(msg.twist.twist.linear.y),
            rates_at(self._rate_history, msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9)
            if arm is not None else None, arm)
        if vx is None:
            self._vel_uplink_status(f'not sent: {arm_why}')
            return
        from arati_control.fc.srot_uplink import overlap_variance
        from arati_vision.flow.still_floor import WINDOW_S
        spacing = host_s - getattr(self, '_flow_uplink_last_s', 0.0)
        var_x = overlap_variance(float(cov[0]), WINDOW_S, spacing)
        var_y = overlap_variance(float(cov[7]), WINDOW_S, spacing)
        try:
            sent = self.fc.send_flow_velocity(
                vx, vy, var_x, var_y, self._imu_clock.to_board(host_s))
        except Exception as exc:                            # noqa: BLE001
            self.get_logger().warn(f'[VEL  ] flow velocity send failed: {exc}')
            self._vel_uplink_status(f'send failed: {exc}')
            return
        if not sent:
            self._vel_uplink_status('refused by the sender: non-finite value or '
                                    'non-positive variance')
            return
        self._flow_uplink_last_s = host_s
        # Sent is not accepted: the board's own counts say which (#810), and a
        # status that said only 'sending' read the same whether it took them or not.
        verdict = getattr(self.fc, 'board_velocity_verdict', lambda: '')()
        self._vel_uplink_echo(msg, 'sending camera flow (FLOW_CAP)' +
                              (f', {arm_why}: turns read as sideways motion' if arm_why else '') +
                              (f'; the board is {verdict}' if verdict else
                               '; the board has not counted a sample'),
                              sent_xy=(vx, vy), sent_var=(var_x, var_y))
        self._flow_uplink_n += 1
        if self._flow_uplink_n == 1:
            self.get_logger().info(
                '[VEL  ] flow uplink live: downward-camera flow -> board '
                '(VISION_SPEED_ESTIMATE from the camera component, board-clock stamped)')

    def _on_control_flow(self, msg) -> None:
        """One control-flow sample: into the path, and to a board that asked."""
        self._flow_path_control_s = time.monotonic()
        self._flow_path_take(msg)
        self._on_flow_uplink(msg)

    def _on_flow_path(self, msg) -> None:
        """One localization-flow sample, taken only while no control flow comes.

        Control flow is what the board steers on, and it says a hull at rest is at
        rest; this one refuses motion under its noise floor, so a hull held still
        read as a blind camera (BUGS B-174). It is all there is when the board
        does not ask for flow.
        """
        from arati_control.flow_path import HOLE_S
        if time.monotonic() - getattr(self, '_flow_path_control_s', -math.inf) > HOLE_S:
            self._flow_path_take(msg)

    def _flow_path_take(self, msg) -> None:
        """One accepted downward-flow sample into the flow path.

        Moved to the IMU like the board's copy, rotated by the board heading,
        and restarted whenever the board arms or disarms, so each dive starts
        at zero. A sample with no heading, or with a taped arm and no fresh
        rates, is not integrated; the path then shows the gap as blind time.
        """
        from geometry_msgs.msg import PointStamped
        from arati_control.fc.srot_uplink import remove_lever_arm
        from arati_control.flow_path import rates_at
        armed = bool(self.fc.is_armed())
        if armed != self._flow_path_armed:
            self._flow_path_armed = armed
            self._flow_path.reset()
        # The flow node labels this topic by its camera ('downward_cam'); the
        # numbers are flow_velocity's body FRD either way, the same values its
        # control topic sends as 'arati'. Anything else is not this camera.
        if msg.header.frame_id not in ('downward_cam', 'arati'):
            return
        from arati_control.flow_path import heading_at
        arm = self._flow_lever_arm()
        vx, vy, arm_why = remove_lever_arm(
            float(msg.twist.twist.linear.x), float(msg.twist.twist.linear.y),
            rates_at(self._rate_history, msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9)
            if arm is not None else None, arm)
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        # The heading at the instant the frames were captured, from the board's
        # own stamps: the heading now is 20 to 50 ms later, a bias in every turn.
        yaw = heading_at(self._yaw_history, t)
        self._flow_path_lever = arm_why or 'removed'
        turn = getattr(self, '_turn_samples', None)
        if turn is not None and yaw is not None:
            w = rates_at(self._rate_history, t)
            if w is not None:
                turn.append((t, float(msg.twist.twist.linear.x), float(msg.twist.twist.linear.y),
                             yaw, w['roll_rate'], w['pitch_rate'], w['yaw_rate']))
        if yaw is None or vx is None:
            return
        self._flow_path.add(t, vx, vy, yaw)
        now = time.monotonic()
        if now - self._flow_path_pub_s >= 0.1:
            self._flow_path_pub_s = now
            pt = PointStamped()
            pt.header.stamp.sec = int(msg.header.stamp.sec)
            pt.header.stamp.nanosec = int(msg.header.stamp.nanosec)
            pt.header.frame_id = 'flow_path'        # origin at the last arm or disarm, NED axes
            pt.point.x, pt.point.y = self._flow_path.x, self._flow_path.y
            pt.point.z = math.nan                   # the camera measures no vertical motion
            self.flow_path_publisher.publish(pt)

    def _turn_begin(self, cmd):
        """Start keeping the camera's raw speeds for a turn; None for any other verb."""
        if cmd not in ('yaw_left', 'yaw_right', 'turn'):
            return None
        self._turn_samples = []
        return time.monotonic()

    def _turn_end(self, began):
        """What this turn and the ones before it say of the lens's place, or ''.

        A turn the board held on the camera is left out: it goes round wherever the
        offset in use says the hull's middle is, and would only repeat it.
        """
        if began is None:
            return ''
        samples, self._turn_samples = self._turn_samples or [], None
        held = getattr(self.fc, 'hold_reports_since', lambda t0: [])(began)
        if any(h['kind'] == 'move' for _, h in held):
            return ''
        from arati_control.camera_arm import ArmFit
        if getattr(self, '_arm_fit', None) is None:
            self._arm_fit = ArmFit()
        arm = self._flow_lever_arm()
        if not self._arm_fit.add_turn(samples, arm[2] if arm is not None else 0.0):
            return ''
        got = self._arm_fit.result()
        if got is None:
            return ''
        using = ('none in use' if arm is None else
                 f'in use {100 * arm[0]:+.1f}, {100 * arm[1]:+.1f}')
        return f'camera offset: {got}; {using}'

    def _flow_path_status_tick(self) -> None:
        """10 Hz: the path's summary at wall time `t` (the samples' clock), an open
        gap counted as blind, whether or not a sample came. A mission reads
        distance from this, so its period is that reading's age."""
        import json
        from std_msgs.msg import String
        now = time.time()
        out = {k: (round(v, 3) if math.isfinite(v) else None) if isinstance(v, float) else v
               for k, v in {**self._flow_path.summary(now), 'held_deg': self._held_yaw()}.items()}
        out.update(t=round(now, 3), armed=bool(self._flow_path_armed),
                   lever_arm=getattr(self, '_flow_path_lever', 'no sample yet'))
        board = getattr(self.fc, 'board_velocity', lambda: None)()
        out['board'] = ({k: round(float(board[k]), 3) for k in ('vx', 'vy', 'sigma')}
                        if board is not None else None)
        self.flow_path_status_publisher.publish(String(data=json.dumps(out)))

    def _travel_now(self):
        """The path and both speeds as of now, for `travel` and the line after a
        move. Injected into Arati as travel_provider; None before the path is set up."""
        from arati_control.flow_path import Travel
        path = getattr(self, '_flow_path', None)
        if path is None:
            return None
        return Travel.of({**path.summary(time.time()), 'held_deg': self._held_yaw()},
                         getattr(self.fc, 'board_velocity', lambda: None)())

    def _flow_lever_arm(self):
        """The taped IMU-to-downward-camera arm, read once; None if not measured."""
        if not hasattr(self, '_flow_arm_cache'):
            try:
                from arati_localization import frames
                self._flow_arm_cache = frames.load().downward_cam
            except Exception as exc:                        # noqa: BLE001
                self.get_logger().warn(f'[VEL  ] frames.yaml unreadable, no lever arm: {exc}')
                self._flow_arm_cache = None
        return self._flow_arm_cache

    def _vel_uplink_echo(self, msg, status: str = '', sent_xy=None, sent_var=None) -> None:
        """The velocity exactly as sent, at the instant it describes (#602).

        Published only when a sample reaches the wire, so a plot of it goes
        stale when the uplink stops; it never holds a last value. Host 'sent',
        not board 'accepted': the status says whether the board announces ingest.
        """
        from geometry_msgs.msg import TwistWithCovarianceStamped
        echo = TwistWithCovarianceStamped()
        echo.header.stamp.sec = int(msg.header.stamp.sec)
        echo.header.stamp.nanosec = int(msg.header.stamp.nanosec)
        echo.header.frame_id = 'arati'                      # body FRD, as on the wire
        vx, vy = sent_xy if sent_xy is not None else (msg.twist.twist.linear.x,
                                                      msg.twist.twist.linear.y)
        echo.twist.twist.linear.x = float(vx)
        echo.twist.twist.linear.y = float(vy)
        echo.twist.twist.linear.z = math.nan                 # unobserved, never 0
        cov = [0.0] * 36
        cov[0], cov[7] = (sent_var if sent_var is not None else
                          (float(msg.twist.covariance[0]), float(msg.twist.covariance[7])))
        cov[14] = math.inf
        echo.twist.covariance = cov
        self.vel_uplink_publisher.publish(echo)
        self._vel_uplink_sent_mono = time.monotonic()
        verdict = getattr(self.fc, 'board_velocity_verdict', lambda: '')()
        self._vel_uplink_status(
            status if status else
            f'sending; the board is {verdict}' if verdict else
            'sending; the board ingests it, no sample counted yet' if self.fc.ingests_velocity() else
            'sending; this board does not say it ingests velocity (no DIST_CAP)')

    def _vel_uplink_status(self, text: str) -> None:
        """Why the velocity uplink is or is not sending, on change only."""
        if text == getattr(self, '_vel_uplink_said', None):
            return
        self._vel_uplink_said = text
        from std_msgs.msg import String
        self.vel_uplink_status_publisher.publish(String(data=text))

    def _vel_uplink_watchdog(self) -> None:
        """2 Hz: odometry that stops arriving fires no callback, so 'sending'
        would stay lit for ever. Past the odometry age bound it says so."""
        if self.fc.ingests_flow() or not str(getattr(self, '_vel_uplink_said', '')).startswith('sending'):
            return
        from arati_localization.localization_publish import ODOM_MAX_AGE_S
        if time.monotonic() - getattr(self, '_vel_uplink_sent_mono', 0.0) > ODOM_MAX_AGE_S:
            self._vel_uplink_status('no odometry')

    def _odom_uplink_refusal(self, msg) -> str:
        """Why this odometry may not reach the board, or '' (#561).

        The same freshness bound every odometry consumer uses (ODOM_MAX_AGE_S,
        through the shared stamp converter and its bounded clock lead), stamps
        strictly increasing (a duplicate or reordered delivery is not a newer
        estimate), and the frames the localization node publishes: NED
        `odom_ned` or `pool`, body FRD `arati`. Those messages carry no frame
        field, so a pose in any other frame would arrive unlabelled.
        """
        from arati_localization import frames
        from arati_localization.localization_publish import ODOM_MAX_AGE_S
        from arati_vision.stamps import capture_monotonic
        _, why = capture_monotonic(getattr(msg, 'header', None), max_age_s=ODOM_MAX_AGE_S)
        if why:
            return why
        host_s = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        last = getattr(self, '_odom_uplink_last_s', None)
        if last is not None and host_s <= last:
            return 'stamp not newer than the last one sent (duplicate or reordered)'
        frame = str(getattr(msg.header, 'frame_id', ''))
        child = str(getattr(msg, 'child_frame_id', ''))
        if frame not in (frames.ODOM, frames.POOL) or child != frames.BODY:
            return (f'frames {frame!r} -> {child!r}, not {frames.ODOM!r} or '
                    f'{frames.POOL!r} -> {frames.BODY!r}')
        return ''

    def _send_position_uplink(self, msg, board_s) -> None:
        """One RIEKF pose to the board, with a reset counter that is honest.

        The counter increments when the frame changes (odom -> pool, when the
        heading anchor lands) and when the position jumps further than any
        motion could explain between two 10 Hz estimates (a prop fix).
        """
        from arati_control.fc import srot_protocol as sp
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        frame = str(getattr(msg.header, 'frame_id', ''))
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        if not all(math.isfinite(float(v)) for v in (p.x, p.y, p.z, q.w, q.x, q.y, q.z)):
            return          # nothing below may learn from a pose that is not one
        # The reset decision is a CANDIDATE until the board has the pose: a
        # refused sample must neither move the reference nor count a reset,
        # or the next real jump hides behind it (#561).
        last = getattr(self, '_pos_last', None)
        reset = getattr(self, '_pos_reset', 0)
        if last is not None:
            jump = math.hypot(p.x - last[1], p.y - last[2])
            if frame != last[0] or jump > sp.POS_RESET_JUMP_M:
                reset += 1
        c = msg.pose.covariance
        cov6 = [[c[r * 6 + k] for k in range(6)] for r in range(6)]
        try:
            sent = self.fc.send_position_estimate(p.x, p.y, p.z, yaw, cov6, board_s, reset)
        except Exception as exc:                            # noqa: BLE001
            self.get_logger().warn(f'[POS  ] position_estimate send failed: {exc}')
            return
        if sent:
            self._pos_last = (frame, p.x, p.y)
            self._pos_reset = reset
            self._pos_uplink_n = getattr(self, '_pos_uplink_n', 0) + 1
            if self._pos_uplink_n == 1:
                self.get_logger().info(
                    f'[POS  ] position uplink live: RIEKF pose -> board '
                    f'(VISION_POSITION_ESTIMATE, frame {frame!r}, board-clock stamped)')

    def _board_capture_s(self, sample):
        """The frame's capture instant on the BOARD's clock, or None.

        `sample.age_s` runs from capture on this host's clock; `ClockMap` holds
        the board<->host fit built from ATTITUDE.time_boot_ms, so the inverse
        puts the capture where the board's gyro history can find it. None until
        that fit is announced good, and None for a COASTED box, whose bearing
        is a prediction for now rather than an observation from the past --
        de-rotating it would count the same turn twice.
        """
        if getattr(sample, 'coasted', False) or not getattr(self, '_imu_clock_ok', False):
            return None
        age = float(getattr(sample, 'age_s', 0.0) or 0.0)
        if not (math.isfinite(age) and age >= 0.0):
            return None
        try:
            board_s = self._imu_clock.to_board(time.time() - age)
        except Exception:                                   # noqa: BLE001
            return None
        return board_s if math.isfinite(board_s) and board_s > 0.0 else None

    def _uplink_n(self) -> float:
        """Refractive index for the uplink bearing, from the ONE source of it.

        Refuses an unknown medium rather than defaulting: silently picking a
        medium here is picking a 33 % bearing error, and the failure would look
        like a mis-tuned gain rather than a units bug.
        """
        med = str(self.get_parameter('vision_uplink_medium').value or '').strip().lower()
        if med == 'air':
            return 1.0
        if med != 'water':
            if not getattr(self, '_uplink_medium_warned', False):
                self._uplink_medium_warned = True
                self.get_logger().error(
                    f'[VIS  ] vision_uplink_medium={med!r} is not water|air -- '
                    f'refusing to guess. Falling back to WATER, which is where '
                    f'the vehicle is; fix the parameter.')
        from arati_vision.optics import N_WATER
        return float(N_WATER)
