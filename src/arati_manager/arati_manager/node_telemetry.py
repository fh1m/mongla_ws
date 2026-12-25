"""What the node publishes about the vehicle: state, IMU, demand, and the console blocks.

Mixed into `AUVManagerNode` (auv_manager_node.py), which owns the board,
the publishers and the state these methods read.
"""
from __future__ import annotations

import math
import time

from arati_control.fc import srot_protocol as _sp
from arati_interfaces.msg import AratiState
from arati_localization.frames import BODY as _BODY_FRAME

from . import srot_changes as _schg, srot_format as _sfmt
from .dispatch_policy import COMMAND_GATE_STALE_S
from arati_control.fc.srot_params import rates_to_ask_again
from .node_support import (BAT_CHANGE_THRESH, DEPTH_CHANGE_THRESH, FORCE_PRINT_SECONDS,
                           RATE_WATCH, SROT_MESSAGE_RATES, YAW_CHANGE_THRESH, _SROT_DEPTH_OUT_WARN,
                           _kill_text, _quat_from_rpy)



def _thruster_v(fc) -> float:
    """PM2, the thruster pack, in volts; NaN when absent or untrusted."""
    thr = fc.get_batteries().get(_sp.BATTERY_ID_THRUSTER)
    return float(thr['voltage']) if thr else math.nan


def safety_of(fc):
    """(leak, kill, baro, baro_text) off the board's decoded telemetry, each a
    AratiSafety SAFETY_* tri-state; UNKNOWN wherever the board has not said."""
    from arati_control.fc.srot_protocol import baro_health_text
    tel = getattr(fc, 'telemetry', lambda: None)()
    from arati_interfaces.msg import AratiSafety
    u, c, x = AratiSafety.SAFETY_UNKNOWN, AratiSafety.SAFETY_CLEAR, AratiSafety.SAFETY_TRIPPED

    def tri(v):
        return u if v is None else (x if v else c)
    if tel is None:
        return u, u, u, ''
    code = getattr(tel, 'baro_health', math.nan)
    known = code is not None and math.isfinite(code)
    return (tri(getattr(tel, 'leak', None)), tri(getattr(tel, 'kill_switch', None)),
            (c if int(code) == 0 else x) if known else u,
            baro_health_text(code) if known else '')


def esc_temp_row(esc_temp_c) -> list[float]:
    """Per-channel ESC temperatures for /arati/esc_temp: NaN where an ESC has not
    reported, never 0 (an absent reading is not a cold ESC). Empty when none has."""
    vals = [float('nan') if v is None else float(v) for v in (esc_temp_c or ())]
    return vals if any(v == v for v in vals) else []

class TelemetryMixin:
    # A board sample older than this is not the state we are publishing, so
    # fall back rather than stamp a fresh message with a stale capture time.
    # 0.2 s is 10 ATTITUDE periods at the pinned 50 Hz -- loose enough that an
    # ordinary scheduling hiccup does not flip the source back and forth.
    _BOARD_STAMP_MAX_AGE_S = 0.2

    def _publish_static_frames(self) -> None:
        """The tree's fixed edges (issue #19): FRD<->FLU, NED<->ENU, and each
        camera mount that has been MEASURED. Here because this node always
        runs; the moving edge is the localization node's.

        An unmeasured camera gets NO edge, not a zero one, so a lookup into it
        fails loudly -- the `sensor_offsets` health line says why.
        """
        try:
            from tf2_ros import StaticTransformBroadcaster
            from arati_localization import frames
            self._tf_static = StaticTransformBroadcaster(self)
            stamp = self.get_clock().now().to_msg()
            edges = frames.static_edges(frames.load())
            self._tf_static.sendTransform([frames.to_msg(e, stamp) for e in edges])
            self.get_logger().info(
                '[FRAME] static tree: '
                + ', '.join(f'{e.parent}->{e.child}' for e in edges))
        except Exception as exc:          # noqa: BLE001 -- never fatal
            self.get_logger().error(f'[FRAME] static tree NOT published: {exc!r}')

    def _fast_state_tick(self):
        """Publish heading + depth at 20 Hz for real-time HUD instruments.

        Reads fresh attitude from the reader's cache (ATTITUDE pinned to 50 Hz)
        and reuses the last-known armed/mode/battery from telemetry_tick.
        """
        self._publish_demand()
        self._publish_move_report()
        attitude = self.fc.get_attitude()
        if attitude is None:
            return
        yaw_deg, _ = self._effective_yaw_deg(attitude)
        msg = AratiState()
        msg.header.stamp    = self._state_stamp()
        msg.header.frame_id = _BODY_FRAME
        msg.armed           = self._fast_armed
        msg.mode            = self._fast_mode
        msg.yaw_deg         = float(yaw_deg) if yaw_deg is not None else math.nan
        msg.depth_m         = float(attitude['depth'])
        msg.battery_voltage = self._fast_batt_v
        self.state_publisher.publish(msg)
        self._publish_held_heading()

    def _publish_held_heading(self) -> None:
        self.held_heading_publisher.publish(self._Float32(data=self._held_yaw()))

    def _held_yaw(self) -> float:
        """The heading the board says it is holding, NaN while it holds none or never says."""
        told = getattr(self.fc, '_named_value', lambda _name: None)('HDG_HOLD')
        return math.nan if told is None else float(told)

    def _publish_demand(self):
        """20 Hz: the thruster demand in force, or NaN when it is not known."""
        demand = getattr(self.fc, 'demand', None)
        if demand is None:
            return                       # backend has no demand funnel
        d = demand()
        m = self._Vector3Stamped()
        # Informational only. This is REALTIME, which can step (first NTP
        # sync on the Pi did, mid-run). The consumer times the lag on its own
        # arrival monotonic() and must never subtract these stamps.
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = _BODY_FRAME
        m.vector.x, m.vector.y = (math.nan, math.nan) if d is None else d
        # The board reports surge and sway demand only; z left at 0.0 read as
        # a measured heave demand of zero.
        m.vector.z = math.nan
        self.demand_publisher.publish(m)
        cf = getattr(self.fc, 'command_frame', lambda: None)()
        pub = getattr(self, 'command_frame_publisher', None)
        if cf is not None and pub is not None and cf[2] != getattr(self, '_command_frame_n', 0):
            self._command_frame_n = cf[2]
            c = self._Vector3Stamped()
            sec = int(cf[1])
            c.header.stamp.sec, c.header.stamp.nanosec = sec, int((cf[1] - sec) * 1e9)
            c.header.frame_id = _BODY_FRAME
            c.vector.x, c.vector.y, c.vector.z = float(cf[0]), math.nan, math.nan
            pub.publish(c)

    def _note_attitude(self, msg) -> None:
        """Reader thread: queue one ATTITUDE and wake the tick that publishes it."""
        self._att_q.append(msg)
        self._rate_q.append(msg)
        self._wake_imu_tick()

    def _note_imu(self, msg) -> None:
        """Reader thread: queue one SCALED_IMU2 and wake the tick that publishes it."""
        self._imu_q.append(msg)
        self._wake_imu_tick()

    def _wake_imu_tick(self) -> None:
        arrived = getattr(self, '_gyro_arrived', None)
        if arrived is not None:                     # none until the timers are set up
            arrived.trigger()

    def _imu_rates_tick(self):
        """Publish every queued ATTITUDE's rates once, then the IMU samples.

        Woken by the reader thread at each ATTITUDE and SCALED_IMU2, not by a
        timer reading a one-slot cache: that lost the first of any two samples
        that arrived together (60 ms holes at the 99th percentile in the pool
        logs of 2026-12-15) and held the others up to 20 ms (BUGS.md B-199).
        """
        q = getattr(self, '_rate_q', None)
        if q is None:
            self._publish_rates(self.fc.get_angular_rates())
        while q:
            self._publish_rates(self.fc.get_angular_rates(q.popleft()))
        self._drain_imu()

    def _publish_rates(self, rates) -> None:
        """One sample of body-frame angular rates on /arati/imu_rates.

        x=pitch_rate, y=roll_rate, z=yaw_rate (rad/s). The flow node buffers
        these and interpolates to each frame-pair for rotation compensation.
        Skips when there is none (no stream, or the board says its AHRS is sick).

        The stamp is the sender's capture time, not `now()`: de-rotation
        subtracts `f*omega*dt`, so transport delay lands directly in the flow
        residual -- 5 ms is 1.6 px at 0.64 rad/s, and Qin & Shen put the whole
        tolerance at 6 ms.

        Measured on this vehicle: the BOARD's ATTITUDE interval is 20.00 ms
        with sd 0.00 while host ARRIVAL is 20.00 ms with sd 6.67 and p2p 35.12.
        All of the jitter is transport. `ClockMap` maps the board's own
        `time_boot_ms` onto host time from one-way pairs, fitted on the LOWER
        ENVELOPE because transport delay is strictly non-negative -- a fit
        through the middle of the cloud measures the mean delay, not the
        offset. Firmware since srot fac0b7e answers MAVLink TIMESYNC too; nothing here asks it yet.

        Falls back to arrival time, loudly, when the mapping is not yet
        established -- an unmapped board clock is not a host clock, and
        publishing it as one would be worse than the jitter it replaces.
        """
        if rates is None:
            return

        stamp_s = None
        board_ms = rates.get('board_ms')
        recv_s = rates.get('host_recv_s')
        if board_ms is not None:
            board_s = board_ms * 1e-3
            if recv_s is not None:
                steps = self._imu_clock.steps
                self._imu_clock.add(board_s, recv_s)
                if self._imu_clock.steps != steps:
                    # The host clock stepped (NTP) or the board rebooted. The
                    # map dropped the other clock's pairs. The sample
                    # watermark, paired attitudes and queued data belong to
                    # that same old epoch and must be discarded with it.
                    self._reset_imu_epoch()
                    self._imu_clock_ok = False
                    self.get_logger().warning(
                        f'[SENS ] clock STEP detected (#{self._imu_clock.steps}): '
                        f'host or board time jumped. IMU stamps on arrival '
                        f'until the board clock is re-mapped (~2 s).')
            now = time.monotonic()
            if now - self._imu_clock_fit_t >= 2.0:
                self._imu_clock_fit_t = now
                self._imu_clock.fit()
            if self._imu_clock.ready:
                stamp_s = self._imu_clock.to_host(board_s)
                # Share it with `/arati/state`, which carries the SAME board
                # sample (yaw, depth) and was stamped on host publish time.
                # Cached here, inside the ready branch, and not after the
                # fallback below: past that point `stamp_s` may be the ARRIVAL
                # time, and caching that as a board stamp would relabel the
                # jitter instead of removing it -- the same lie in a better
                # disguise. Paired with its own monotonic instant so a stale
                # mapping cannot be applied to a fresh state message.
                self._board_stamp = (stamp_s, time.monotonic())
                hist = getattr(self, '_yaw_history', None)
                if hist is not None and (not hist or stamp_s > hist[-1][0]):
                    yaw = float(rates.get('yaw_deg', math.nan))
                    if math.isfinite(yaw):
                        hist.append((stamp_s, yaw))
                    pqr = tuple(float(rates.get(k, math.nan))
                                for k in ('roll_rate', 'pitch_rate', 'yaw_rate'))
                    if all(map(math.isfinite, pqr)):
                        self._rate_history.append((stamp_s, *pqr))
            elif not self._imu_clock_warned:
                self._imu_clock_warned = True
                self.get_logger().info(
                    '[SENS ] imu_rates: board clock not mapped yet, stamping '
                    'on arrival (adds ~6.7 ms sd of transport jitter). '
                    'Mapping needs a few seconds of ATTITUDE.')

        if stamp_s is None:
            stamp_s = recv_s if recv_s is not None else time.time()
        elif not self._imu_clock_ok:
            self._imu_clock_ok = True
            self.get_logger().info(
                f'[SENS ] imu_rates now stamped on the BOARD clock: '
                f'{self._imu_clock}')

        m = self._Vector3Stamped()
        m.header.stamp.sec = int(stamp_s)
        m.header.stamp.nanosec = int((stamp_s - int(stamp_s)) * 1e9)
        m.header.frame_id = _BODY_FRAME
        m.vector.x = rates['pitch_rate']
        m.vector.y = rates['roll_rate']
        m.vector.z = rates['yaw_rate']
        self.imu_rates_publisher.publish(m)

    def _board_velocity_tick(self) -> None:
        """The board's model velocity (VM_V) onto ROS, stamped on the board clock.

        `/arati/board_velocity`: body FRD at the IMU, x and y only; z and the
        angular rows are marked unobserved (-1). Published only for a new board
        sample and only once the board clock is mapped: an arrival stamp would
        carry the link's jitter into the filter's lagged update.
        `/arati/board_velocity/status`, 1 Hz: what carries each axis and
        whether the board streams at all, so silence reads as silence.
        """
        import json
        board = getattr(self.fc, 'board_velocity', None)
        bv = board() if board is not None else None
        now = time.monotonic()
        if bv is not None:
            board_us = int(round(bv['board_s'] * 1e6))
            clock = getattr(self, '_imu_clock', None)
            if board_us != getattr(self, '_board_velocity_us', None) and clock is not None and clock.ready:
                self._board_velocity_us = board_us
                stamp_s = clock.to_host(bv['board_s'])
                m = self._TwistCov()
                m.header.stamp.sec = int(stamp_s)
                m.header.stamp.nanosec = int((stamp_s - int(stamp_s)) * 1e9)
                m.header.frame_id = _BODY_FRAME
                m.twist.twist.linear.x = bv['vx']
                m.twist.twist.linear.y = bv['vy']
                m.twist.twist.linear.z = math.nan
                cov = [0.0] * 36
                var = bv['sigma'] ** 2
                cov[0] = cov[7] = var
                cov[14] = cov[21] = cov[28] = cov[35] = -1.0
                m.twist.covariance = cov
                self.board_velocity_publisher.publish(m)
        self._pos_hold_tick(json)
        if now - getattr(self, '_board_velocity_status_t', 0.0) < 1.0:
            return
        self._board_velocity_status_t = now
        status = {'streaming': bv is not None}
        if bv is not None:
            status.update({k: bv[k] for k in ('source_x', 'source_y', 'carried', 'reversed',
                                              'rpm_input')})
            status.update(vx=round(bv['vx'], 3), vy=round(bv['vy'], 3), sigma=round(bv['sigma'], 3))
            if bv.get('current') is not None:
                status.update(current=[round(c, 4) for c in bv['current']],
                              current_sigma=round(bv['current_sigma'], 4))
        # The flow receiver's record (srot #234): what the board took, gave to
        # control and refused, by cause. Absent, not zero, on older builds.
        rec = getattr(self.fc, 'board_velocity_record', lambda: None)()
        if rec is not None:
            status['receiver'] = rec
        msg = self._BoardVelocityStatus()
        msg.data = json.dumps(status)
        self.board_velocity_status_publisher.publish(msg)

    def _pos_hold_tick(self, json) -> None:
        """/arati/pos_hold on every new board report, and once when the hold stops."""
        report = getattr(self.fc, 'hold_report', None)
        hr = report() if report is not None else None
        key = None if hr is None else (hr['anchor'], hr['reacquisitions'], hr['state'],
                                       hr['capture_board_s'])
        if key == getattr(self, '_pos_hold_key', None):
            return
        self._pos_hold_key = key
        pub = getattr(self, 'pos_hold_publisher', None)
        if pub is None:
            return
        out = {'active': hr is not None, 't': round(time.time(), 3)}
        if hr is not None:
            out.update({k: hr[k] for k in ('anchor', 'reacquisitions', 'kind', 'state', 'loss')})
            out.update(sigma_m=round(hr['sigma_m'], 4), capture_board_s=round(hr['capture_board_s'], 3))
        msg = self._BoardVelocityStatus()
        msg.data = json.dumps(out)
        pub.publish(msg)

    def _reset_imu_epoch(self) -> None:
        """Forget sample ownership when ClockMap declares a discontinuity.

        The fast callback group serializes this with `_drain_imu`. Reader
        queues may receive new samples while they are cleared; until the map
        refits, `_drain_imu` already refuses their unmapped IMU timestamps.
        """
        self._imu_last_ms = None
        self._att_by_ms = {}
        self._board_stamp = None
        for name in ('_imu_q', '_att_q', '_rate_q'):
            queue = getattr(self, name, None)
            if queue is not None:
                queue.clear()

    def _drain_imu(self) -> None:
        """Publish every queued SCALED_IMU2 once, paired with its own ATTITUDE.

        Pairs by `time_boot_ms`: both are packed from one firmware tick, but
        the wire order is not a contract, so the cached ATTITUDE at the moment
        SCALED_IMU2 arrives may be the previous tick's. Each sample is stamped
        from ITS OWN board time, never the tick's.
        """
        q, aq = getattr(self, '_imu_q', None), getattr(self, '_att_q', None)
        if q is None or aq is None:
            return
        if not self._imu_clock.ready:
            q.clear()                    # no board-clock stamp to give them
            return
        atts = {}
        while aq:
            a = aq.popleft()
            atts[getattr(a, 'time_boot_ms', None)] = a
        self._att_by_ms = getattr(self, '_att_by_ms', {})
        self._att_by_ms.update(atts)
        if len(self._att_by_ms) > 64:
            for k in sorted(k for k in self._att_by_ms if k is not None)[:-32]:
                del self._att_by_ms[k]
        while q:
            imu = q.popleft()
            ms = getattr(imu, 'time_boot_ms', None)
            if ms is None or (self._imu_last_ms is not None and ms <= self._imu_last_ms):
                continue
            att = self._att_by_ms.get(ms)
            if att is None:
                # previous tick's attitude, never a later one
                older = [k for k in self._att_by_ms if k is not None and k < ms]
                att = self._att_by_ms[max(older)] if older else None
            self._imu_last_ms = ms
            self._publish_imu(self._imu_clock.to_host(ms * 1e-3),
                              imu_msg=imu, att_msg=att)

    def _publish_imu(self, stamp_s: float, imu_msg=None, att_msg=None) -> None:
        """Publish the 6-DoF sample on `/arati/imu`, on the SAME mapped stamp.

        FRAME: body FRD, world NED -- MAVLink's and the board's, NOT ROS
        REP-103 (FLU/ENU). Everything that meets this topic is FRD already:
        flow velocity (+y right), the command model (starboard), course
        bearings, MANUAL_CONTROL. One convention end to end beats a REP-103
        conversion at each of those, any one of which can be missed silently.

        Shares `_imu_rates_tick`'s clock work rather than fitting a second
        `ClockMap`: ATTITUDE and SCALED_IMU2 are packed from one `Snap` in the
        same firmware tick (`mav_stream.cpp`), so they are the same instant and
        giving them two independently-fitted mappings would invent a lag
        between two halves of one sample.

        Silently absent when the board says the IMU is unhealthy -- a filter that gets no message coasts,
        which is correct; one that gets zeros integrates a lie.
        """
        getter = getattr(self.fc, 'get_imu', None)
        if getter is None:
            return
        imu = getter() if imu_msg is None else getter(imu_msg=imu_msg, att_msg=att_msg)
        # accel None = the board's accel frame is not proven yet (SrotFC).
        # Publishing without it would hand the filter gravity in the wrong axes.
        if imu is None or imu.get('accel') is None:
            return
        msg = self._Imu()
        msg.header.stamp.sec = int(stamp_s)
        msg.header.stamp.nanosec = int((stamp_s - int(stamp_s)) * 1e9)
        msg.header.frame_id = _BODY_FRAME
        msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z = imu['gyro']
        (msg.linear_acceleration.x, msg.linear_acceleration.y,
         msg.linear_acceleration.z) = imu['accel']
        # The board's own attitude, and this is the whole point of the split.
        # It fuses the BNO085 at 500 Hz with the sensor on its own I2C bus and
        # holds heading to under 0.01 deg/min at rest (measured). Propagating
        # attitude again on the companion, from a gyro arriving at 50 Hz over a
        # serial link with nothing aiding it, is strictly worse -- and measured
        # on the vehicle it DIVERGED: an unaided inertial solution grows
        # through the gravity coupling, and the depth update's gain then pumps
        # that error into x and y. 7.1e6 m in 35 s.
        #
        # So the board owns attitude and the companion owns position. -1 in
        # element 0 stays the ROS "no data" convention for a board that cannot
        # supply it; the variance is the BNO's datasheet drift, not a guess
        # dressed as one.
        rpy = imu.get('rpy')
        if rpy is None:
            msg.orientation_covariance[0] = -1.0
            # Say so, once. Without the board's attitude the filter propagates
            # its own from a 50 Hz gyro with nothing aiding it, and that was
            # MEASURED to diverge to 7.1e6 m in 35 s. Publishing a valid
            # message with the orientation quietly marked absent is exactly
            # the failure this stack keeps repeating: the consumer degrades
            # correctly and nobody is told the degraded path is live.
            if not self._imu_rpy_warned:
                self._imu_rpy_warned = True
                self.get_logger().warning(
                    '[SENS ] /arati/imu carries NO orientation: the backend '
                    'gave no attitude with the inertial sample. Localization '
                    'will propagate attitude itself and WILL drift.')
        else:
            qw, qx, qy, qz = _quat_from_rpy(*rpy)
            msg.orientation.w, msg.orientation.x = qw, qx
            msg.orientation.y, msg.orientation.z = qy, qz
            var = math.radians(0.5) ** 2
            msg.orientation_covariance[0] = var
            msg.orientation_covariance[4] = var
            msg.orientation_covariance[8] = var
        self.imu_publisher.publish(msg)

    def _effective_yaw_deg(self, attitude):
        """Return ``(yaw_deg, label)`` -- the SAME yaw the verbs read:
        ``yaw_source.read_yaw()``, or ``(None, 'N/A')`` when it is stale.

        No fallback to the cached attitude. None is how the source says
        STALE (250 ms). Falling through to ``attitude['yaw']`` undid that gate
        one line later: after a USB drop /arati/state kept publishing the
        last yaw pymavlink ever cached. Absent is absent -- NaN downstream.
        The board also reports NaN yaw when its IMU is unhealthy; that is
        absence too, and NaN comparisons are silently False in every guard.
        """
        yaw = self.yaw_source.read_yaw()
        if yaw is None or math.isnan(float(yaw)):
            return None, 'N/A'
        return float(yaw), 'AHRS'

    def _keep_stream_rates(self, rates: dict) -> None:
        """Ask again for a stream that arrives far slower than it was asked for.

        The request is one unacknowledged frame, and the board keeps ONE table
        of rates for every client, so a lost frame or another ground station
        leaves ATTITUDE at 10 Hz, and nothing said so after the startup check.
        Three slow seconds in a row, then once every ten: a link too full to
        carry the rate is not helped by more requests. Never during a verb,
        whose own answer shares the ACK slot.
        """
        measured = {mid: rates.get(name, 0.0) for mid, name in RATE_WATCH.items()} if rates else {}
        slow = rates_to_ask_again({m: SROT_MESSAGE_RATES[m] for m in RATE_WATCH}, measured)
        self._slow_ticks = getattr(self, '_slow_ticks', 0) + 1 if slow else 0
        if self._slow_ticks % 10 != 3 or self.command_active:
            return
        for mid in slow:
            self.fc.set_message_rate(mid, SROT_MESSAGE_RATES[mid])
        self.get_logger().warning('[SROT ] asked again for stream rates: ' + ', '.join(
            f'{RATE_WATCH[m]} {measured[m]:.0f} of {SROT_MESSAGE_RATES[m]} Hz' for m in slow))

    def board_link_tick(self) -> None:
        """`/arati/board_link`: what the link carries, once a second (link_meter.py)."""
        from arati_interfaces.msg import BoardLink, MessageRate, NamedValue
        from .link_meter import LINE_BYTES_PER_S
        bps, rates = self._link_meter.read(time.monotonic())
        msg = BoardLink()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.bytes_per_s = float(bps)
        msg.capacity_bytes_per_s = float(LINE_BYTES_PER_S)
        msg.board_drop_pct = float(self._link_meter.drop_pct)
        msg.board_errors = float(self._link_meter.errors)
        lost, sent = self._link_meter.read_loss(time.monotonic())
        msg.host_lost_pct = 100.0 * lost / sent if sent else math.nan
        msg.host_bad_per_s = self._link_meter.read_bad(time.monotonic()) / self._link_meter.window_s
        self._keep_stream_rates(rates)
        msg.rates = [MessageRate(type=k, hz=float(v)) for k, v in rates.items()]
        msg.named = [NamedValue(name=k, value=math.nan if v is None else float(v),
                                age_s=float(age))
                     for k, (v, age) in sorted(self.fc.named_values().items())]
        self.board_link_publisher.publish(msg)

    def hold_score_tick(self) -> None:
        """`/arati/hold_score`: the last 20 s of CTRL_TRACE against the water bars.

        JSON, once a second: `trace` false (with why) when no trace arrived in 2 s,
        otherwise the window, armed, each LIVE measure with its bar, and per output
        the step sd and reversals. The window restarts on arming and disarming, so a
        dive is never scored with the deck before it.
        """
        import json
        from arati_control.fc import srot_protocol as sp
        from arati_control import hold_score as hs
        q = getattr(self, '_trace_q', None)
        hold = getattr(self, '_live_hold', None)
        if q is None or hold is None:
            return
        armed = bool(self.fc.is_armed())
        if armed != self._hold_armed:
            hold.clear()
            self._hold_armed = armed
        while q:
            m = q.popleft()
            if int(getattr(m, 'array_id', -1)) == sp.CTRL_TRACE_ARRAY_ID:
                hold.add(getattr(m, 'time_usec', 0) / 1e6, m.data)
                self._hold_heard = time.monotonic()
        out = {'armed': armed, 'bars': {k: hs.BARS[k] for k in hs.LIVE}}
        if time.monotonic() - getattr(self, '_hold_heard', -math.inf) > 2.0:
            out.update(trace=False, why='no CTRL_TRACE from the board: set CTRL_TRACE 1 to score holds')
        else:
            s = hold.score()
            out['trace'] = True
            if s is None:
                out['why'] = f'collecting: {hs.MIN_SPAN_S:.0f} s of trace before a score'
            else:
                def fin(v):
                    return v if math.isfinite(v) else None   # JSON has no NaN; null is absent
                out.update(span_s=round(s['span_s'], 1), depth_m=fin(s['depth_m']),
                           values={k: fin(s[k]) for k in hs.LIVE},
                           per_output={str(k): [fin(a), fin(b)] for k, (a, b) in s['per_output'].items()})
        self.hold_score_publisher.publish(self._String(data=json.dumps(out, allow_nan=False)))

    def _note_armed_marker(self) -> None:
        """Keep the file the port's owner reads before it reopens the port."""
        marker = getattr(self, '_armed_marker', None)
        if marker is None:
            from .armed_marker import ArmedMarker
            marker = self._armed_marker = ArmedMarker()
        before = marker.failed
        marker.note(self.fc.armed_state())
        if marker.failed and not before:
            self.get_logger().warning(
                f'[SROT ] cannot write {marker.path} ({marker.failed}): if the serial router '
                f'dies while armed, its restart will reset the board')

    def telemetry_tick(self):
        attitude = self.fc.get_attitude()
        battery  = self.fc.get_battery()
        mode     = self.fc.get_mode()
        armed    = self.fc.is_armed()
        self._note_armed_marker()

        yaw_deg, yaw_label = self._effective_yaw_deg(attitude)

        self._fast_armed  = bool(armed)
        self._fast_mode   = mode or ''
        self._fast_batt_v = float(battery['voltage']) if battery else math.nan

        # A claim that was never confirmed by execute_callback is a leak, and a
        # leaked gate rejects every later verb in silence. Clear it and say so.
        leaked = self._gate.reap_stale()
        if leaked is not None:
            self.get_logger().error(
                f'[ACT  ] gate claim for {leaked!r} was never confirmed by '
                f'execute_callback and has been released after '
                f'{COMMAND_GATE_STALE_S:.0f} s. Goals were being rejected for a '
                f'command that never ran -- this should not happen; capture the log.')

        self._maybe_print_state(attitude, battery, mode, armed, yaw_deg, yaw_label)
        self._publish_state(attitude, battery, mode, armed, yaw_deg)
        self._publish_srot_telemetry()

    def _reapply_srot_config(self) -> None:
        """Re-push the board configuration that a reboot cleared (B43).

        Deliberately only the two things a reboot silently loses and that we set
        ourselves. Not a full re-run of `_srot_preflight_reads`: the behaviour-rev
        and yaw-reference CHECKS are diagnostics whose answers cannot change
        across a reboot of the same firmware, and re-running their round-trips
        from a 2 Hz telemetry tick would add link traffic for no information.
        """
        try:
            for msg_id, hz in SROT_MESSAGE_RATES.items():
                self.fc.set_message_rate(msg_id, hz)
            gain_ok = self.fc.set_default_gain()
        except Exception as exc:                     # noqa: BLE001 -- best-effort
            self.get_logger().error(
                f'[SROT ] reconfigure after reboot FAILED: {exc!r}. The board is '
                f'running compiled defaults: MANUAL_CONTROL at half authority and '
                f'reduced stream rates.')
            return
        if gain_ok:
            self.get_logger().warning(
                '[SROT ] board restarted -- stream rates re-applied, and JS_GAIN_DEFAULT '
                'on firmware below rev 24, where anything commanded between the '
                'reboot and now ran at half MANUAL_CONTROL authority.')
        else:
            self.get_logger().error(
                '[SROT ] board restarted and JS_GAIN_DEFAULT could NOT be '
                're-applied -- every MANUAL_CONTROL is at HALF authority until it '
                'is. Vision alignment and the arrival brake will under-correct.')

    def _publish_srot_telemetry(self):
        """Surface the parts of SrotFC.telemetry() that nothing else reads.

        `telemetry()` was fully implemented and had no production caller -- the
        manager reads the vehicle through the summary getters
        (get_attitude/get_battery/...), which have no RPM or leak. So the decode
        work, including the ESC_TELEMETRY fallback, went nowhere.
        """
        # An unplanned FC restart, checked here for the same reason `telemetry()`
        # is: `check_for_reboot()` was fully implemented, documented and unit
        # tested, and called by NOTHING outside its own test. A detector nobody
        # runs is not a detector.
        #
        # It matters most exactly where it was missing. After a reboot the board
        # is DISARMED, in its boot mode, with every setpoint cleared and stream
        # rates back to compiled defaults -- while the mission carries on issuing
        # verbs to a vehicle that is no longer the one it configured. Each verb
        # then fails in its own way, none of them naming the cause.
        #
        # So the active command is ABORTED rather than merely logged: a mission
        # step that continues here is steering nothing, and the fail-safe default
        # is to stop and let the operator see why.
        if self.fc.check_for_reboot():          # logs the cause itself
            if self.command_active:
                self.get_logger().error(
                    '[ACT  ] aborting the active command -- the board restarted '
                    'under it, so it is disarmed and no longer configured')
                self.arati.request_abort()
            # ...and RECONFIGURE it (B43). Aborting the running command was only
            # half the job: the very next verb ran on a board still holding its
            # COMPILED DEFAULTS, and both losses are silent.
            #
            #   JS_GAIN_DEFAULT reverts to 0.5, so every MANUAL_CONTROL -- i.e.
            #   every vision align and every brake -- runs at HALF authority. The
            #   hull just corrects more weakly; nothing reports it.
            #
            #   Stream rates revert to the compiled defaults, so ATTITUDE drops
            #   ~55 Hz -> ~11 Hz. The vision loop's freshness decay then bleeds
            #   translational authority away on a link that looks fine.
            #
            # Neither is visible in any log, and this comment's own predecessor
            # already said the board was "no longer configured" while nothing
            # acted on that.
            self._reapply_srot_config()

        try:
            tel = self.fc.telemetry()
        except Exception as exc:                      # noqa: BLE001 -- telemetry is best-effort
            self.get_logger().debug(f'[TELEM] srot telemetry read failed: {exc!r}')
            return

        # ESC presence includes extended telemetry. Also require at least
        # one measured speed. A measured zero is a publishable value.
        present, _lost = getattr(self.fc, 'esc_presence', lambda: (None, set()))()
        if (tel.rpm and present and self.esc_rpm_publisher is not None
                and any(r is not None for r in tel.rpm)):
            msg = self._Int32MultiArray()
            # Preserve channel indices. INT32_MIN cannot be an ESC speed.
            msg.data = [int(r) if r is not None else -2147483648 for r in tel.rpm]
            self.esc_rpm_publisher.publish(msg)
        temps = esc_temp_row(getattr(tel, 'esc_temp_c', ()))
        if temps and getattr(self, 'esc_temp_publisher', None) is not None:
            msg = self._Float32MultiArray()
            msg.data = temps
            self.esc_temp_publisher.publish(msg)
        self._publish_flare_order()
        self._vel_uplink_watchdog()

        # LEAK is edge-latched, not spammed: the board streams it as a
        # NAMED_VALUE_FLOAT and this tick runs at 2 Hz, so an un-latched log would
        # repeat every 500 ms for the rest of the dive.
        #
        # Read it as ADVISORY. SROT multiplexes MV_STATE / LEAK / WTEMP / GAIN onto
        # one msgid and pymavlink's cache keeps only the newest message of a type,
        # so any single poll has roughly a 1-in-N chance of being the one we want --
        # a missed leak here is expected and is NOT a safety mechanism. The board's
        # own leak failsafe surfaces the vehicle regardless; this is for the
        # operator. (Raised upstream: LEAK wants its own message or a SYS_STATUS
        # sensor-health bit.)
        self._maybe_print_srot_block(tel)

        if tel.leak and not self._leak_latched:
            self._leak_latched = True
            self.get_logger().error(
                '[TELEM] LEAK reported by the board -- it surfaces on its own '
                'failsafe; abort the mission and recover the vehicle')
        elif not tel.leak:
            self._leak_latched = False

    @staticmethod
    def _tel(value, fmt='{:.2f}', suffix=''):
        """Render a telemetry numeric, or `--` when absent. NEVER renders absence as 0.

        Delegates to `srot_format` so this log block, `connect`, its dashboard and
        `--json` all format identically. They drifted once already -- the board shows a
        0..360 heading and one path was printing the raw signed value.
        """
        return _sfmt.fmt(value, fmt, suffix)

    def _log_srot_changes(self, tel):
        """One line per meaningful CHANGE, alongside the periodic block.

        The periodic block is a continuous trace you correlate against what the vehicle
        did; this is the opposite view -- what changed while nobody was watching. A mode
        flip or a sensor going absent is a single line here instead of something you have
        to spot by diffing two identical-looking blocks a minute apart.

        Absent <-> present transitions are included on purpose: the board SUPPRESSES
        values it cannot stand behind, so a barometer that stops being reported is the
        board telling you something, and a change log that only watches numbers move
        would never mention it.
        """
        fields = {
            'armed': tel.armed,
            'mode': tel.mode or None,
            'heading_deg': tel.yaw_deg if not math.isnan(tel.yaw_deg) else None,
            'depth_m': tel.depth_m if not math.isnan(tel.depth_m) else None,
            'battery_v': tel.battery_voltage,
            'thruster_v': tel.thruster_voltage,
            'water_temp_c': tel.water_temp_c,
            'depth_out': tel.depth_out,
            'depth_err_m': tel.depth_err_m,
            'mag_accuracy': tel.mag_accuracy,
            'leak': tel.leak,
            'kill': tel.kill_switch,
        }
        for lvl, _field, msg in _schg.diff(self._srot_prev_fields, fields):
            line = f'[SROT ] ~ {msg}'
            if lvl == 'CRIT':
                self.get_logger().error(line)
            elif lvl == 'WARN':
                self.get_logger().warn(line)
            else:
                self.get_logger().info(line)
        self._srot_prev_fields = fields

    def _maybe_print_srot_block(self, tel):
        """The verbose SROT telemetry block -- everything the summary getters omit.

        Rate-limited by `srot_telemetry_period_s` (0 disables). This is deliberately
        periodic rather than on-change: for the first water test the operator wants a
        continuous trace they can correlate against what the vehicle physically did,
        and an on-change filter hides "nothing is changing", which for a depth loop is
        itself the interesting observation.
        """
        if self._srot_block_period <= 0:
            return
        now = time.time()
        if now - self._srot_block_last < self._srot_block_period:
            return
        self._srot_block_last = now

        self._log_srot_changes(tel)

        rpm = _sfmt.rpm_row(tel.rpm)
        etemp = _sfmt.esc_temp_row(tel.esc_temp_c)
        self.get_logger().info(
            f'[SROT ] BAT main {self._tel(tel.battery_voltage, "{:5.2f}", "V")} | '
            f'thruster {self._tel(tel.thruster_voltage, "{:5.2f}", "V")} | '
            f'DEPTH {self._tel(tel.depth_m, "{:+.2f}", "m")} '
            f'err {self._tel(tel.depth_err_m, "{:+.2f}", "m")} '
            f'out {self._tel(tel.depth_out, "{:+.2f}")} '
            f'vel {self._tel(getattr(tel, "depth_vel_mps", math.nan), "{:+.2f}", "m/s")} | '
            f'WTEMP {self._tel(tel.water_temp_c, "{:.1f}", "C")} | '
            f'MAGACC {self._tel(tel.mag_accuracy, "{:.0f}")} | '
            f'LEAK {"--" if tel.leak is None else ("WET" if tel.leak else "dry")} | '
            f'KILL {_kill_text(tel.kill_switch, getattr(tel, "kill_fault", None))}')
        self.get_logger().info(f'[SROT ] RPM  {rpm}')
        if tel.esc_temp_c:
            self.get_logger().info(f'[SROT ] ESC°C{etemp}')

        # A depth loop saturated while DISARMED is the pre-arm tell that arming would
        # command full vertical thrust (mixer throttle column = -1 on all 4 verticals).
        if (not tel.armed and not math.isnan(tel.depth_out)
                and abs(tel.depth_out) >= _SROT_DEPTH_OUT_WARN):
            self.get_logger().error(
                f'[SROT ] DEPTH LOOP SATURATED while disarmed (out='
                f'{tel.depth_out:+.2f}, err={self._tel(tel.depth_err_m, "{:+.2f}", "m")}) '
                f'-- arming would command FULL vertical thrust. Check the barometer.')

    def _maybe_print_state(self, attitude, battery, mode, armed, yaw_deg, yaw_label):
        now  = time.time()
        prev = self.prev_state
        changed = (
            prev.get('arm')  != armed
            or prev.get('mode') != mode
            or abs(prev.get('yaw',   0)
                   - (yaw_deg if yaw_deg is not None else 0)) > YAW_CHANGE_THRESH
            or abs(prev.get('depth', 0)
                   - (attitude['depth'] if attitude else 0)) > DEPTH_CHANGE_THRESH
            or abs(prev.get('bat',   0)
                   - (battery['voltage'] if battery else 0)) > BAT_CHANGE_THRESH
            or (now - self.last_print_time) > FORCE_PRINT_SECONDS
        )
        if not changed:
            return

        arm_str   = 'ARM' if armed  else '---'
        if yaw_deg is not None:
            yaw_str = f'{yaw_deg:6.1f} ({yaw_label})'
        else:
            yaw_str = '   N/A'
        # Through the shared formatter: a NaN depth is ABSENT (the board suppresses
        # what it cannot stand behind), and `+nanm` on an operator's screen is neither
        # a reading nor a legible way to say "no barometer".
        depth_str = (_sfmt.fmt(attitude['depth'], '{:+6.2f}', 'm') if attitude
                     else '   N/A')
        bat_str   = (_sfmt.fmt(battery['voltage'], '{:5.1f}', 'V') if battery
                     else '  N/A')
        self.get_logger().info(
            f'[STATE] {arm_str} | {mode:<10} | '
            f'YAW:{yaw_str} | DEPTH:{depth_str} | BAT:{bat_str}')
        self.prev_state = {
            'arm':   armed, 'mode': mode,
            'yaw':   yaw_deg if yaw_deg is not None else 0,
            'depth': attitude['depth']  if attitude else 0,
            'bat':   battery['voltage'] if battery else 0,
        }
        self.last_print_time = now

    def _state_stamp(self):
        """Board capture time for `/arati/state`, or host time if unmapped.

        `/arati/state` carries yaw and depth, which ORIGINATE ON THE BOARD and
        were stamped with the instant the host got round to publishing. The
        board's own interval has sd 0.00 ms where arrival has sd 6.67 and p2p
        35.12 -- so the stamp described the transport, not the measurement.

        `flow_node` reads depth from this topic and differences it over time
        (`_vz_down`), which put that jitter straight into a vertical speed.
        `ClockMap` is already fitted here for `/arati/imu_rates`; this is the
        same mapping applied to the other stream that needs it.
        """
        bs = self._board_stamp
        if bs is not None and (time.monotonic() - bs[1]) <= self._BOARD_STAMP_MAX_AGE_S:
            sec = int(bs[0])
            stamp = self.get_clock().now().to_msg()
            stamp.sec = sec
            stamp.nanosec = int((bs[0] - sec) * 1e9)
            return stamp
        return self.get_clock().now().to_msg()

    def _publish_move_report(self):
        """20 Hz: the board's running move, or '' and NaN between moves (#615)."""
        report = getattr(self.fc, 'move_report', None)
        if report is None:
            return                       # backend reports no move phase
        msg = self._MoveReport()
        msg.header.stamp = self._state_stamp()
        msg.header.frame_id = _BODY_FRAME
        msg.phase, msg.type, prog = report()
        msg.progress = float(prog)
        self.move_report_publisher.publish(msg)

    def _publish_state(self, attitude, battery, mode, armed, yaw_deg):
        if attitude is None and battery is None:
            return
        msg = AratiState()
        msg.header.stamp    = self._state_stamp()
        msg.header.frame_id = _BODY_FRAME
        msg.armed           = bool(armed)
        msg.mode            = mode if mode else ''
        # Publish the yaw the verbs read, so downstream consumers of
        # /arati/state see the same number as [STATE].
        msg.yaw_deg         = float(yaw_deg) if yaw_deg is not None else math.nan
        msg.depth_m         = float(attitude['depth'])  if attitude else math.nan
        msg.battery_voltage = float(battery['voltage']) if battery  else math.nan
        self.state_publisher.publish(msg)
        self._publish_held_heading()
        from sensor_msgs.msg import BatteryState
        pack = BatteryState()
        pack.header = msg.header
        pack.voltage = _thruster_v(self.fc)
        pack.current = pack.charge = pack.capacity = pack.design_capacity = math.nan
        pack.percentage = pack.temperature = math.nan
        pack.present = math.isfinite(pack.voltage)
        self.thruster_pack_publisher.publish(pack)
        from arati_interfaces.msg import AratiSafety
        safety = AratiSafety()
        safety.header = msg.header
        safety.leak, safety.kill_switch, safety.baro, safety.baro_text = safety_of(self.fc)
        self.safety_publisher.publish(safety)
