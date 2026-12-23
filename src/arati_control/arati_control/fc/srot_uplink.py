"""What the host tells the board it sees: a vision target, a speed, a position.

The vision uplinks (LANDING_TARGET, VISION_SPEED_ESTIMATE,
VISION_POSITION_ESTIMATE). Each is off unless its launch switch is on
(`velocity_uplink`, `position_uplink`).

Mixed into `SrotFC`.
"""
from __future__ import annotations

import math
import time
from typing import Optional

from . import srot_protocol as sp

# Body rates older than this are not the turn the flow sample saw: ATTITUDE
# arrives every 20 ms, so 0.1 s is five missed frames.
LEVER_RATES_MAX_AGE_S = 0.1


def overlap_variance(var: float, window_s: float, spacing_s: float) -> float:
    """The variance to send for one sample of a sliding window.

    Consecutive samples share all but `spacing_s` of their `window_s`, and the
    board's estimator treats each as independent, so sending the sample's own
    variance would give it window / spacing times the evidence the pixels hold.
    Inflated by that factor (never below 1, so a sample after a gap is not), the
    board receives per second what non-overlapping windows gave it. The board's
    floor is applied first: it would clamp a smaller value, and the inflation of a
    clamped value is the part that matters (measured-bars §134).
    """
    var = float(var)
    if not (math.isfinite(var) and var > 0.0):
        return var          # a bad variance stays bad: the sender refuses it
    floored = max(var, sp.VEL_SAMPLE_VAR_FLOOR)
    if not (window_s > 0.0 and spacing_s > 0.0):
        return floored
    return floored * max(1.0, window_s / spacing_s)


def remove_lever_arm(vx: float, vy: float, rates: Optional[dict], arm):
    """The downward camera's velocity moved to the IMU, the board's origin.

    The lens is not on the pivot, so a turn moves it: v_cam = v_imu + omega x r,
    with r the IMU-to-camera arm in body FRD (`frames.yaml imu_to.downward_cam`)
    and omega the body rates. The localization filter removes this in its own
    update (`inekf.update_body_velocity_xy`); the board's velocity estimator
    does not, so a sample sent raw reads every yaw turn and every arc as
    sideways motion: 0.125 m/s at 0.5 rad/s for a lens 0.25 m from the IMU.

    Returns (vx, vy, why): `why` is '' when corrected, 'arm not measured' when
    there is no arm (the sample is returned unchanged), or a refusal when the
    arm is known but the rates are missing or stale, because a raw sample in a
    turn is wrong by an amount we know and cannot remove.
    """
    if arm is None:
        return vx, vy, 'arm not measured'
    if not rates:
        return None, None, 'no body rates for the lever arm'
    age = rates.get('age_s')
    if age is None or not math.isfinite(age) or age > LEVER_RATES_MAX_AGE_S:
        return None, None, 'body rates stale for the lever arm'
    p, q, r = (float(rates.get(k, math.nan)) for k in ('roll_rate', 'pitch_rate', 'yaw_rate'))
    if not all(math.isfinite(x) for x in (p, q, r)):
        return None, None, 'body rates not finite'
    rx, ry, rz = (float(c) for c in arm)
    # omega x r, x and y rows: the camera measures no vertical velocity.
    return vx - (q * rz - r * ry), vy - (r * rx - p * rz), ''


class SrotUplink:
    """The uplink part of `SrotFC` (see the module docstring)."""

    # LANDING_TARGET (149) -- the vision uplink `VISION_API.md` specifies.
    #
    # The board does not consume this yet. Verified in the firmware source:
    # `mav_commands::handle()` has no MAVLINK_MSG_ID_LANDING_TARGET case, so the
    # message is parsed and silently dropped, and `MAV_CMD_SROT_VISION` (31001)
    # returns MAV_RESULT_UNSUPPORTED. Their spec says so itself: "Status:
    # specification, not yet implemented."
    #
    # It is built now anyway, and default-off, because the firmware side's named
    # blocker was a measured camera FOV -- which we now have. Shipping the
    # producer lets them implement against a stream they can actually watch,
    # rather than against prose.
    _LANDING_TARGET_TYPE_VISION_OTHER = 3
    _MAV_FRAME_BODY_FRD = 12

    def send_landing_target(self, bearing, *, target_num: int = 0,
                            distance_m: float = 0.0,
                            coasted: bool = False,
                            gap_age_s: float = 0.0,
                            board_capture_s: Optional[float] = None) -> None:
        """Publish one selected target as a body-frame bearing. Fire-and-forget.

        `board_capture_s`: When the frame was exposed, on the board's clock.
        A bearing is already tens of ms old when it lands, and the link adds a
        variable delay on top (arrival jitter measured at 6.67 ms sd, 35 ms
        p2p). The board holds its gyro at 500 Hz, so given the capture instant
        in its OWN `time_boot_ms` base it can de-rotate the bearing exactly by
        the angle it turned since -- something no host-side estimate matches.
        The host knows that instant because `ClockMap` already maps board time
        to host time; this is the inverse. When given, `time_usec` carries it
        (microseconds since board boot) and `z` = `UPLINK_TIME_BOARD` says so,
        so a receiver can never mistake it for the old advisory host stamp.
        None (clock map not fitted) keeps the previous bytes exactly.

        `bearing` is a `arati_control.bearing.Bearing`. One message per frame
        for the ONE currently-selected target: the board never sees candidate
        boxes and never does data association, which is deliberate -- that is
        the host's job and it is where the class filter, the coast and the
        continuity lock live.

        Absence of a message is the only loss signal. There is no "lost" flag in
        the spec: a detector that sees nothing simply stops sending, and the
        board ages the last one out. So a caller must NOT keep re-sending a
        stale bearing to "hold" a target -- that is indistinguishable from a
        live one and defeats the board's staleness timer, which is the entire
        safety mechanism on this path.

        A non-finite field is dropped rather than sent. NaN on this wire would
        reach a 500 Hz control loop.

        `coasted` and `gap_age_s` ride the message's spare x/y fields, which the
        spec leaves undefined and we were sending as literal 0.0. They matter
        because the board can only age a target from ITS OWN receipt time: it
        cannot see that what just arrived is a Kalman prediction of a track
        whose last real detection was 0.35 s ago. Without them a coasted target
        is DOUBLE-DECAYED -- once by our coast authority and again by the
        board's staleness -- roughly twice as fast, so a coast we still consider
        live at 0.6 s is long dead on their side.

        Costs nothing today: the board parses msgid 149 and drops it. It becomes
        a latent bug the moment staleness is implemented, which is exactly when
        nobody would think to look here. Proposed upstream in PR #2 §4.
        """
        vals = (bearing.angle_x, bearing.angle_y, bearing.size_x, bearing.size_y)
        if not all(math.isfinite(float(v)) for v in vals):
            self._log_info('[SROT ] landing_target: non-finite bearing, dropped')
            return
        on_board = (board_capture_s is not None
                    and math.isfinite(board_capture_s) and board_capture_s > 0.0)
        with self._tx_lock:
            self.master.mav.landing_target_send(
                (int(board_capture_s * 1e6) if on_board
                 else int(time.time() * 1e6)),   # advisory host stamp otherwise
                int(target_num) & 0xFF,
                self._MAV_FRAME_BODY_FRD,
                float(bearing.angle_x), float(bearing.angle_y),
                float(distance_m),               # 0 = unknown
                float(bearing.size_x), float(bearing.size_y),
                # x = coasted flag, y = seconds since the last REAL detection.
                # z = which clock time_usec is on (see the docstring).
                1.0 if coasted else 0.0,
                float(max(0.0, gap_age_s)) if math.isfinite(gap_age_s) else 0.0,
                sp.UPLINK_TIME_BOARD if on_board else 0.0, (0.0, 0.0, 0.0, 0.0),
                self._LANDING_TARGET_TYPE_VISION_OTHER,
                0)                               # position_valid = 0, angle-only

    def send_speed_estimate(self, vx: float, vy: float, var_x: float,
                            var_y: float, board_s: Optional[float]) -> bool:
        """Our filtered BODY velocity to the board, as VISION_SPEED_ESTIMATE (103).

        The PI measures, the board closes the loop. A distance move is an
        integral of velocity along the leg. The board can integrate at 500 Hz
        against its own fused heading between our 10 Hz updates; the host
        cannot close that loop through a 115200-baud link with 35 ms p2p
        arrival jitter. So this sends the one thing only the Pi has -- velocity
        over ground, from flow + the command model through the RIEKF -- and
        nothing else.

        FRAME: body FRD (x forward, y right), NOT the local frame the MAVLink
        spec names for 103, stated in the upstream PR. z is unobserved by a
        downward camera and says so with an enormous variance, never a
        confident 0.

        `usec` is the estimate's instant on the BOARD clock. Without a fitted
        `ClockMap` there is no honest stamp, so nothing is sent: an unstamped
        velocity lets the board integrate it at the wrong instant, which is a
        distance error that grows with every update.

        Returns whether it was sent. Non-finite input is refused, not clamped.
        """
        vals = (vx, vy, var_x, var_y)
        if board_s is None or not (math.isfinite(board_s) and board_s > 0.0):
            return False
        if not all(math.isfinite(float(v)) for v in vals) or var_x <= 0.0 or var_y <= 0.0:
            return False
        cov = (float(var_x), 0.0, 0.0,
               0.0, float(var_y), 0.0,
               0.0, 0.0, sp.SPEED_Z_UNOBSERVED_VAR)
        with self._tx_lock:
            self.master.mav.vision_speed_estimate_send(
                int(board_s * 1e6), float(vx), float(vy), 0.0, cov, 0)
        return True

    def send_flow_velocity(self, vx: float, vy: float, var_x: float,
                           var_y: float, board_s: Optional[float]) -> bool:
        """One downward-camera flow measurement to a board that asked for it.

        Message 103 again, with two differences from `send_speed_estimate`. It
        is the camera's measurement over one interval with the variance computed
        for that interval, because the board weighs each sample by it. And it
        leaves as the camera component (`FLOW_SOURCE_COMPID`), which is how the
        board tells it from our filter's output and the only source it accepts
        (srot-control-board#132).

        `board_s` is the capture instant on the board clock. Returns whether it
        was sent; non-finite input and a missing stamp are refused, not clamped.
        """
        vals = (vx, vy, var_x, var_y)
        if board_s is None or not (math.isfinite(board_s) and board_s > 0.0):
            return False
        if not all(math.isfinite(float(v)) for v in vals) or var_x <= 0.0 or var_y <= 0.0:
            return False
        cov = (float(var_x), 0.0, 0.0,
               0.0, float(var_y), 0.0,
               0.0, 0.0, sp.SPEED_Z_UNOBSERVED_VAR)
        with self._tx_lock:
            # One link, two senders. The source component is set for this frame
            # alone and put back under the same lock, so no other message can
            # leave as the camera.
            mav = self.master.mav
            ours = getattr(mav, 'srcComponent', sp.SOURCE_COMPID)
            mav.srcComponent = sp.FLOW_SOURCE_COMPID
            try:
                mav.vision_speed_estimate_send(
                    int(board_s * 1e6), float(vx), float(vy), 0.0, cov, 0)
            finally:
                mav.srcComponent = ours
        return True

    def note_flow_ingest(self) -> None:
        """The board announced that it ingests camera flow (FLOW_CAP)."""
        self._flow_ingest_mono = time.monotonic()

    def ingests_flow(self) -> bool:
        """Whether the board said so within the last three announcements."""
        heard = getattr(self, '_flow_ingest_mono', None)
        return heard is not None and (
            time.monotonic() - heard <= sp.VELOCITY_INGEST_MAX_AGE_S)

    def can_hold_point(self) -> bool:
        """Whether POS_HOLD is worth asking for: the board has it and reads our flow. The
        board still refuses it when no sample is fresh."""
        rev = self.read_behaviour_rev()
        return self.ingests_flow() and rev is not None and rev >= sp.POS_HOLD_MIN_BEHAVIOUR_REV

    def note_board_velocity(self, msg) -> None:
        """Reader-thread hook for DEBUG_VECT: keeps VM_V, the board's model velocity.

        Every sample, not pymavlink's one slot: DEBUG_VECT may carry other names.
        A non-finite or negative value is dropped, never stored as a number.
        """
        name = getattr(msg, 'name', '')
        name = (name.decode() if isinstance(name, bytes) else str(name)).strip('\x00').strip()
        if name == sp.HOLD_REPORT_NAME:
            try:
                vals = (float(msg.x), float(msg.y), float(msg.z))
                capture_us = int(msg.time_usec)
            except (AttributeError, TypeError, ValueError):
                return
            if all(math.isfinite(v) and v >= 0 for v in vals) and \
                    getattr(self, '_hold_record', None) is None:
                self._hold_report = (vals, capture_us, time.monotonic())
                report = self.hold_report()
                if report is not None:
                    self._keep_hold(self._hold_report[2], report)
            return
        if name == sp.BOARD_CURRENT_NAME:
            try:
                vals = (float(msg.x), float(msg.y), float(msg.z))
                board_us = int(msg.time_usec)
            except (AttributeError, TypeError, ValueError):
                return
            if all(math.isfinite(v) for v in vals) and vals[2] > 0.0 and board_us > 0:
                self._board_current = (board_us, vals[0], vals[1], vals[2])
            return
        if name != sp.BOARD_VELOCITY_NAME:
            return
        try:
            vals = (float(msg.x), float(msg.y), float(msg.z))
            board_us = int(msg.time_usec)
        except (AttributeError, TypeError, ValueError):
            return
        if not all(math.isfinite(v) for v in vals) or vals[2] <= 0.0 or board_us <= 0:
            return
        self._board_velocity = (board_us, vals[0], vals[1], vals[2], time.monotonic())

    def _keep_hold(self, heard: float, report: dict) -> None:
        history = getattr(self, '_hold_history', None)
        if history is None:
            import collections
            history = self._hold_history = collections.deque(maxlen=1200)
        history.append((heard, report))

    def note_hold_record(self, msg) -> None:
        """Reader-thread hook: the board's PH_REC, a whole hold report in one message."""
        try:
            d = [float(v) for v in list(msg.data)[:sp.HOLD_RECORD_FIELDS]]
        except (AttributeError, TypeError, ValueError):
            return
        if (len(d) < sp.HOLD_RECORD_FIELDS or not all(math.isfinite(v) for v in d)
                or d[0] != sp.HOLD_RECORD_FORMAT):
            return
        heard = time.monotonic()
        kind, state, loss, evidence = (int(d[k]) for k in (5, 6, 7, 10))
        if kind == 0:                          # the exit record: nothing is held any more
            self._hold_record = (None, heard)
            return

        def named(names, code):
            return names[code] if 0 <= code < len(names) else 'unknown'
        report = {'anchor': int(d[3]), 'reacquisitions': int(d[4]), 'sigma_m': d[8],
                  'capture_board_s': ((int(d[11]) << 24) | int(d[12])) * 1e-6, 'age_s': 0.0,
                  'kind': named(sp.HOLD_KINDS, kind), 'state': named(sp.HOLD_STATES, state),
                  'loss': named(sp.HOLD_LOSSES, loss), 'invocation': int(d[2]),
                  'evidence': named(sp.HOLD_EVIDENCE, evidence)}
        self._hold_record = (report, heard)
        self._keep_hold(heard, report)

    def hold_report(self) -> Optional[dict]:
        """Which point a flow hold is holding, or None when none runs.

        {'anchor', 'reacquisitions', 'sigma_m', 'capture_board_s', 'age_s',
        'kind', 'state', 'loss'}: names from srot_protocol.HOLD_*; 'unknown'
        when PH_STAT is absent or out of range, never a guess.
        """
        record = getattr(self, '_hold_record', None)
        if record is not None:
            report, heard = record
            age = time.monotonic() - heard
            return (None if report is None or age > sp.HOLD_REPORT_MAX_AGE_S
                    else dict(report, age_s=age))
        got = getattr(self, '_hold_report', None)
        if got is None:
            return None
        (anchor, reacq, sigma), capture_us, heard = got
        age = time.monotonic() - heard
        if age > sp.HOLD_REPORT_MAX_AGE_S:
            return None
        out = {'anchor': int(anchor), 'reacquisitions': int(reacq), 'sigma_m': sigma,
               'capture_board_s': capture_us * 1e-6, 'age_s': age,
               'kind': 'unknown', 'state': 'unknown', 'loss': 'unknown'}
        stat = self._named_value(sp.HOLD_STATUS_NAME, max_age_s=sp.HOLD_REPORT_MAX_AGE_S) \
            if hasattr(self, '_named_value') else None
        if stat is not None and math.isfinite(stat) and 0 <= stat < 4 * 4 * len(sp.HOLD_LOSSES):
            code = int(stat)
            kind, state, loss = code % 4, (code // 4) % 4, code // 16
            if kind < len(sp.HOLD_KINDS):
                out['kind'] = sp.HOLD_KINDS[kind]
            out['state'] = sp.HOLD_STATES[state]
            if loss < len(sp.HOLD_LOSSES):
                out['loss'] = sp.HOLD_LOSSES[loss]
        return out

    def hold_reports_since(self, t0: float) -> list:
        """(host monotonic s, hold_report) heard since `t0`, oldest first (2 min kept)."""
        return [h for h in list(getattr(self, '_hold_history', ())) if h[0] >= t0]

    def board_velocity(self) -> Optional[dict]:
        """The board's model velocity, or None when it is not streaming.

        {'board_s', 'vx', 'vy', 'sigma', 'age_s', 'source_x', 'source_y',
        'carried', 'reversed', 'rpm_input', 'current', 'current_sigma'}: body
        FRD at the IMU, m/s; sigma the larger axis's. `carried` is whether a
        learnt model carries both axes now, read from VM_STAT; unknown status is
        not carried. `current` (body m/s^2) only from a VM_C on this sample's
        board time, else None: never another sample's, never zero.
        """
        got = getattr(self, '_board_velocity', None)
        if got is None:
            return None
        board_us, vx, vy, sigma, heard = got
        age = time.monotonic() - heard
        if age > sp.BOARD_VELOCITY_MAX_AGE_S:
            return None
        out = {'board_s': board_us * 1e-6, 'vx': vx, 'vy': vy, 'sigma': sigma,
               'age_s': age, 'source_x': 'unknown', 'source_y': 'unknown',
               'carried': False, 'reversed': False, 'rpm_input': False,
               'current': None, 'current_sigma': None}
        cur = getattr(self, '_board_current', None)
        if cur is not None and cur[0] == board_us:
            out['current'], out['current_sigma'] = (cur[1], cur[2]), cur[3]
        stat = self._named_value(sp.BOARD_VELOCITY_STATUS_NAME, max_age_s=3.0) \
            if hasattr(self, '_named_value') else None
        base = sp.BOARD_VELOCITY_SOURCE_BASE
        if stat is not None and math.isfinite(stat) and 0 <= stat < base * base * 256:
            code = int(stat)
            names = sp.BOARD_VELOCITY_SOURCES
            sx, sy = code % base, (code // base) % base
            out['source_x'] = names[sx] if sx < len(names) else 'unknown'
            out['source_y'] = names[sy] if sy < len(names) else 'unknown'
            flags = code // (base * base)
            out['carried'] = bool(flags & sp.VM_FLAG_CARRIED)
            out['reversed'] = bool(flags & sp.VM_FLAG_REVERSED)
            out['rpm_input'] = bool(flags & sp.VM_FLAG_RPM_INPUT)
        return out

    def note_manual_ext(self, bits: int) -> None:
        """The board announced which MANUAL_CONTROL extension axes it reads."""
        self._manual_ext = (int(bits), time.monotonic())

    def manual_ext(self) -> int:
        """The extension bits the board said it reads within the last three
        announcements, or 0: an axis nobody confirmed is never sent."""
        bits, heard = getattr(self, '_manual_ext', (0, None))
        if heard is None or time.monotonic() - heard > sp.VELOCITY_INGEST_MAX_AGE_S:
            return 0
        return bits & (sp.MC_EXT_PITCH | sp.MC_EXT_ROLL)

    def note_velocity_ingest(self) -> None:
        """The board announced that it ingests companion velocity (DIST_CAP).

        Only a firmware built with distance control sends it, once a second;
        a stock build drops message 103 without a word.
        """
        self._velocity_ingest_mono = time.monotonic()

    def note_velocity_count(self, name: str, value: float) -> None:
        """The board's running VEL_OK / VEL_REJ / VEL_DLV / VEL_RPL count (reader thread)."""
        now = time.monotonic()
        counts = getattr(self, '_vel_counts', None)
        if counts is None:
            counts = self._vel_counts = {}
        last = counts.get(name)
        if last is not None and value < last[0]:
            # A count that goes back is a new boot: the old growth says nothing
            # about this one, and a later single count must not read as service.
            counts.clear()
            last = None
        grew = last is not None and value > last[0]
        counts[name] = (value, now, now if grew else (last[2] if last else None))

    def note_velocity_record(self, msg) -> None:
        """Reader-thread hook: the board's VEL_REC (srot #234). A record of a
        format we do not know is ignored, never read by position."""
        try:
            d = [float(v) for v in list(msg.data)[:12]]
        except (AttributeError, TypeError, ValueError):
            return
        if len(d) < 12 or d[0] != sp.VEL_RECORD_FORMAT:
            return
        self._vel_record = (d, time.monotonic())

    def board_velocity_record(self) -> Optional[dict]:
        """The receiver's latest record, or None when none arrived lately.

        {'accepted', 'delivered', 'replaced', 'rejected_by': {cause: n},
        'receive_age_ms' (None before the first accepted), 'capture_board_s'}.
        """
        got = getattr(self, '_vel_record', None)
        if got is None or time.monotonic() - got[1] > sp.VEL_RECORD_MAX_AGE_S:
            return None
        d = got[0]
        age = d[9] if math.isfinite(d[9]) else None
        return {'accepted': int(d[1]), 'delivered': int(d[2]), 'replaced': int(d[3]),
                'rejected_by': {c: int(d[4 + i]) for i, c in enumerate(sp.VEL_REJECT_CAUSES)},
                'receive_age_ms': age,
                'capture_board_s': ((int(d[10]) << 24) | int(d[11])) * 1e-6}

    def board_velocity_verdict(self) -> str:
        """What the board did with our velocity samples lately, in words.

        'accepting', 'REJECTING' (rejects rising, nothing accepted), 'not counting'
        (counts fresh but neither moving), or '' when the board says nothing: an
        older build, a stock one, or no sample seen since boot. Kept apart from
        whether we sent one.

        A board that counts delivery (VEL_DLV, srot #230) and accepts without
        delivering reads 'NOT DELIVERING to control', with no 'accepting' in it,
        so the metric preflight refuses: the receiver taking a sample that
        control never sees is the failure #226 was about.
        """
        counts = getattr(self, '_vel_counts', {})
        now = time.monotonic()

        def recent(name):
            c = counts.get(name)
            if c is None or now - c[1] > sp.VEL_COUNT_MAX_AGE_S:
                return None
            return c[2] is not None and now - c[2] <= sp.VEL_COUNT_MAX_AGE_S
        ok, rej = recent(sp.VEL_ACCEPTED_NAME), recent(sp.VEL_REJECTED_NAME)
        if ok is None and rej is None:
            return ''
        dlv, rpl = recent(sp.VEL_DELIVERED_NAME), recent(sp.VEL_REPLACED_NAME)
        if ok and dlv is False:
            return (f'NOT DELIVERING to control ({int(counts[sp.VEL_ACCEPTED_NAME][0])} '
                    f'accepted, {int(counts[sp.VEL_DELIVERED_NAME][0])} delivered since boot)')
        note = ', some replaced before control took them' if rpl else ''
        if ok and rej:
            return 'accepting, with rejects' + note
        if ok:
            return 'accepting' + note
        if rej:
            rec = self.board_velocity_record()
            why = ''
            if rec is not None:
                causes = [f'{c} {n}' for c, n in rec['rejected_by'].items() if n]
                why = (': ' + ', '.join(causes)) if causes else ''
            return (f'REJECTING ({int(counts[sp.VEL_REJECTED_NAME][0])} rejected '
                    f'since boot{why})')
        return 'not counting'

    def ingests_velocity(self) -> bool:
        """Whether the board said so within the last three announcements."""
        heard = getattr(self, '_velocity_ingest_mono', None)
        return heard is not None and (
            time.monotonic() - heard <= sp.VELOCITY_INGEST_MAX_AGE_S)

    def send_position_estimate(self, x: float, y: float, z: float, yaw: float,
                               cov6, board_s: Optional[float],
                               reset_counter: int) -> bool:
        """Our fused POSITION to the board, as VISION_POSITION_ESTIMATE (102).

        x, y, z metres in the localization frame (NED: z is +depth), yaw rad.
        `cov6` is the 6x6 (x, y, z, roll, pitch, yaw) covariance as nested
        rows; only the upper triangle is sent, which is the message's layout.
        roll and pitch are sent as 0 with their covariance: the board owns
        attitude and must not take ours.

        `reset_counter` must increase whenever the estimate jumped (a frame
        change, a prop fix): the board integrates deltas, and a delta across a
        reset is a teleport. Stamped on the BOARD clock; nothing is sent without
        one, and non-finite input is refused, not clamped.
        """
        if board_s is None or not (math.isfinite(board_s) and board_s > 0.0):
            return False
        if not all(math.isfinite(float(v)) for v in (x, y, z, yaw)):
            return False
        try:
            c = [[float(cov6[r][k]) for k in range(6)] for r in range(6)]
        except (TypeError, IndexError, ValueError):
            return False
        tri = [c[r][k] for r in range(6) for k in range(r, 6)]
        # Every entry that goes on the wire must be a number (#561): x, y, z
        # and yaw are observed, so their variance is positive; roll and pitch
        # are the board's own, carried but not taken, so zero is allowed and
        # negative is not.
        if not all(math.isfinite(v) for v in tri):
            return False
        if any(c[i][i] <= 0.0 for i in (0, 1, 2, 5)) or any(c[i][i] < 0.0 for i in (3, 4)):
            return False
        with self._tx_lock:
            self.master.mav.vision_position_estimate_send(
                int(board_s * 1e6), float(x), float(y), float(z),
                0.0, 0.0, float(yaw), tri, int(reset_counter) & 0xFF)
        return True
