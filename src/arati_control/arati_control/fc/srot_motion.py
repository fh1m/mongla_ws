"""Motion: the SROT_MOVE verbs, their ACK relay, and MANUAL_CONTROL.

`move()` sends one SROT_MOVE and relays the board's progress and terminal ACKs;
`manual()` and `demand()` are the DEPTH_HOLD path the vision verbs use.

Mixed into `SrotFC`.
"""
from __future__ import annotations
import math
import time
from ._srot_base import _ARMED_FLAG, _POLL_S, _LINK_STALE_S, _rx_age, _finite
from .base import (MoveResult, SUCCEEDED, PREEMPTED, FAILED, DENIED, TIMEOUT, ABORTED)
from . import srot_protocol as sp
from .srot_moves import (  # noqa: F401
    MOVE_ACK_DRAIN_S,
    _ACK_TO_CODE,
    _POST_ACK_HB_WAIT_S,
    _REASK_S,
    _STALL_HARD_MULT,
    _ack_budget_s,
    _build_params,
    _curve_deg,
)

# Why a move to a seen thing ended without it. The mission reads it (`stand.py`).
TOUCHED = 'touched'          # what the message of a go past a thing says when the hull felt it
SEEN_NO_MORE = 'the board lost sight of it, or was never told where it is'


class SrotMotion:
    """Methods of `SrotFC`; see `srot_fc.py` for the node."""

    def manual(self, fwd: float, lat: float, up: float, yaw: float,
               frame_at=None, pitch=None, roll=None) -> None:
        """One MANUAL_CONTROL frame. x=fwd, y=lat(+starboard), z=heave(+up), r=yaw;
        all axes -1..1 (the board clamps; we clamp in srot_protocol). Buttons=0.

        A non-finite axis is coerced to neutral (0) rather than raising: this is the
        streamed 20 Hz servo primitive, so a single NaN from a vision loop must not
        crash the send -- it degrades to 'hold' for that tick.

        The mode guard is the point, not decoration (B28). In `AUTO` and `SURFACE`
        the firmware DISCARDS this frame -- every axis of it -- and says nothing:

            AUTO     fwd = md.fwd; lat = md.lat        task_control_loop.cpp:243
                     thr = depth::update(...)         :241   (sp_throttle ignored)
                     attitude::stabilize(0,0,md.yaw)  :239   (sp_yaw ignored)
            SURFACE  fwd = 0; lat = 0;                :205   and yaw/thr likewise

        and `AUTO` is where the board is LEFT after every `SROT_MOVE`, because --
        unlike STUNT, PATTERN and AUTOTUNE, which all restore STABILIZE when their
        state machine ends (:865, :874, :855) -- nothing resets the mode when a
        movement finishes. So "stream MANUAL_CONTROL after a move" is a silent
        no-op, and the only thing that used to stand against it was a comment.

        This costs NOTHING on the wire: the mode comes from the HEARTBEAT the link
        already carries. It warns rather than raises -- this is the 20 Hz servo
        path, and a hard failure here is worse than a wrong-mode frame.
        Callers that genuinely need to drive must reach a MANUAL_CONTROL-honouring
        mode first, as `vision_verbs._require_srot_vision_mode` does."""
        self._warn_if_mode_discards_manual()

        def _safe(v):
            return v if isinstance(v, (int, float)) and math.isfinite(v) else 0.0
        x = sp.unit_to_mc(_safe(fwd))
        y = sp.unit_to_mc(_safe(lat))
        r = sp.unit_to_mc(_safe(yaw))
        z = sp.unit_to_mc_z(_safe(up))
        # Pitch and roll ride the extension axes, each behind its own bit, and
        # only a bit the board said it reads is ever set (`manual_ext`). With
        # neither asked for the frame is byte for byte what it always was.
        ext = self.manual_ext() if (pitch is not None or roll is not None) else 0
        bits = ((sp.MC_EXT_PITCH if pitch is not None else 0)
                | (sp.MC_EXT_ROLL if roll is not None else 0)) & ext
        with self._tx_lock:
            if bits:
                self.master.mav.manual_control_send(
                    sp.VEHICLE_SYSID, x, y, z, r, 0, 0, bits,
                    sp.unit_to_mc(_safe(pitch)) if bits & sp.MC_EXT_PITCH else 0,
                    sp.unit_to_mc(_safe(roll)) if bits & sp.MC_EXT_ROLL else 0)
            else:
                self.master.mav.manual_control_send(sp.VEHICLE_SYSID, x, y, z, r, 0)
        # What was SENT, after coercion and clamping -- the one funnel every
        # srot writer passes through. Read by `demand()`.
        #
        # A NaN axis is SENT as 0, so the demand in force on the board is 0 and is
        # recorded as such -- the board acts on the wire, not on the request.
        # (A cloud audit read this as "an unknown recorded as known"; it is not:
        # `test_demand_is_what_was_SENT_after_clamping` pins it, 2026-11-07.)
        self._demand = (x / sp.MC_AXIS_MAX, y / sp.MC_AXIS_MAX, time.monotonic())
        # Frame-to-command (bead a2c): how old the frame this command acted on
        # was at the instant it left, measured here, after the send.
        if isinstance(frame_at, (int, float)) and math.isfinite(frame_at):
            now = time.monotonic()
            n = (self._command_frame[2] + 1) if getattr(self, '_command_frame', None) else 1
            # The wall stamp is a stamp for Batighor's chain, never an age here.
            self._command_frame = (now - frame_at, time.time() + (frame_at - now), n)

    def command_frame(self):
        """(frame-to-command s, the frame's capture time on the wall clock, count),
        for the last command that came from a frame, or None."""
        return getattr(self, '_command_frame', None)

    def demand(self):
        """(fwd, lat) in [-1, 1] in force on the board, or None when it is not known.

        Three sources, in order of how much they know:
          1. a fresh heartbeat saying DISARMED -> (0, 0), known;
          2. the board's echo (DEM_FWD / DEM_LAT), when both are fresh -- the
             demand the mixer was actually handed, in every mode, so an
             SROT_MOVE is no longer a blind spot;
          3. the host's own MANUAL_CONTROL record, younger than DEMAND_FRESH_S
             -- firmware without the echo. None after any SROT_MOVE (the board
             owns the demand), before the first frame, and once stale.

        The echo outranks the host's record because the record is what was
        SENT, and in AUTO the board discards MANUAL_CONTROL: the record would be
        a confident demand the thrusters never saw. Consumed by the
        command-velocity model, which must predict nothing from an unknown, and
        by the ZUPT gate.
        """
        # A disarmed board drives no thruster, so its demand is KNOWN: zero.
        # Without this the demand read "unknown" whenever no MANUAL_CONTROL
        # stream ran -- every idle moment -- and the localization ZUPT, which
        # now requires a known-zero demand (issue #25), could never fire on
        # deck. Only on a FRESH heartbeat: a stale link is unknown, not idle.
        hb = self._vehicle_hb()
        if (hb is not None and _rx_age(hb) <= _LINK_STALE_S
                and not (hb.base_mode & _ARMED_FLAG)):
            return 0.0, 0.0
        fwd = self._named_value('DEM_FWD', self.DEMAND_ECHO_FRESH_S)
        lat = self._named_value('DEM_LAT', self.DEMAND_ECHO_FRESH_S)
        if (fwd is not None and lat is not None
                and math.isfinite(fwd) and math.isfinite(lat)):
            return float(fwd), float(lat)
        d = getattr(self, '_demand', None)
        if d is None or time.monotonic() - d[2] > self.DEMAND_FRESH_S:
            return None
        return d[0], d[1]

    def other_pilot(self) -> str:
        """'' unless the board says another sender holds the sticks; then who.

        Ours are dropped while it does, and the board answers nothing on this
        path. A board that does not report it, or a report gone quiet, is ''.
        """
        v = self._named_value(sp.PILOT_SRC_NAME, sp.PILOT_SRC_FRESH_S)
        if v is None or not math.isfinite(v) or v != int(v) or not 0 < v <= 0xffff:
            return ''
        who = divmod(int(v), 256)
        return '' if who == (sp.SOURCE_SYSID, sp.SOURCE_COMPID) else f'{who[0]}/{who[1]}'

    def _warn_if_mode_discards_manual(self) -> None:
        """Warn (rate-limited) when the board is in a mode that throws this frame away."""
        mode = self.get_mode()
        if mode not in self._MANUAL_DISCARDING_MODES:
            self._last_mc_mode_warn = 0.0
            return
        now = time.monotonic()
        if now - getattr(self, '_last_mc_mode_warn', 0.0) < self._MANUAL_WARN_PERIOD_S:
            return
        self._last_mc_mode_warn = now
        self._log_warn(
            f'[SROT ] !! MANUAL_CONTROL sent while the board is in {mode} -- the '
            f'firmware DISCARDS every axis of it and reports nothing (B28). '
            f'{"AUTO is where a completed SROT_MOVE leaves the board; " if mode == "AUTO" else ""}'
            f'reach DEPTH_HOLD first (vision_verbs._require_srot_vision_mode does).')

    def _cut_short_by_mode_change(self, t_ack: float, *, reached: bool = False,
                                  owns_depth: bool = False):
        """Why a move ACKed ACCEPTED,100 did not really complete -- or None.

        Older firmware could report ACCEPTED even when a failsafe ended AUTO.
        The sequence-bound REACHED detail identifies a confirmed completion,
        which current firmware can follow with an armed handoff to DEPTH_HOLD or
        STABILIZE. Legacy ACKs still require an armed AUTO heartbeat. The board
        picks STABILIZE only when depth is unhealthy, and STABILIZE flies the
        pilot's throttle, so a move that owns depth (set_depth) has not held it.

        Judged on monotonic reader receipt stamps. Missing receipt evidence is
        unverified; a wall-clock step cannot reorder the ACK and heartbeat.

        An older heartbeat is not evidence. If none newer than the ACK lands
        inside the wait, the only heartbeat in hand was sent BEFORE the move
        ended -- ARMED and in AUTO by construction, whatever the failsafe did
        since. Judging on it reported every cut-short move as completed exactly
        when the link was struggling. The manager asks for HEARTBEAT at 10 Hz, so
        silence for _POST_ACK_HB_WAIT_S is itself the news: fail, unverified.
        (Cloud audit, 2026-11-07.)
        """
        hb = self._vehicle_hb()
        if not isinstance(t_ack, (int, float)) or not math.isfinite(t_ack):
            return 'unverified -- ACK has no monotonic receipt stamp'
        def newer(message):
            stamp = getattr(message, '_mono', None)
            return (isinstance(stamp, (int, float)) and math.isfinite(stamp)
                    and stamp >= t_ack)
        deadline = time.monotonic() + _POST_ACK_HB_WAIT_S
        while not newer(hb) and time.monotonic() < deadline:
            time.sleep(_POLL_S)
            hb = self._vehicle_hb() or hb
        if not newer(hb):
            return (f'unverified -- no heartbeat after the ACK within '
                    f'{_POST_ACK_HB_WAIT_S:.1f} s, so whether a failsafe cut the '
                    f'move short cannot be told')
        mode = sp.mode_name(getattr(hb, 'custom_mode', None))
        base = getattr(hb, 'base_mode', None)
        if base is None or mode == 'UNKNOWN':
            return 'unverified -- heartbeat omits a recognized mode or armed state'
        if base is not None and not (base & _ARMED_FLAG):
            return 'cut short -- the board DISARMED during the move (ACK said 100 %)'
        if mode == 'STABILIZE' and reached and owns_depth:
            return ('reached, then lost depth control -- the board handed over to '
                    'STABILIZE, which it does only when depth is unhealthy')
        if mode != 'AUTO' and not (reached and mode in ('DEPTH_HOLD', 'POS_HOLD', 'STABILIZE')):
            return (f'cut short -- the board left AUTO for {mode} during the move '
                    f'(ACK said 100 %); a failsafe or mode change cancelled it')
        return None

    def _next_move_token(self) -> float:
        """A fresh request token for SROT_MOVE param6: a whole number in
        1..MOVE_TOKEN_MAX, which a float carries exactly."""
        self._move_token = getattr(self, '_move_token', 0) % sp.MOVE_TOKEN_MAX + 1
        return float(self._move_token)

    def _move_ack(self, token=None):
        """Our latest SROT_MOVE ACK, or None.

        With `token`, an ACK that names another request is not ours: a late
        terminal ACK of the previous move cannot complete this one (#627). An
        ACK that names none is ours only on a board that does not return
        tokens. Without `token` (the drain) every ACK of ours is returned.
        """
        ack = self._ack_for(sp.CMD_SROT_MOVE)
        if ack is None:
            return None
        if token is not None:
            named = sp.move_ack_token(getattr(ack, 'result_param2', 0))
            if named:
                self._board_tokens = True
            if named != int(token) and (named or getattr(self, '_board_tokens', False)):
                return None
        return ack

    def _drain_move_acks(self, wait_s: float = MOVE_ACK_DRAIN_S) -> int:
        """Consume the terminal SROT_MOVE ACKs a STOP sets in flight (issue #10).

        The next move used to read them as its own. A stop displaces the
        running sequence, and the firmware answers that displacement -- the old
        sequence's CANCELLED (or ACCEPTED, if it had just completed) -- on its
        stream task's next tick, followed by the STOP's own terminal ACK. Both
        ARRIVE AFTER the following command's send, so no timestamp filter can
        exclude them, and on firmware without request tokens the move ACK
        carries nothing to bind to (`result_param2` is only the detail). With
        tokens `_move_ack(token=...)` refuses them by name, and this drain is
        what still covers a board that has none. Returning without
        consuming them let `yaw_right` report SUCCEEDED in ~20 ms off the STOP's
        ACCEPTED while the board had only just begun the turn.

        So the exit that CAUSES them waits for them: up to two terminal ACKs
        (displaced + STOP), bounded by `wait_s`, each cleared as it is seen.
        Returns how many were consumed.
        """
        seen, deadline = 0, time.monotonic() + float(wait_s)
        last = None
        while seen < 2 and time.monotonic() < deadline:
            ack = self._move_ack()
            if (ack is not None and ack is not last
                    and getattr(ack, 'result', None) in sp.TERMINAL_ACKS):
                seen += 1
                last = ack
                self._clear_ack()
            time.sleep(_POLL_S)
        return seen

    def stop_motion(self, *, abort_fn=None) -> bool:
        """Bring the vehicle to an actual halt.

        Just MOVE_STOP now. Firmware behaviour rev 2 (fw AUDIT.md R36) made the
        wire-reachable MOVE_STOP brake along the outgoing leg's axis, so the
        host-side reverse-leg brake this used to run is gone -- keeping it would
        kick the hull twice.

        Worth recording why our tripwire did not catch that: we asserted on the
        SHAPE of their C++ (`abort()` appearing in the `Type::STOP` case). They
        fixed it by restoring the axis and speed `start()` had zeroed before the
        switch, so the string never appeared and the test stayed green while the
        behaviour changed. Their own suggested fix would not have worked either,
        for the same reason -- `abort()` does not restore those fields. We now
        assert on `sp.FW_BEHAVIOUR_REV` instead.

        The board still resolves the displaced sequence as CANCELLED and settles
        at zero, which is what makes this usable as the ROS-cancel action.
        """
        self._last_leg = None
        # A STOP is a SROT_MOVE, and every SROT_MOVE puts the board in AUTO. In
        # SURFACE there is nothing to brake (leaving AUTO cancelled the move), so
        # sending it would only undo the surface. See `move`.
        if self.get_mode() == 'SURFACE':
            return False
        return self._command_long(sp.CMD_SROT_MOVE, p1=float(sp.MOVE_STOP),
                                  p6=self._next_move_token(), abort_fn=abort_fn)

    # ------------------------------------------------------------------ #
    #  move() -- the arati-verb -> SROT_MOVE mapping + ACK state machine #
    # ------------------------------------------------------------------ #
    def move(self, verb: str, *, on_progress=None, abort_fn=None, **kw) -> MoveResult:
        """Run one collapse verb as a SROT_MOVE and relay its four-terminal ACK.

        The verb->wire-params mapping is `_build_params` (the single verb table).
        Invalid verb/parameters return DENIED; preemption returns PREEMPTED and
        a stall TIMEOUT. I/O or callback exceptions attempt a brake before they
        propagate, so an admitted primitive cannot outlive an unwound caller.
        """
        try:
            p1, p2, p3, p4, p5 = _build_params(verb, kw)
            p7 = _curve_deg(verb, kw)
        except (KeyError, ValueError, TypeError, OverflowError) as exc:
            return MoveResult(DENIED, f'{verb}: {exc}')
        if not _finite(p1, p2, p3, p4, p5):
            return MoveResult(DENIED, f'{verb}: non-finite parameter -- refused host-side')
        try:
            settle = float(kw.get('settle') or 0.0)
        except (TypeError, ValueError):
            settle = math.nan
        if not (math.isfinite(settle) and settle >= 0.0):
            return MoveResult(DENIED, f'{verb}: settle={kw.get("settle")!r} -- '
                              f'refused host-side (seconds, >= 0)')
        # An absolute turn is only a compass heading with a locked yaw
        # REFERENCE (#15). Checked HERE, not once at startup: YAW_REF is a live
        # state machine that restarts at SAMPLING after every board reboot.
        # Warned, not refused, deliberately: the search sweeps call
        # `turn(head() + step)`, a target in the board's OWN frame, which is
        # correct whether or not that frame is magnetic. Only a heading taken
        # from the course (GATE_HEADING_DEG ...) is wrong unlocked -- and the verb
        # cannot tell which it was given. The `heading_ref` health line reports
        # the state continuously; this puts it beside the command that needs it.
        if verb == 'turn':
            yr_ok, yr_why = self.check_yaw_reference()
            if not yr_ok:
                self._log_warn(f'[SROT ] turn {p1:+.1f} deg sent with {yr_why} -- '
                               f'correct for a head()-relative target, WRONG for a '
                               f'compass heading from the course')

        # Never send a SROT_MOVE into surface. The firmware's SROT_MOVE handler
        # sets `mode = AUTO` unconditionally (mav_commands.cpp), so the next leg of
        # a mission -- or a plain `stop` -- quietly undoes a leak/battery/GCS
        # failsafe SURFACE, or the operator's own `surface`, and the hull re-dives
        # to hold depth. Leaving SURFACE is a deliberate `set_mode`, never a side
        # effect of a motion verb.
        if self.get_mode() == 'SURFACE':
            if verb == 'stop':
                # Leaving AUTO already cancelled any move; there is nothing to
                # brake, and a STOP would re-enter AUTO.
                return MoveResult(SUCCEEDED, 'stop: board is in SURFACE -- no move '
                                  'can be running; STOP not sent (it would re-enter AUTO)')
            return MoveResult(DENIED, f'{verb}: refused -- the board is in SURFACE '
                              f'(failsafe or operator). A SROT_MOVE would switch it '
                              f'back to AUTO and re-dive. Leave SURFACE deliberately first.')

        if verb == 'move_arc':
            rev = self.read_behaviour_rev()
            if rev is None or rev < sp.ARC_MIN_BEHAVIOUR_REV:
                return MoveResult(DENIED, (
                    f'move_arc: the board reports behaviour revision {rev}, and the '
                    f'signed arc needs {sp.ARC_MIN_BEHAVIOUR_REV} (srot #134): an '
                    f'earlier board turns the wrong way for one sign'))
        if verb == 'move_distance':
            if not self.ingests_velocity():
                return MoveResult(DENIED, 'move_distance: SROT has not reported DIST capability')
            if self.get_mode() not in ('DEPTH_HOLD', 'POS_HOLD'):
                return MoveResult(DENIED, 'move_distance: enter DEPTH_HOLD or POS_HOLD first')
            if p7:
                rev = self.read_behaviour_rev()
                if rev is None or rev < sp.CURVE_MIN_BEHAVIOUR_REV:
                    return MoveResult(DENIED, (
                        f'move_distance: the board reports behaviour revision {rev}, and a leg that '
                        f'turns needs {sp.CURVE_MIN_BEHAVIOUR_REV}: an earlier board flies it straight'))

        if verb == 'go_to_seen':
            if not self.keeps_what_is_seen():
                return MoveResult(DENIED, (
                    f'go_to_seen: the board reports behaviour revision {self.read_behaviour_rev()}, and '
                    f'flying to what the cameras see needs {sp.TARGET_MIN_BEHAVIOUR_REV}'))
            if p2 < 0.0 and self.read_behaviour_rev() < sp.PAST_MIN_BEHAVIOUR_REV:
                return MoveResult(DENIED, (
                    f'go_to_seen: the board reports behaviour revision {self.read_behaviour_rev()}, and going past a '
                    f'thing needs {sp.PAST_MIN_BEHAVIOUR_REV}'))
            if self.get_mode() not in ('DEPTH_HOLD', 'POS_HOLD'):
                return MoveResult(DENIED, 'go_to_seen: enter DEPTH_HOLD or POS_HOLD first')
            p7 = float(kw['number'])

        if verb == 'follow':
            from ..line import check
            rev = self.read_behaviour_rev()
            if rev is None or rev < sp.LINE_MIN_BEHAVIOUR_REV:
                return MoveResult(DENIED, f'follow: the board reports behaviour revision {rev}, and swimming a line needs {sp.LINE_MIN_BEHAVIOUR_REV}')
            if self.get_mode() not in ('DEPTH_HOLD', 'POS_HOLD'):
                return MoveResult(DENIED, 'follow: enter DEPTH_HOLD or POS_HOLD first')
            why = self.put_line(kw['line'], abort_fn)
            if why:
                return MoveResult(DENIED, f'follow: {why}')
            p7 = float(check(kw['line']))

        # No host-side brake before a 'stop' any more: fw rev 2 brakes on-board.
        self._clear_ack()
        if abort_fn is not None and abort_fn():
            return MoveResult(ABORTED, f'{verb}: aborted before send')
        try:
            token = self._next_move_token()
            if self._command_long(sp.CMD_SROT_MOVE, p1=p1, p2=p2, p3=p3, p4=p4,
                                  p5=p5, p6=token, p7=p7, abort_fn=abort_fn) is False:
                return MoveResult(DENIED, f'{verb}: cancelled or SURFACE was requested')
            self._last_leg = None
            res = self._relay_move_ack(verb, on_progress, abort_fn,
                                       _ack_budget_s(verb, p1, p2, p5), token=token,
                                       ask_again=lambda: self._command_long(
                                           sp.CMD_SROT_MOVE, p1=p1, p2=p2, p3=p3,
                                           p4=p4, p5=p5, p6=token, p7=p7, abort_fn=abort_fn))
        except BaseException:
            # The GCS heartbeat is independent and may remain alive after this
            # callback fails; a board AUTO primitive will otherwise keep running.
            # stop_motion's TX guard preserves a newer explicit SURFACE request.
            try:
                if self.stop_motion() is not False:
                    self._drain_move_acks()
            except Exception as cleanup_error:
                self._log_warn(f'[SROT ] exceptional move exit; STOP unconfirmed: '
                               f'{cleanup_error!r}')
            raise
        # A recursive HOLD owns its own exceptional exit and STOP; do not send
        # a second STOP from the already-completed parent leg.
        return self._hold_after(verb, res, settle, abort_fn)

    def _hold_after(self, verb, res, settle, abort_fn) -> MoveResult:
        """`settle=N`: a board HOLD for N s after the move's ACK (issue #86).

        The board ends a turn or a dive on ONE sample inside its error band,
        not after the hull has stopped, so a mission that asked for a settle
        used to start its next leg mid-rotation: the keyword was accepted and
        dropped here. The HOLD is the board's own station-keep (the `pause`
        mapping), sent as a second SROT_MOVE through this same path, so an
        abort brakes it and SURFACE refuses it like any other move.

        It is time held, not a measured stop. The result says "held N s" and
        never "settled".
        """
        if settle <= 0.0 or verb in ('stop', 'pause') or not res.ok:
            return res
        if abort_fn is not None and abort_fn():
            return MoveResult(PREEMPTED, f'{res.reason} -- hold {settle:g} s '
                                         f'not started: aborted')
        hold = self.move('pause', duration=settle, abort_fn=abort_fn)
        if hold.ok:
            return MoveResult(res.code, f'{res.reason} -- held {settle:g} s')
        return MoveResult(hold.code, f'{res.reason} -- hold {settle:g} s did not '
                                     f'complete: {hold.reason}')

    def _relay_move_ack(self, verb, on_progress, abort_fn, budget,
                        token=None, ask_again=None) -> MoveResult:
        """Wait for the terminal ACK. A STALL IS SILENCE, not slowness (B39).

        The MAVLink command protocol is explicit about this: *"The GCS should have
        a much increased timeout after receiving an ACK with
        MAV_RESULT_IN_PROGRESS"* (https://mavlink.io/en/services/command.html).
        This used to arm ONE deadline before the loop and never extend it, so a
        move that was demonstrably alive -- reporting rising progress every tick --
        was declared stalled and BRAKED the moment it exceeded 2x its predicted
        time. Braking a healthy manoeuvre mid-leg is worse than waiting: the leg is
        lost and the mission carries on from somewhere unplanned.

        Now `deadline` is a SILENCE window, refreshed by genuine progress, under an
        absolute ceiling so a board that reports progress for ever still terminates.

        Refresh only on *new* progress. `_cache()` returns the same COMMAND_ACK
        object every poll until a new one lands, so refreshing on every sighting
        would let ONE stale IN_PROGRESS hold the deadline open indefinitely --
        turning the backstop into a hang. That is why the reset is inside the
        `prog != last_prog` branch, and why the branch no longer depends on
        `on_progress` being supplied.

        A result frame can be lost. The board sends it once, and this used to
        wait out the whole budget and then brake a leg that had already ended
        well. So when reports of a move the board DID report stop for
        `_REASK_S`, `ask_again` repeats the request under its own token, and the
        board repeats its answer. Never before the first report: a first request
        that was lost must fail, not start the hull seconds late.
        """
        heard, last_ack, asked = None, None, 0.0
        started = time.monotonic()
        deadline = started + budget
        hard_deadline = started + budget * _STALL_HARD_MULT
        last_prog = -1.0
        while time.monotonic() < min(deadline, hard_deadline):
            if abort_fn is not None and abort_fn():
                self.stop_motion()       # real brake, then STOP -> board CANCELs the seq
                self._drain_move_acks()  # issue #10: leave nothing for the NEXT move
                return MoveResult(ABORTED, f'{verb}: aborted (braked to a stop)')
            ack = self._move_ack(token=token)
            if ack is not None:
                if ack.result == sp.ACK_CANCELLED:
                    return self._cancelled_move(verb, token, ack)
                if ack.result in sp.TERMINAL_ACKS:
                    code = _ACK_TO_CODE[ack.result]
                    if code == SUCCEEDED:
                        cut = self._cut_short_by_mode_change(
                            getattr(ack, '_mono', None),
                            reached=sp.move_ack_detail(
                                getattr(ack, 'result_param2', 0)) in (sp.MOVE_DETAIL_REACHED, sp.MOVE_DETAIL_TOUCHED),
                            owns_depth=(verb in ('set_depth', 'move_distance', 'go_to_seen', 'follow')))
                        if cut is not None and verb == 'stop' and 'DISARMED' in cut:
                            # Fresh, after the ACK: no thruster is driven, which is
                            # what a stop asks for. Graded as a cut-short move, every
                            # refused mission's clean-up ended in a false FAIL.
                            return MoveResult(SUCCEEDED, 'stop: the board is disarmed')
                        if cut is not None:
                            return MoveResult(FAILED, f'{verb}: {cut}')
                    if on_progress is not None and code == SUCCEEDED:
                        on_progress(1.0)
                    return MoveResult(
                        code, self._terminal_reason(
                            verb, code, ack.result,
                            sp.move_ack_detail(getattr(ack, 'result_param2', 0))))
                if ack.result == sp.ACK_IN_PROGRESS:
                    if ack is not last_ack:
                        last_ack, heard = ack, time.monotonic()
                    prog = float(getattr(ack, 'progress', 0)) / 100.0
                    if prog != last_prog:
                        # Genuine forward progress: the board is alive and working.
                        # Refresh the silence window (capped by hard_deadline).
                        deadline = time.monotonic() + budget
                        last_prog = prog
                        if on_progress is not None:
                            on_progress(prog)
            now = time.monotonic()
            if (ask_again is not None and heard is not None and self._board_tokens
                    and now - heard > _REASK_S and now - asked > _REASK_S):
                asked = now
                ask_again()
            time.sleep(_POLL_S)
        # No terminal ACK inside the budget -> stall. Brake to be safe.
        self.stop_motion()
        self._drain_move_acks()          # issue #10, as on abort
        # WARN HERE, not only in the returned string. A stall is the commonest real
        # failure on this link and it used to be reported ONLY as a MoveResult --
        # visible only if whoever received it chose to surface it, and the DSL
        # logged it at INFO alongside every success. An operator scrolling a pool
        # log had nothing to catch the eye at the exact moment the vehicle stopped
        # responding.
        self._log_warn(
            f'[SROT ] !! STALL: {verb} got no terminal ACK in {budget:.0f}s. The '
            f'board accepted the command and never reported a result -- the hull '
            f'has been braked. Two causes look IDENTICAL from here: a dead link, '
            f'and a board refusing every AUTO move because the Bar30 is unhealthy. '
            f'`ros2 run arati_manager connect` tells them apart.')
        return MoveResult(TIMEOUT, f'{verb}: no terminal ACK within {budget:.0f}s (stall) -- the board took the '
                f'command but never reported a terminal result. Check the link is '
                f'alive (`ros2 run arati_manager connect`) and that the board is '
                f'not stuck in a refusing mode; a DEPTH_HOLD/AUTO refusal from an '
                f'unhealthy Bar30 looks exactly like this')

    def _cancelled_move(self, verb, token, ack) -> MoveResult:
        received_at = getattr(ack, '_mono', time.monotonic())
        # Use actual sends: a token may have been allocated for a rejected command.
        with self._tx_lock:
            sends = list(self._move_sends)
        for index in reversed(range(len(sends))):
            sent_token, sent_at = sends[index]
            if sent_token != token:
                continue
            for stamp, severity, text in reversed(self.statustext_receipts(sent_at)):
                if stamp <= received_at and severity <= sp.MAV_SEVERITY_WARNING:
                    return MoveResult(FAILED, f'{verb}: cancelled by the board: {text}')
            if any(stamp <= received_at for _, stamp in sends[index + 1:]):
                return MoveResult(PREEMPTED, f'{verb}: preempted by a newer move')
            break
        return MoveResult(FAILED, f'{verb}: cancelled by the board')

    def _why_lost(self) -> str:
        """The board's own reason, which may come a moment after its answer."""
        until = time.monotonic() + 0.3
        while True:
            for _, _, text in reversed(self.statustext_receipts(until - 2.0)):
                if text.startswith('DIST lost: '):
                    return f' ({text[11:]})'
            if time.monotonic() >= until:
                return ''
            time.sleep(0.02)

    def _terminal_reason(self, verb, code, result=None, detail=0) -> str:
        if code == SUCCEEDED:
            return f'{verb}: completed' + (f', {TOUCHED}' if detail == sp.MOVE_DETAIL_TOUCHED else '')
        if result == sp.ACK_FAILED:
            if detail == sp.MOVE_DETAIL_TIMED_OUT:
                return f'{verb}: board timeout before reaching the target'
            if detail == sp.MOVE_DETAIL_NOT_STARTED:
                return f'{verb}: the board did not start the move in AUTO'
            if detail == sp.MOVE_DETAIL_VELOCITY_LOST:
                return f'{verb}: board stopped after losing fresh velocity{self._why_lost()}'
            if detail == sp.MOVE_DETAIL_TARGET_LOST:
                return f'{verb}: {SEEN_NO_MORE}'
        st = self._statustext(max_severity=sp.MAV_SEVERITY_WARNING)
        if result == sp.ACK_TEMPORARILY_REJECTED:
            # Distinct from a plain FAILED: the board did not start the move. But
            # fw rev 13 gave this code a SECOND meaning -- SROT_MOVE now requires
            # ARMED and answers "SROT_MOVE refused: arm first" with this same
            # result. Retrying is right for a state-lock miss and useless for a
            # disarmed board, so the two must not print the same advice. The
            # board's own STATUSTEXT is what separates them; report it rather
            # than guessing from the code alone.
            if 'arm first' in st.lower():
                return (f'{verb}: refused -- the board is DISARMED '
                        f'(fw rev 13+ requires ARMED for SROT_MOVE). Arm, then retry.')
            return (f'{verb}: board busy (state lock) -- not started, safe to retry'
                    + (f' ({st})' if st else ''))
        if result == sp.ACK_UNSUPPORTED:
            # The opposite advice to the line above, which is why they must not share
            # a value: this firmware does not implement the verb and never will
            # without a flash. Retrying is pointless.
            return (f'{verb}: NOT SUPPORTED by this firmware -- do not retry; '
                    f'flash a build that implements it')
        if code == FAILED:
            return f'{verb}: board reported a failure' + (f' ({st})' if st else '')
        return f'{verb}: denied' + (f' ({st})' if st else '')
