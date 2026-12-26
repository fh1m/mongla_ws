#!/usr/bin/env python3
"""SrotFC -- the host side of the SROT board (firmware Hengla).

SROT speaks MAVLink 2 (sysid/compid 1/1) and owns the motion primitives on-board:
attitude + depth hold, thrust allocation, timed moves with braking, heading hold,
failsafes. So this backend is thin -- it sends **intent** and relays the board's
own progress/terminal ACKs. The wire constants all live in `srot_protocol.py`.

Threading rule: only the manager's reader thread calls `recv_match()`; every
read here is a non-blocking `master.messages` cache lookup. Every write goes
through `self._tx_lock` (pymavlink shares one seq counter + encode buffer across
threads).

What the board does NOT have, so nothing here pretends to:
  * no depth-setpoint stream -- depth is a mode (DEPTH_HOLD latches the current
    depth) or a DIVE move;
  * no RC override and no per-channel release -- MANUAL_CONTROL only, all four
    axes always sent;
  * no RC heartbeat -- only the >=1 Hz MAVLink HEARTBEAT matters (5 s of silence
    and the board surfaces).

Every SROT_MOVE runs the board's depth loop in AUTO. It held 0.2 m in water on 2026-12-15
(measured-bars §124); a failsafe ascent through it has not been tried in water.

Where each part lives. `SrotFC` is one class assembled from one file per concern,
so a bug report names a file:

  srot_fc.py         the link, arm/disarm, modes, heartbeats, the verb wrappers
  srot_motion.py     move(): one SROT_MOVE and its ACK relay; manual(), demand()
  srot_moves.py      the move envelope, the ACK budget, SROT_MOVE parameters
  srot_arming.py     the arming interlocks: firmware rev, thruster power, depth loop
  srot_telemetry.py  attitude, IMU, batteries, the telemetry snapshot
  srot_health.py     STATUSTEXT, the boot burst, reboots, ESC/thruster health, leak
  srot_params.py     PARAM read/set, stream rates, the preflight parameter checks
  srot_bench.py      motor test / detect, autotune, motor tune (props clear only)
  srot_uplink.py     vision target, speed and position sent TO the board
  srot_payload.py    `SrotPayload`: fire(N) on board channel N
  _srot_base.py      the shared names, and the MAVLink 2 import every part uses
"""

from __future__ import annotations

import collections
import math
import threading
import time

from ._srot_base import mavutil, _ARMED_FLAG, _POLL_S, _LINK_STALE_S, _ack_is_ours, _rx_age
from .srot_bench import SrotBench
from .srot_health import SrotHealth
from .srot_line import SrotLine
from .srot_params import SrotParams
from .srot_telemetry import SrotTelemetry
from .srot_uplink import SrotUplink

from . import srot_protocol as sp
from ..channel import channel_number
from .srot_arming import SrotArming
from .srot_motion import SrotMotion


_STATUSTEXT_RING = 64      # a boot burst is ~13 lines; this holds several
# A NAMED_VALUE_FLOAT channel older than this reads absent: one that stopped
# arriving must not keep its last value.
NAMED_MAX_AGE_S = 3.0


class SrotFC(SrotArming, SrotMotion, SrotHealth, SrotTelemetry, SrotBench, SrotUplink, SrotLine, SrotParams):
    """The board. Constructed with a pre-opened mavutil master + optional logger
    (the connection lives in the manager / connection_config)."""

    name = 'srot'
    # The last set_depth goal (altitude, negative below the surface) the facade
    # saw succeed; None after surface or disarm. Only reported, never commanded:
    # the board holds where it is when it enters DEPTH_HOLD.
    depth_goal_alt = None

    def __init__(self, master, log=None):
        self.master = master
        self._log = log
        self._tx_lock = threading.Lock()
        # Local SURFACE intent outranks a heartbeat still describing AUTO.
        # Protected by the same lock as writes so a delayed abort's STOP cannot
        # cross a newer surface request. Only an explicit mode request releases it.
        self._surface_requested = False
        self._param_table: dict = {}   # name -> (value, monotonic rx) (#17)
        self._param_fed = False
        self._boot_time = time.time()
        # Last HEARTBEAT from the VEHICLE (autopilot != INVALID). Our own GCS
        # heartbeat and any other GCS on the link (e.g. Bondor) send
        # MAV_AUTOPILOT_INVALID; the reader thread caches the latest HEARTBEAT
        # regardless of source, so mode/armed must prefer the vehicle's.
        self._last_vehicle_hb = None
        # (move_type, speed) of the last translation leg sent, for the abort brake.
        self._last_leg = None
        self._last_mc_mode_warn = 0.0
        # Highest ATTITUDE.time_boot_ms seen, for the unplanned-reboot detector.
        # None until the first sample. See `check_for_reboot()`.
        self._peak_boot_ms = None
        self._reboots = 0
        # Board's SROT_FW_BEHAVIOUR_REV once read: int, or None while unknown.
        self._behaviour_rev = None
        self._behaviour_rev_logged = False
        # Operator escape hatch (ROS param `allow_fw_behaviour_mismatch`). Off by
        # default: the failure this guards is silent, so opting into it must not be.
        self.allow_fw_behaviour_mismatch = False
        # Board's DEPTH_P, read once at preflight. `check_depth_loop_settled` converts
        # DEPTH_CMD back into metres of depth error through it, so a retune of the gain
        # cannot silently move the physical threshold. None -> the firmware default.
        self.depth_p = None
        # name -> (value, monotonic receipt). Our own de-multiplexing of NAMED_VALUE_FLOAT,
        # because pymavlink keeps one message per msgid and SROT rides ~15 names on this one.
        self._named_cache = {}
        # The last COMMAND_ACK addressed to us (or broadcast), kept by the reader
        # thread. pymavlink's one slot per msgid also holds ACKs Hengla addresses
        # to Bondor, which landed on ours and erased it (#627). Until the reader
        # has fed it, `_move_ack` reads the slot (tests and standalone tools).
        self._own_ack = None
        self._own_ack_fed = False
        # Token allocator (param6), and whether MOVE_CAP or a reply confirmed tokens.
        self._move_token = int(time.monotonic() * 1000) % sp.MOVE_TOKEN_MAX
        self._board_tokens = False
        # Successful local MOVE sends in wire order, including STOP.
        self._move_sends = collections.deque(maxlen=32)
        self._flare_lock = threading.Lock()
        self._flare_parts = {}
        self._flare_tick = None
        self._flare_ambiguous = False
        self._flare_last = None
        # STATUSTEXT ring. Same one-slot hazard as NAMED_VALUE_FLOAT: the board
        # bursts ~13 announcements at boot back to back, and pymavlink keeps one
        # message per msgid, so sampling the slot sees the LAST one and loses the
        # rest -- including "Params reset to build defaults", which silently
        # returns JS_GAIN_DEFAULT to 0.5 and LEAK_EN to 0.
        self._statustext_log = collections.deque(maxlen=_STATUSTEXT_RING)
        self._statustext_receipts = collections.deque(maxlen=_STATUSTEXT_RING)
        # The boot burst, kept OUT of the ring: a chatty board can push 64 lines
        # through before preflight reads it, and these are the ones that must
        # not be lost. None until the burst's first line ('RST: ...') arrives,
        # so "not seen" and "seen, nothing wrong" are different answers.
        self._boot_lines = None
        # Per-thruster telemetry presence, parsed from the board's own arm-time
        # announcements. None until the board has said something -- absence is
        # not "all healthy". See `esc_presence()`.
        self._esc_present = None
        self._esc_lost = set()
        self._esc_silent = set()
        self._esc_turned = set()
        self._esc_blocks = {}          # see `note_esc_status`
        self._esc_blocks_fed = False
        self._last_nvf = None
        # battery id -> (voltage_v, current_a, stamp). SAME single-slot trap as
        # NAMED_VALUE_FLOAT, one layer down: the board sends TWO BATTERY_STATUS
        # instances (0 = PM1 electronics, 1 = PM2 thruster pack over ESP-NOW) and
        # pymavlink caches one message per MSGID, not per instance.
        self._battery_cache = {}
        self._battery_steps = {}       # id -> recent |dV| between samples
        self._battery_last = {}        # id -> previous voltage
        self._last_batt = None
        # Separate from allow_fw_behaviour_mismatch ON PURPOSE. That flag means "I
        # accept an unknown firmware revision"; this one means "I accept that the
        # depth loop is currently demanding full heave". They are different risks and
        # an operator who needs one must not be forced to silence the other.
        self.allow_saturated_depth_arm = False
        # Bench escape hatch (ROS param `allow_unknown_kill_switch`). With it off,
        # arm() refuses while the kill switch state is UNKNOWN -- no second-board
        # link -- because an untethered vehicle must not arm on a kill it cannot
        # see (issue #71, owner decision 2026-11-09).
        self.allow_unknown_kill_switch = False

    def _vehicle_hb(self):
        """Latest HEARTBEAT from the vehicle, ignoring GCS/loopback frames.

        The board reports MAV_AUTOPILOT_GENERIC; a GCS/companion reports
        MAV_AUTOPILOT_INVALID. Test doubles omit the field -> default 0 (GENERIC)
        so a scripted vehicle heartbeat is accepted."""
        msg = self._cache('HEARTBEAT')
        if msg is None:
            return self._last_vehicle_hb
        if getattr(msg, 'autopilot', 0) == mavutil.mavlink.MAV_AUTOPILOT_INVALID:
            return self._last_vehicle_hb        # GCS / our own loopback -- skip
        self._last_vehicle_hb = msg
        return msg

    # ------------------------------------------------------------------ #
    #  Low-level send / read helpers                                      #
    # ------------------------------------------------------------------ #
    def _command_long(self, command, p1=0.0, p2=0.0, p3=0.0, p4=0.0,
                      p5=0.0, p6=0.0, p7=0.0, confirmation=0,
                      preserve_surface=False, abort_fn=None):
        if command == sp.CMD_SROT_MOVE:
            # An on-board primitive ramps its own demand, so the host's record
            # of what it sent stops being true. Only the board's DEM_* echo
            # (firmware with #33) can say what the thrusters are asked now.
            self._demand = None
        with self._tx_lock:
            # Admission must be checked after waiting for the writer. A safety
            # command may have completed while this caller was queued for TX.
            if abort_fn is not None and abort_fn():
                return False
            if preserve_surface and (self._surface_requested or self.get_mode() == 'SURFACE'):
                return False
            if command == sp.CMD_SROT_MOVE and self._surface_requested:
                return False
            mode_change = command == mavutil.mavlink.MAV_CMD_DO_SET_MODE
            surface = mode_change and int(p2) == sp.MODE_INTS['SURFACE']
            if surface:
                self._surface_requested = True
            move_sent_at = time.monotonic() if command == sp.CMD_SROT_MOVE else None
            self.master.mav.command_long_send(
                sp.VEHICLE_SYSID, sp.VEHICLE_COMPID, command, confirmation,
                float(p1), float(p2), float(p3), float(p4),
                float(p5), float(p6), float(p7))
            if move_sent_at is not None:
                self._move_sends.append((p6, move_sent_at))
            if mode_change and not surface:
                self._surface_requested = False
        return True

    def _cache(self, msgtype):
        return self.master.messages.get(msgtype)

    def _clear_ack(self):
        """Discard the previous command's replies before issuing the next one.

        STATUSTEXT goes with the ACK, and that is not tidiness. pymavlink keeps
        ONE message per msgid, and STATUSTEXT is the ONLY thing separating two
        opposite operator instructions: fw rev 13 answers both "board busy,
        safe to retry" and "refused -- arm first" with ACK_TEMPORARILY_REJECTED,
        and `_terminal_reason` tells them apart by reading the board's text.

        Left uncleared, an "arm first" from an earlier disarmed attempt sits in
        that slot indefinitely. The next genuine state-lock rejection then reads
        as "the board is DISARMED. Arm, then retry." on a board that is armed --
        so the operator acts on the wrong half of a fork whose whole purpose is
        to be unambiguous. Same one-slot hazard as PARAM_VALUE and
        NAMED_VALUE_FLOAT, but here it is load-bearing.
        """
        self.master.messages.pop('COMMAND_ACK', None)
        self.master.messages.pop('STATUSTEXT', None)
        self._own_ack = None

    def note_command_ack(self, msg):
        """Reader-thread hook: keep a COMMAND_ACK only if the board sent it to us."""
        self._own_ack_fed = True
        if _ack_is_ours(msg):
            self._own_ack = msg

    def _ack_for(self, command, since=None):
        """Our latest COMMAND_ACK for `command`, or None. The one way to read one.

        With `since`, only an ACK received after that monotonic time: clearing the
        slot does nothing about one still in the socket buffer, which the reader
        parses a moment later and which then looks like the new command's answer
        (measured with back-to-back DO_SET_SERVO).
        """
        ack = (self._own_ack if getattr(self, '_own_ack_fed', False)
               else self._cache('COMMAND_ACK'))
        if ack is None or getattr(ack, 'command', None) != command or not _ack_is_ours(ack):
            return None
        if since is not None and _rx_age(ack) >= time.monotonic() - since:
            return None
        return ack

    def _named_value(self, name, max_age_s: float = NAMED_MAX_AGE_S):
        """Latest NAMED_VALUE_FLOAT for `name`, or None if it has not arrived recently.

        Why this is not a one-line cache read. SROT multiplexes MV_STATE / LEAK / WTEMP /
        Gain / curr / kill and a dozen stack counters onto NAMED_VALUE_FLOAT, and pymavlink
        keeps exactly ONE message per msgid. Reading `master.messages['NAMED_VALUE_FLOAT']`
        and comparing `.name` therefore succeeds only when the value you want happened to be
        the most recent to arrive -- roughly 1 call in 15. Against LEAK that is not a latency
        problem, it is a LOTTERY on whether we ever observe a flooding hull.

        The reader-side fix is to keep our OWN per-name table rather than sampling a slot
        fifteen other names are overwriting.

        (The board also publishes LEAK on the SYS_STATUS extended health bits now -- the
        structurally correct home for it, and verified on the wire. We cannot read it:
        pymavlink 2.4.49's SYS_STATUS schema has 13 fields and no extensions, so those bytes
        are parsed away before we see them. See srot_protocol.SYS_STATUS_HAS_EXTENDED_HEALTH.)

        `max_age_s` matters for the same reason absence matters everywhere else here: a value
        that stopped arriving must read None, not its value from four minutes ago.
        """
        self._drain_named()
        hit = self._named_cache.get(name)
        if hit is None:
            return None
        value, stamp = hit
        return value if (time.monotonic() - stamp) <= max_age_s else None

    def move_report(self):
        """`(phase, type, progress)` of the move the board reports running now.

        `''`, `''`, NaN when nothing was reported within `MOVE_REPORT_MAX_AGE_S`:
        the board goes quiet between moves, and a phase heard earlier is not the
        phase now. A hint for the operator and the scorecard; the terminal ACK
        alone decides completion (#615).
        """
        def fresh(name):
            return self._named_value(name, max_age_s=sp.MOVE_REPORT_MAX_AGE_S)

        def named(table, v):
            if v is None:
                return ''
            return table.get(int(v), f'unknown {int(v)}')

        prog = fresh('MV_PROG')
        return (named(sp.MV_STATE_NAMES, fresh('MV_STATE')),
                named(sp.MV_TYPE_NAMES, fresh('MV_TYPE')),
                float(prog) if prog is not None else math.nan)

    def named_values(self) -> dict:
        """Every channel heard so far: name -> (value or None once stale, age in s).

        The whole table, for the operator's view of the link; a control
        decision reads its one channel through `_named_value`.
        """
        self._drain_named()
        now = time.monotonic()
        out = {}
        for name, (value, stamp) in self._named_cache.copy().items():   # the reader writes it
            age = now - stamp
            out[name] = (value if age <= NAMED_MAX_AGE_S else None, age)
        return out

    def flare_order(self, max_age_s: float = 3.0):
        """The run order the board latched, or None.

        The three scalars must belong to the same board stream tick. Cached
        age advances on the monotonic clock; latched_at is a retained wall-time
        estimate, never recomputed from the current publish time. It includes
        unknown first-delivery latency and is not an authenticated mission ID.
        """
        self._drain_named()
        with self._flare_lock:
            if self._flare_ambiguous:
                return None
            parts = [self._flare_parts.get(n) for n in
                     ('FLARE_ORD', 'FLARE_NON', 'FLARE_AGE')]
            now = time.monotonic()
            if any(p is None or not 0.0 <= now - p[2] <= max_age_s for p in parts):
                return None
            if len({p[1] for p in parts}) != 1:
                return None
            digits, nonce, age = (p[0] for p in parts)
            if not all(math.isfinite(v) for v in (digits, nonce, age)):
                return None
            colours = sp.flare_order_from_digits(digits)
            if (colours is None or not nonce.is_integer()
                    or not 0 <= nonce <= 65535 or age < 0.0):
                return None
            board_ms = parts[0][1]
            latched_at = parts[2][3] - age
            last = self._flare_last
            if last is not None:
                delta = (board_ms - last[0]) & 0xffffffff
                if delta >= 0x80000000:
                    return None
                same_order = (colours, int(nonce)) == last[1:3]
                if delta == 0 and not same_order:
                    return None  # two identities in one stream tick are ambiguous
                if same_order:
                    latched_at = min(latched_at, last[3])
            self._flare_last = (board_ms, colours, int(nonce), latched_at)
            return {'colours': colours, 'nonce': int(nonce),
                    'age_s': age + now - parts[2][2], 'latched_at': latched_at}

    def _drain_named(self):
        """Fold the currently-cached NAMED_VALUE_FLOAT into our per-name table.

        Cheap and idempotent. It cannot recover names overwritten between calls -- only a
        reader-thread hook can (see `note_named_value`) -- but it means each name survives in
        our table for `max_age_s` instead of only until the next NAMED_VALUE_FLOAT of ANY
        name lands.

        Each message is folded once, and that identity check is load-bearing: pymavlink
        never clears its slot, so re-folding the same object would re-stamp it as fresh on
        every call and `max_age_s` could never fire -- a value from a dead link would read
        as current forever, which is the exact failure the freshness stamp exists to catch.
        """
        msg = self._cache('NAMED_VALUE_FLOAT')
        if msg is not None and msg is not self._last_nvf:
            self._last_nvf = msg
            self.note_named_value(msg)

    def note_named_value(self, msg):
        """Hook for the manager's MAVLink reader thread.

        The reader sees EVERY NAMED_VALUE_FLOAT; this object only ever sees whichever one
        last landed in pymavlink's single slot. Calling this from the reader makes the
        multiplexed telemetry lossless -- it is what turns LEAK from probable into
        deterministic. Optional: without it `_drain_named()` degrades to sampling.
        """
        mname = getattr(msg, 'name', '')
        mname = mname.decode() if isinstance(mname, bytes) else str(mname)
        mname = mname.strip('\x00').strip()
        if mname:
            self._named_cache[mname] = (float(msg.value), time.monotonic())
        if mname == 'RPM_VALID':
            self._note_rpm_mask(msg)
        if mname == 'MOVE_CAP' and math.isfinite(float(msg.value)) and (
                int(msg.value) & sp.MOVE_CAP_TOKEN):
            self._board_tokens = True
        if mname in (sp.VEL_ACCEPTED_NAME, sp.VEL_REJECTED_NAME,
                     sp.VEL_DELIVERED_NAME, sp.VEL_REPLACED_NAME) and \
                getattr(msg, 'get_type', lambda: '')() == 'NAMED_VALUE_INT':
            self.note_velocity_count(mname, float(msg.value))
        if mname == sp.VELOCITY_INGEST_NAME and float(msg.value) == 1.0:
            self.note_velocity_ingest()
        if mname == sp.MANUAL_EXT_NAME and math.isfinite(float(msg.value)) \
                and 0.0 <= float(msg.value) < 256.0:
            self.note_manual_ext(int(msg.value))
        if mname == sp.FLOW_INGEST_NAME and float(msg.value) == 1.0:
            self.note_flow_ingest()
        if mname in ('FLARE_ORD', 'FLARE_NON', 'FLARE_AGE'):
            try:
                if (msg.get_srcSystem(), msg.get_srcComponent()) != (
                        sp.VEHICLE_SYSID, sp.VEHICLE_COMPID):
                    return
                board_ms = msg.time_boot_ms
                rx = float(msg._mono)
                now, wall = time.monotonic(), time.time()
                if (not isinstance(board_ms, int) or not 0 <= board_ms <= 0xffffffff
                        or not math.isfinite(rx) or rx > now):
                    return
            except (AttributeError, TypeError, ValueError):
                return
            with self._flare_lock:
                if self._flare_tick is not None:
                    delta = (board_ms - self._flare_tick) & 0xffffffff
                    if delta >= 0x80000000:
                        return
                else:
                    delta = 1
                if delta:
                    self._flare_parts.clear()
                    self._flare_tick = board_ms
                    self._flare_ambiguous = False
                previous = self._flare_parts.get(mname)
                if previous is not None:
                    if float(msg.value) != previous[0]:
                        self._flare_ambiguous = True
                    return  # an identical cohort replay cannot renew receipt age
                self._flare_parts[mname] = (float(msg.value), board_ms, rx,
                                            wall - (now - rx))

    def _log_info(self, msg):
        if self._log is not None:
            self._log.info(msg)

    def _log_warn(self, msg):
        if self._log is not None:
            self._log.warning(msg)

    # ------------------------------------------------------------------ #
    #  Liveness / heartbeat                                               #
    # ------------------------------------------------------------------ #
    def send_gcs_heartbeat(self) -> None:
        """>=1 Hz companion HEARTBEAT -- MANDATORY: 5 s of silence trips the board's
        GCS failsafe and SURFACEs the vehicle mid-mission.

        ONBOARD_CONTROLLER, not GCS: we are a companion computer, and now that we
        also identify as compid 191 (MAV_COMP_ID_ONBOARD_COMPUTER) declaring
        MAV_TYPE_GCS would contradict that on the same frame -- exactly the
        ambiguity the compid change exists to remove.

        Safe: nothing reads the field. The firmware's heartbeat handler branches on
        sysid/compid only (fw mav_commands.cpp:687), and our own `_vehicle_hb`
        filter keys on `autopilot == MAV_AUTOPILOT_INVALID`, which is unchanged --
        so our loopback frames are still correctly ignored.
        """
        with self._tx_lock:
            self.master.mav.heartbeat_send(
                mavutil.mavlink.MAV_TYPE_ONBOARD_CONTROLLER,
                mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)

    def link_alive(self) -> bool:
        hb = self._vehicle_hb()
        if hb is None:
            return False
        age = _rx_age(hb)
        return age <= _LINK_STALE_S

    def is_armed(self) -> bool:
        """The armed bit of the last vehicle heartbeat, however old.

        For a decision that must not act on stale or missing state, use
        `armed_state()`, which says when it does not know."""
        hb = self._vehicle_hb()
        return bool(hb and (hb.base_mode & _ARMED_FLAG))

    def armed_state(self, max_age_s: float = _LINK_STALE_S):
        """True / False from a heartbeat younger than `max_age_s`, else None.

        None means UNKNOWN: no heartbeat yet, or the link went quiet. A safety
        decision must treat it as "may be armed", never as disarmed (issue #70).
        """
        hb = self._vehicle_hb()
        if hb is None or _rx_age(hb) > max_age_s:
            return None
        return bool(hb.base_mode & _ARMED_FLAG)

    def armed_heard_since(self, sent: float):
        """The armed bit of a vehicle heartbeat RECEIVED after `sent`, else None.

        pymavlink keeps the last heartbeat for ever, so the cached one can be
        minutes old and from before the command. Only a heartbeat heard after
        the command can confirm what the command did (the same rule `set_mode`
        follows).
        """
        hb = self._vehicle_hb()
        if hb is None or _rx_age(hb) >= time.monotonic() - sent:
            return None
        return bool(hb.base_mode & _ARMED_FLAG)

    # ------------------------------------------------------------------ #
    #  Arm / disarm / mode                                               #
    # ------------------------------------------------------------------ #
    def arm(self, timeout: float = 15.0, abort=None):
        """COMPONENT_ARM_DISARM p1=1. ACK carries a rejection (pre-arm), then poll
        HEARTBEAT for the armed bit. Honours ``abort`` (()->bool) mid-poll.

        Gated on the board's firmware behaviour revision: arming is the last point
        before anything can move, and every path to motion goes through it, so it is
        where a known-too-old board has to be turned away. See `check_behaviour_rev`.
        """
        ok, reason = self.check_behaviour_rev(for_arm=True)
        if not ok:
            return False, reason
        ok, reason = self.check_depth_loop_settled()
        if not ok:
            return False, reason
        ok, reason = self.check_thruster_power()
        if not ok:
            return False, reason
        return self._arm_disarm(True, timeout, abort)

    def disarm(self, timeout: float = 15.0, *, preserve_surface=False, abort_fn=None):
        return self._arm_disarm(False, timeout, abort=abort_fn,
                                preserve_surface=preserve_surface)

    def mode_heard_since(self, sent: float):
        """The mode name of a vehicle heartbeat RECEIVED after `sent`, else None."""
        hb = self._vehicle_hb()
        if hb is None or _rx_age(hb) >= time.monotonic() - sent:
            return None
        return sp.mode_name(int(hb.custom_mode))

    # The board heartbeats at 1 Hz (fw mav_stream.cpp, HEARTBEAT 1000 ms). A
    # confirmation needs a heartbeat sent after the command, so any wait for
    # one must be longer than a period, with a margin for one dropped frame.
    _CONFIRM_DISARM_S = 2.5

    def _arm_disarm(self, arm: bool, timeout: float, abort, preserve_surface=False):
        """Send ARM or DISARM and confirm it from a heartbeat heard afterwards.

        Success means the board said so after the command. No heartbeat since
        the command is UNCONFIRMED, not success: before issue #70 a disarm with
        no heartbeat at all, or with a cached DISARMED one from before the
        command, returned (True, 'DISARMED') without hearing the board.
        """
        want = 1.0 if arm else 0.0
        if abort is not None and abort():
            return False, 'ABORTED_BEFORE_SEND'
        self._clear_ack()
        sent = time.monotonic()
        if self._command_long(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
                              p1=want, preserve_surface=preserve_surface,
                              abort_fn=abort) is False:
            return False, 'ABORTED_OR_SUPERSEDED_BY_SURFACE'
        deadline = sent + timeout
        while time.monotonic() < deadline:
            if abort is not None and abort():
                return (self._disarm_after_abort() if arm else
                        (False, 'DISARM_SUPERSEDED'))
            ack = self._ack_for(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, since=sent)
            if ack is not None:
                if ack.result == sp.ACK_FAILED:
                    st = self._statustext()
                    return False, f'PREARM_REJECTED: {st}' if st else 'PREARM_REJECTED'
                if ack.result == sp.ACK_DENIED:
                    return False, 'DENIED'
            if self.armed_heard_since(sent) == arm:
                return True, 'ARMED' if arm else 'DISARMED'
            time.sleep(_POLL_S)
        if self.armed_heard_since(sent) is None:
            return False, 'UNCONFIRMED (no vehicle heartbeat since the command)'
        return False, 'NO_STATE_CHANGE (timeout)'

    def _disarm_after_abort(self):
        """Cancelled mid-arm: disarm, and only call it done once the board says so.

        A dropped frame must not strand the hull armed while the caller believes
        it aborted. The disarm is re-sent every half second until a heartbeat
        heard after the first one shows DISARMED, or the window closes.
        """
        sent = time.monotonic()
        deadline = sent + self._CONFIRM_DISARM_S
        next_send = sent
        while time.monotonic() < deadline:
            if time.monotonic() >= next_send:
                if self._command_long(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
                                      p1=0.0, preserve_surface=True) is False:
                    return False, 'ABORTED_SUPERSEDED_BY_SURFACE'
                next_send = time.monotonic() + 0.5
            time.sleep(_POLL_S)
            if self.armed_heard_since(sent) is False:
                return False, 'ABORTED'
        return False, 'ABORTED_DISARM_UNCONFIRMED'

    def set_mode(self, mode: str, timeout: float = 8.0, *, preserve_surface=False,
                 abort_fn=None):
        """DO_SET_MODE (176) with custom_mode. Refusal (e.g. DEPTH_HOLD/AUTO with no
        depth sensor -> board falls back to STABILIZE + STATUSTEXT) is reported."""
        target = sp.mode_int(mode)
        if target is None:
            return False, (f"unknown SROT mode '{mode}' -- valid: "
                       f"{', '.join(sorted(sp.MODE_INTS))}")
        if target == sp.MODE_POS_HOLD:
            rev = self.read_behaviour_rev()
            if rev is None or rev < sp.POS_HOLD_MIN_BEHAVIOUR_REV:
                return False, (f'POS_HOLD needs behaviour revision '
                               f'{sp.POS_HOLD_MIN_BEHAVIOUR_REV} (srot #222); the board '
                               f'reports {rev}. Flash esp32-icm-arati from srot main.')
        preempts = target == sp.MODE_INTS['SURFACE']
        sent = time.monotonic()
        if self._command_long(
            mavutil.mavlink.MAV_CMD_DO_SET_MODE,
            p1=float(mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED),
            p2=float(target), preserve_surface=preserve_surface, abort_fn=abort_fn) is False:
            return False, 'ABORTED_OR_SUPERSEDED_BY_SURFACE'
        deadline, asked = sent + timeout, sent
        while time.monotonic() < deadline:
            # POS_HOLD is turned down when the newest camera speed is a moment too old, and
            # the next one is 70 ms away: keep asking.
            if target == sp.MODE_POS_HOLD and time.monotonic() - asked > 1.0:
                asked = time.monotonic()
                if self._command_long(
                        mavutil.mavlink.MAV_CMD_DO_SET_MODE,
                        p1=float(mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED),
                        p2=float(target), abort_fn=abort_fn) is False:
                    return False, 'ABORTED_OR_SUPERSEDED_BY_SURFACE'
            hb = self._vehicle_hb()
            # Only a heartbeat heard since the command. pymavlink keeps the last
            # one forever, so a cache that already showed the target -- or a link
            # that died minutes ago in that mode -- confirmed the change at once,
            # and the caller drove on a mode the board may not be in. The vision
            # verbs rely on this to know MANUAL_CONTROL will be honoured.
            # (Cloud audit, 2026-11-07.)
            if (hb is not None and int(hb.custom_mode) == target
                    and _rx_age(hb) < time.monotonic() - sent):
                return True, mode
            # The board's own refusal, instead of waiting out the timeout. Not for
            # SURFACE: ACK 176 names no request, so the refusal of a mode change
            # that surfacing displaced reads the same, and surfacing must not give
            # up on it. ACCEPTED proves admission only; the heartbeat decides.
            ack = None if preempts else self._ack_for(
                mavutil.mavlink.MAV_CMD_DO_SET_MODE, since=sent)
            if ack is not None and ack.result in (
                    sp.ACK_DENIED, sp.ACK_TEMPORARILY_REJECTED, sp.ACK_FAILED):
                st = self._statustext(since=sent)
                return False, (f'{mode} refused: {sp.ACK_NAMES.get(ack.result, ack.result)}'
                               + (f' ({st})' if st else ''))
            time.sleep(_POLL_S)
        cur = sp.mode_name(getattr(self._vehicle_hb(), 'custom_mode', -1))
        st = self._statustext()
        return False, f'mode stayed {cur}' + (f' ({st})' if st else '')

    # ------------------------------------------------------------------ #
    #  Manual (the streamed servo primitive)                             #
    # ------------------------------------------------------------------ #

    # Modes in which the firmware overwrites the pilot axes, so a MANUAL_CONTROL
    # frame sent in them is discarded with no error. Derived from the mode switch
    # in `task_control_loop.cpp:computeDemands` -- see `manual()` for the lines.
    # DEPTH_HOLD is deliberately ABSENT: it discards only heave (the depth PID owns
    # it) while surge/sway/yaw pass through, which is a legitimate driving mode.
    _MANUAL_DISCARDING_MODES = frozenset({'AUTO', 'SURFACE'})
    _MANUAL_WARN_PERIOD_S = 5.0   # 20 Hz stream: warn at most once per 100 frames

    # A MANUAL_CONTROL frame older than this is not a demand in force: the
    # board's own pilot-input timeout is longer, but a writer that stopped
    # streaming has stopped commanding, and a stale demand would be modelled
    # as a live one.
    DEMAND_FRESH_S = 0.25

    # The board's own echo of what its mixer was handed (DEM_FWD / DEM_LAT,
    # srot-control-board PR #33). It rides the NAMED_VALUE_FLOAT block, whose
    # default period is 500 ms, so two periods is the oldest echo still in force.
    DEMAND_ECHO_FRESH_S = 1.0

    # -- payload (PCA9685 on the board -- integrated, no separate USB ESP32) --- #
    def set_servo(self, channel_1based: int, us: int, *, abort_fn=None) -> bool:
        """DO_SET_SERVO (183): drive PCA9685 servo `channel_1based` (1-based, so PCA
        ch 0 -> channel_1based=1) to `us` µs. Raw firmware match -- the exact command
        the SROT board dispatches to its servo expander.

        CLAMPED to SERVO_MIN_US..SERVO_MAX_US, and it says so when it clamps.
        Those constants existed and were unused, so the host sent whatever it was
        given and relied on the expander to cope -- the same shape as relying on
        the board to clamp `gain`. A limit enforced only at the far end is not a
        limit this side can reason about, and on a role-2 switch channel (>=1500
        = ON) an out-of-band value is indistinguishable from a deliberate one.
        """
        channel = channel_number(channel_1based, low=1, high=sp.PCA9685_NUM_CH)
        raw = int(us)
        clamped = max(sp.SERVO_MIN_US, min(sp.SERVO_MAX_US, raw))
        if clamped != raw:
            self._log_warn(
                f'[SROT ] set_servo ch{channel}: {raw} us is outside '
                f'{sp.SERVO_MIN_US}-{sp.SERVO_MAX_US}, clamped to {clamped}')
        return self._command_long(sp.CMD_DO_SET_SERVO, p1=float(channel),
                                  p2=float(clamped), abort_fn=abort_fn)

    def set_servo_acked(self, channel_1based: int, us: int, timeout: float, *, abort_fn=None):
        """`set_servo` + the board's COMMAND_ACK result, or None if it never answered.

        The payload path needs to know what the board DID with the command, and the
        only feedback the firmware offers is this ACK -- there is no actuator readback
        of any kind. Separate from `set_servo` because the plain form is a raw
        fire-and-forget wire wrapper and several callers want it that way.

        ON and OFF are the SAME command id (183) and pymavlink keeps one message
        per msgid, so the ACK slot MUST be cleared immediately before each send or
        this reads the previous pulse's answer. That is the same single-slot hazard
        documented at length in `_named_value`.

        Clearing the cache is NOT sufficient on its own, and this was MEASURED:
        probing the live board with back-to-back DO_SET_SERVO commands read the
        PREVIOUS command's DENIED as the next command's answer, because clearing
        pymavlink's cache does nothing about an ACK still sitting in the socket
        buffer -- the reader parses it in a moment later and it lands in the slot
        looking fresh. Filtering on the command id cannot separate them either:
        ON and OFF are both 183. So also require the ACK to be NEWER than our send.
        """
        self._clear_ack()
        sent = time.monotonic()
        if self.set_servo(channel_1based, us, abort_fn=abort_fn) is False:
            from .base import ACTUATION_NOT_SENT
            return ACTUATION_NOT_SENT
        deadline = sent + timeout
        while time.monotonic() < deadline:
            ack = self._ack_for(sp.CMD_DO_SET_SERVO, since=sent)
            if ack is not None:
                return int(ack.result)
            time.sleep(_POLL_S)
        return None

    def send_heartbeat(self):
        """Alias: the manager's `_HeartbeatThread` calls this -- on SROT it IS the
        mandatory >=1 Hz GCS HEARTBEAT (2 Hz thread > the 1 Hz failsafe floor)."""
        self.send_gcs_heartbeat()

    def send_neutral(self):
        """Safe idle: zero MANUAL_CONTROL with heave neutral.

        NOT "STABILIZE holds", which is what this said until B28. After any
        SROT_MOVE the board is still in AUTO, where this frame is discarded
        outright -- benign here only because the frame is all zeros and AUTO's
        own idle demand is also zero. Only a defensive fallback on SROT;
        stop/pause route through move()."""
        self.manual(0.0, 0.0, 0.0, 0.0)


# The verbs the board runs as one SROT_MOVE. Every other verb is host-side:
# arm/disarm/set_mode, fire, motor_test and the two vision verbs (which stream
# MANUAL_CONTROL in DEPTH_HOLD, never entering AUTO).
MOVE_VERBS = frozenset({
    'move_forward', 'move_back', 'move_left', 'move_right',
    'yaw_left', 'yaw_right', 'turn', 'set_depth', 'stop', 'pause', 'style_roll',
    'move_distance', 'move_arc', 'go_to_seen', 'follow',
})
