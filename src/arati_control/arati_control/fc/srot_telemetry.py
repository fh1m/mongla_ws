"""Reading the vehicle: attitude, IMU, batteries, and the one telemetry snapshot.

Every read is a non-blocking look in pymavlink's message cache, filled by the
manager's reader thread (the threading rule in `srot_fc.py`). A value the board
did not send, or sent too long ago, is NaN or None here, never 0.

Mixed into `SrotFC`.
"""
from __future__ import annotations

import collections
import math
import time

from ._srot_base import _ARMED_FLAG, _LINK_STALE_S, _rx_age, mavutil, _finite
from .base import Telemetry
from . import srot_protocol as sp


class SrotTelemetry:
    """The telemetry part of `SrotFC` (see the module docstring)."""

    def _note_rpm_mask(self, msg):
        # Firmware sends the two banks immediately before the mask. Copy the
        # matching burst here, before the reader replaces either cache entry.
        if (msg.get_srcSystem(), msg.get_srcComponent()) != (sp.VEHICLE_SYSID, sp.VEHICLE_COMPID):
            return
        previous = getattr(self, '_rpm_burst', None)
        if previous is not None and previous[0] is msg:
            return
        value = float(msg.value)
        mask = int(value) if value.is_integer() and 0 <= value <= 255 else 0
        slots = [None] * 8
        for bank, name in enumerate(('ESC_TELEMETRY_1_TO_4', 'ESC_TELEMETRY_5_TO_8')):
            block = self._cache(name)
            if (block is None or not 0 <= _rx_age(block) < 0.1
                    or (block.get_srcSystem(), block.get_srcComponent()) != (sp.VEHICLE_SYSID, sp.VEHICLE_COMPID)
                    or block.get_seq() != (msg.get_seq() - 2 + bank) % 256):
                continue
            for i, (rpm, present) in enumerate(zip(block.rpm[:4], block.count[:4])):
                channel = bank * 4 + i
                if present and mask & (1 << channel):
                    slots[channel] = int(rpm)
        self._rpm_burst = (msg, tuple(slots))

    def telemetry(self) -> Telemetry:
        t = Telemetry()
        hb = self._vehicle_hb()
        if hb is not None:
            t.armed = bool(hb.base_mode & _ARMED_FLAG)
            t.mode = sp.mode_name(hb.custom_mode)
            t.link_alive = _rx_age(hb) <= _LINK_STALE_S
        att = self._fresh('ATTITUDE')
        if att is not None:
            t.yaw_deg = math.degrees(att.yaw) % 360.0
            t.roll_deg = math.degrees(att.roll)
            t.pitch_deg = math.degrees(att.pitch)
        # Depth: NEGATIVE below the surface, as
        # AratiState.msg documents. VFR_HUD.alt is already in that convention
        # (fw sends alt = -depth), so pass it through -- see get_attitude().
        # Stays NaN until VFR_HUD arrives (10 Hz).
        #
        # Gated on baro health, and that gate is not optional. Unlike
        # SCALED_PRESSURE2 and WTEMP -- which the firmware SUPPRESSES when the
        # barometer is unhealthy or stale -- VFR_HUD is sent unconditionally
        # (fw mav_stream.cpp:258). So a board with NO Bar30 fitted at all still
        # streams `alt = -0.000` forever, and passing that through publishes a
        # confident 0.00 m on /arati/state, in [STATE], and into every depth guard
        # that compares against a negative constant. Read the health bit instead;
        # the board already refuses DEPTH_HOLD/AUTO on the same condition
        # (fw task_control_loop.cpp:107 and :348), so this stays consistent with
        # what the vehicle will actually let you do.
        vhud = self._fresh('VFR_HUD')
        if vhud is not None and self._baro_healthy() is not False:
            t.depth_m = float(vhud.alt)
        # Read through the per-instance table, NOT `_cache('BATTERY_STATUS')`. The raw
        # slot holds whichever instance landed last, so this line used to claim
        # "id 0 = electronics pack" while actually reporting the THRUSTER pack about
        # half the time -- caught by a live smoke test showing battery_voltage and
        # thruster_voltage identical at 14.63 V when PM1 reads ~1.35 V.
        batteries = self.get_batteries()
        main = batteries.get(sp.BATTERY_ID_MAIN)
        if main is not None:
            t.battery_voltage = main['voltage']
        # Once the board advertises validity, never fall back to a stale
        # unsigned bank. Only the immediately preceding pair can supply RPM.
        self._drain_named()
        burst = getattr(self, '_rpm_burst', None)
        if burst is not None:
            marker, slots = burst
            if 0 <= _rx_age(marker) < 0.5:
                t.rpm = slots
        else:
            esc = self._cache('ESC_STATUS')
            if esc is not None:
                t.rpm = tuple(int(r) for r in getattr(esc, 'rpm', ()) or ())
            else:
                # Old boards have no marker. Preserve output indices and
                # withhold ambiguous zeroes until their firmware is updated.
                slots = [None] * 8
                for bank, name in enumerate(('ESC_TELEMETRY_1_TO_4', 'ESC_TELEMETRY_5_TO_8')):
                    block = self._cache(name)
                    if block is None or not 0 <= _rx_age(block) < 0.5:
                        continue
                    for i, (rpm, present) in enumerate(zip(block.rpm[:4], getattr(block, 'count', ())[:4])):
                        if present and rpm:
                            slots[bank * 4 + i] = int(rpm)
                if any(v is not None for v in slots):
                    t.rpm = tuple(slots)
        # The latched health bit FIRST, the multiplexed scalar only as a fallback.
        # NAMED_VALUE_FLOAT('LEAK') is deprecated as of rev 3 and is observed
        # roughly one call in fifteen; the bit is deterministic.
        leak_bit = self.sys_status_leak()
        if leak_bit is not None:
            t.leak = leak_bit
        else:
            leak = self._named_value('LEAK')
            if leak is not None:
                t.leak = leak >= 0.5
        wtemp = self._named_value('WTEMP')
        if wtemp is not None:
            t.water_temp_c = wtemp
        # NOT nested under WTEMP. The board SUPPRESSES WTEMP when the barometer is
        # unhealthy, so gating ESC temperatures on it would make thruster temps vanish
        # in exactly the situation where you most want them -- a sick vehicle.
        # The board sends zeros in ESC_TELEMETRY's temperature field and the
        # readings as ESC_TEMP<n>. The field is read only when no name has
        # arrived, and an ESC with no reading is None, not 0 C.
        named = [self._named_value(f'ESC_TEMP{i}') for i in range(1, 9)]
        if any(v is not None for v in named):
            t.esc_temp_c = tuple(None if v is None else int(v) for v in named)
        else:
            for name in ('ESC_TELEMETRY_1_TO_4', 'ESC_TELEMETRY_5_TO_8'):
                block = self._cache(name)
                if block is not None:
                    t.esc_temp_c = t.esc_temp_c + tuple(
                        int(x) for x in getattr(block, 'temperature', ()) or ())

        # Everything below is board-specific. Each stays NaN
        # (not 0.0) when the board has not said it -- the board SUPPRESSES values it
        # cannot stand behind, so absence is a distinct, meaningful state.
        thr = self.get_batteries().get(sp.BATTERY_ID_THRUSTER)
        if thr is not None:
            t.thruster_voltage = thr['voltage']
        for attr, name in (('depth_err_m', 'DEPTH_ERR'), ('depth_out', 'DEPTH_OUT'),
                           ('depth_vel_mps', 'DEPTH_VEL'), ('mag_accuracy', 'MAGACC')):
            val = self._named_value(name)
            if val is not None:
                setattr(t, attr, val)
        # BARO_HEALTH is truncated to 'BARO_HEALT' on the wire: NAMED_VALUE_FLOAT's
        # name field is 10 chars and the board does not shorten it itself. Reading the
        # untruncated name finds nothing, silently -- which is exactly how this value
        # was once read as a health SCORE rather than a fault CODE (3 = not initialised,
        # not "very healthy").
        baro_h = self._named_value(sp.NAME_BARO_HEALTH)
        if baro_h is not None:
            t.baro_health = baro_h
        # Tri-state: absent stays None, so "the board never said" is not "never seen".
        comp = self._named_value('COMP_SEEN')
        if comp is not None:
            t.companion_seen = comp >= 0.5
        # Kill = 0 is not "clear". The kill switch is a rotary knob on the
        # SECOND board and its state crosses to this one over ESP-NOW; on link
        # loss the firmware reports kill=false on purpose --
        # `kill = f ? s_kill : false;  // link lost -> don't assert kill
        # (display-only)` (espnow_link.cpp:49). But it is NOT display-only: it
        # is packed into NAMED_VALUE_FLOAT "KILL" and read here.
        #
        # So a bare `KILL >= 0.5` reads "power is live" for a vehicle whose
        # second board is unpowered, out of range, or simply not built -- and
        # the operator's status line says `KILL clear` while nothing on the
        # vehicle can see the switch at all.
        #
        # BATTERY_STATUS instance 1 is the disambiguator and costs nothing: the
        # board SUPPRESSES it rather than zeroing it when the ESP-NOW link is
        # stale (`if (s.pm2_present) sendBattery(1, ...)`, and pm2_present is
        # gated on ESPNOW_STALE_MS). Its presence therefore IS the link
        # liveness, already demuxed by id in `get_batteries()`.
        if thr is None:
            t.kill_switch = None            # no 2nd-board link -> nobody knows
        else:
            kill = self._named_value('KILL')
            t.kill_switch = None if kill is None else (kill >= 0.5)
            t.kill_source = None if kill is None else 'power board'
            fault = self._named_value('KILL_FAULT')
            t.kill_fault = (None if fault is None or fault != fault   # NaN: link invalid
                            else fault >= 0.5)
        # The state the board itself acts on outranks the inference above: underwater
        # the power board's link is gone and only the board knows the ESCs vouch for the
        # power (srot #219). A board without it leaves the inference standing.
        st = self._named_value(sp.KILL_ST_NAME)
        if st is not None and st == st and st in (sp.KILL_ST_CLEAR, sp.KILL_ST_CUT,
                                                  sp.KILL_ST_UNKNOWN, sp.KILL_ST_WITNESSED):
            t.kill_switch = {sp.KILL_ST_CLEAR: False, sp.KILL_ST_CUT: True,
                             sp.KILL_ST_UNKNOWN: None, sp.KILL_ST_WITNESSED: False}[int(st)]
            t.kill_source = {sp.KILL_ST_CLEAR: 'power board', sp.KILL_ST_CUT: 'power board',
                             sp.KILL_ST_WITNESSED: 'ESC witness'}.get(int(st))
        inh = self._named_value(sp.KILL_INH_NAME)
        if inh is not None and inh == inh:
            t.kill_inhibit = inh >= 0.5
        return t

    # ------------------------------------------------------------------ #
    #  Summary getters -- what the manager's state and HUD paths read      #
    # ------------------------------------------------------------------ #

    def get_attitude(self):
        """{'yaw'(deg 0..360),'roll'(deg),'pitch'(deg),'depth'(m)} or None.

        yaw in degrees (ATTITUDE is radians).

        Depth sign: this stack's convention -- AratiState.msg, set_depth's input
        -- is NEGATIVE below the surface. The board is positive-DOWN internally
        but already negates
        on the wire (`VFR_HUD.alt = -depth`, fw mav_stream.cpp:210-218), so alt is
        ALREADY in our convention. Pass it straight through: negating here too
        made /arati/state.depth_m positive when submerged, which silently
        inverted every one of those guards (they all compare against a negative
        constant, so each just stopped firing).

        Stale is absent. pymavlink keeps the last ATTITUDE forever, so after a
        USB drop this kept returning the final yaw/depth the board ever sent, and
        /arati/state published a frozen, confident vehicle at 2 Hz -- exactly the
        "plausible number standing in for an absent measurement" of safety rule 6.
        ATTITUDE is pinned at 50 Hz, so an ATTITUDE older than `_LINK_STALE_S`
        (the same window `link_alive` uses) means the link, not the vehicle, went
        quiet: None, which every caller already handles as "not yet received"."""
        att = self._cache('ATTITUDE')
        if att is None:
            return None
        age = self.get_attitude_age()
        if age is None or age > _LINK_STALE_S:
            return None
        # Same baro-health gate as telemetry() -- see the long note there. VFR_HUD is
        # NOT suppressed when the barometer is unhealthy, so an ungated read publishes a
        # confident 0.00 m off a board with no Bar30 fitted, and every depth guard here
        # compares against a negative constant (they would simply stop firing).
        depth = math.nan
        vhud = self._fresh('VFR_HUD')
        if vhud is not None and self._baro_healthy() is not False:
            depth = float(vhud.alt)
        # The SAME gate as depth above, on the other sensor. NaN, not a dropped
        # dict: depth is independent of the IMU and is frequently healthy while
        # the BNO is not, so blanking the whole reading would trade one silent
        # failure for another. `AratiState.msg` documents NaN as the absence
        # sentinel for exactly this.
        if self._ahrs_healthy() is False:
            return {'yaw': math.nan, 'roll': math.nan,
                    'pitch': math.nan, 'depth': depth}
        return {
            'yaw':   math.degrees(att.yaw) % 360.0,
            'roll':  math.degrees(att.roll),
            'pitch': math.degrees(att.pitch),
            'depth': depth,
        }

    def get_attitude_age(self):
        att = self._cache('ATTITUDE')
        return None if att is None else _rx_age(att)

    def get_depth_sample(self):
        """Finite depth and its monotonic receipt instant, or None.

        Depth is carried by VFR_HUD, independently of ATTITUDE. A newer IMU
        packet cannot make an old pressure sample verify a reference reset.
        This is receipt evidence; MAVLink VFR_HUD has no capture timestamp.
        """
        msg = self._fresh('VFR_HUD')
        if msg is None or self._baro_healthy() is False:
            return None
        try:
            depth, stamp = float(msg.alt), float(msg._mono)
        except (AttributeError, TypeError, ValueError, OverflowError):
            return None
        if not math.isfinite(depth) or not math.isfinite(stamp):
            return None
        return depth, stamp

    def depth_hold_refusal(self, mode: str = 'DEPTH_HOLD') -> str:
        """Why horizontal motion cannot presently rely on pressure depth hold.

        Read the armed bit and mode from the same heartbeat. Status and the
        pressure-derived altitude must separately carry recent receipt stamps.
        Refusing does not change mode or arm/disarm the board.
        """
        hb = self._vehicle_hb()
        health = self._cache('SYS_STATUS')
        pressure = self._cache('VFR_HUD')
        now = time.monotonic()

        def fresh(msg, max_age):
            at = getattr(msg, '_mono', None)
            return _finite(at) and 0.0 <= now - at <= max_age

        if not fresh(hb, 0.75) or not (getattr(hb, 'base_mode', 0) & _ARMED_FLAG):
            return 'no fresh armed heartbeat'
        if sp.mode_name(getattr(hb, 'custom_mode', None)) != mode:
            return f'board left {mode}'
        bit = mavutil.mavlink.MAV_SYS_STATUS_SENSOR_ABSOLUTE_PRESSURE
        if not fresh(health, 1.5) or not (getattr(health, 'onboard_control_sensors_health', 0) & bit):
            return 'no fresh healthy pressure status in DEPTH_HOLD'
        if not fresh(pressure, 0.75) or not _finite(getattr(pressure, 'alt', None)):
            return 'no fresh finite pressure-derived depth in DEPTH_HOLD'
        return ''

    def mode_kept_refusal(self, mode: str) -> str:
        """Why a verb run with keep_mode must stop: '' while the board is still
        armed in `mode` on a fresh heartbeat, the reason otherwise."""
        hb = self._vehicle_hb()
        at = getattr(hb, '_mono', None)
        if not (_finite(at) and 0.0 <= time.monotonic() - at <= 0.75) \
                or not (getattr(hb, 'base_mode', 0) & _ARMED_FLAG):
            return 'no fresh armed heartbeat'
        if sp.mode_name(getattr(hb, 'custom_mode', None)) != mode:
            return f'board left {mode}'
        return ''

    def get_mode(self):
        """The board's mode, or 'UNKNOWN' -- including when the link has gone quiet.

        A heartbeat older than _LINK_STALE_S says what the mode WAS. Reported as
        current, it let a dead link read "STABILIZE" to every caller that gates
        on the mode. (Cloud audit, 2026-11-07.)"""
        hb = self._vehicle_hb()
        if hb is None or _rx_age(hb) > _LINK_STALE_S:
            return 'UNKNOWN'
        return sp.mode_name(hb.custom_mode)

    def _fresh(self, name):
        """The cached `name` message, or None once it is older than _LINK_STALE_S.

        pymavlink keeps the last message of each type forever. ATTITUDE is
        pinned at 50 Hz and VFR_HUD at 10 Hz, so one older than the link window
        means the stream stopped -- and its last value is a plausible number
        standing in for an absent measurement (safety rule 6). VFR_HUD in
        particular was read with no age at all, beside an ATTITUDE that was
        gated, so depth could freeze while yaw went absent. (Cloud audit,
        2026-11-07.)"""
        msg = self._cache(name)
        if msg is None or _rx_age(msg) > _LINK_STALE_S:
            return None
        return msg

    def note_battery(self, msg):
        """Hook for the manager's MAVLink reader thread -- de-multiplex by instance id.

        Measured on the vehicle (2026-08-02): the board streams BATTERY_STATUS id 0
        (PM1, electronics) and id 1 (PM2, thruster pack) at 2 Hz EACH. pymavlink keys
        its cache by msgid, so `master.messages['BATTERY_STATUS']` alternates between
        them -- a live sample showed the slot flipping between **1.35 V and 14.74 V**.
        Reading that slot is therefore a coin flip on WHICH BATTERY you are reporting,
        and the two differ by an order of magnitude, so it cannot even be averaged away.

        Same failure as NAMED_VALUE_FLOAT, one layer down, and the same fix: key by the
        field that distinguishes them and feed it from the only loop that sees them all.
        """
        bid = int(getattr(msg, 'id', 0))
        volts = list(getattr(msg, 'voltages', []) or [])
        raw_mv = volts[0] if volts else 0xFFFF
        voltage = math.nan if raw_mv in (0, 0xFFFF) else raw_mv / 1000.0
        cur = getattr(msg, 'current_battery', -1)
        current = math.nan if cur == -1 else cur / 100.0
        self._note_battery_step(bid, voltage)
        self._battery_cache[bid] = (voltage, current, time.monotonic())

    def _note_battery_step(self, bid: int, voltage: float) -> None:
        """Track how far this instance moves between samples, so an UNWIRED
        sense line can be told from a battery."""
        prev = self._battery_last.get(bid)
        self._battery_last[bid] = voltage
        if math.isfinite(voltage):
            lows = self.__dict__.setdefault('_battery_lows', {}).setdefault(
                bid, collections.deque(maxlen=sp.BATTERY_STEP_WINDOW))
            lows.append(voltage < sp.BATTERY_MIN_V)
        if prev is None or not (math.isfinite(prev) and math.isfinite(voltage)):
            return
        ring = self._battery_steps.setdefault(
            bid, collections.deque(maxlen=sp.BATTERY_STEP_WINDOW))
        ring.append(abs(voltage - prev))
        self.battery_trusted(bid)       # judge every sample, so the latch sees each jump

    def battery_trusted(self, bid: int) -> bool:
        """Is this instance reporting a battery, or an unwired pin?

        Measured on the vehicle 2026-09-22, exclusive port, 41 frames of
        instance 0, nothing else reading:

            span 1.39 .. 25.05 V, sd 8.72 V
            MEDIAN step between consecutive samples 6.48 V (max 20.42)
            57.5 % of steps exceed 2 V

        `get_batteries()` already documents why: "On this vehicle PM1 reads
        ~1.3 V because nothing is wired to GPIO36." The ADC floats, and the
        stack was promoting that float to `battery_voltage` -- the manager
        printed `BAT main 1.39V` on a healthy bench.

        The cost was not only cosmetic. The manager's state LOG is gated on change
        with a 0.20 V battery threshold, and 67.5 % of these steps cross it: in
        one manager run, **2939 of 2939 state-change log lines were this pin**.
        Real state changes were buried under a floating input.

        CORRECTED: this said "`/arati/state` publishes ON CHANGE". It does not
        -- `_publish_state` is called unconditionally from `telemetry_tick`, and
        the change threshold belongs to `_maybe_print_state`, a console printer.
        The guard below is unaffected (a floating pin must not reach
        `battery_voltage` either way); only the attribution was wrong.

        The MEDIAN is the statistic, not the max: one glitchy sample from a real
        pack must not blank it, while a pin that is noise every sample cannot
        hide behind a few quiet ones. A real pack sags ~1 V under load
        (`srot_changes.py`), so the bar sits at 2 V -- between the two by a
        factor of three either way.
        """
        # One snapshot: the reader thread appends to this ring while the timer
        # judges it, and a Python-level walk of a live deque raised 'deque
        # mutated during iteration' on Kutum (bead arati-43l).
        live = self._battery_steps.get(bid)
        ring = list(live) if live else []
        if not ring or len(ring) < sp.BATTERY_STEP_MIN_SAMPLES:
            return True                 # not enough evidence to accuse it
        mid = sorted(ring)[len(ring) // 2]
        # The median alone passed a pin that HOLDS a value between jumps
        # (Kutum 2026-11-22: median step 0 V, sitting at 13-14 V like a pack,
        # jumping to 1.39 V and back). A pack never jumps the bar; one glitch
        # jumps it twice (out and back), so a third jump in the window is a pin.
        jumps = sum(1 for s in ring if s > sp.BATTERY_MAX_STEP_V)
        # The step rules both passed a pin that climbs from its 1.391 V rest in
        # steps under the bar and drops back once (Kutum 2026-11-22, B-149). No
        # pack in service reads under an empty cell; one such frame is a glitch.
        # Interim: the board knows its wiring (upstream ask X, item 4).
        lows = sum(list(getattr(self, '_battery_lows', {}).get(bid, ())))
        # Latched: the pin's quiet spells (1.39 V held for seconds) leave too
        # few jumps in the window and it read as a battery again. A condemned
        # line is released only by a whole window with no jump at all.
        condemned = getattr(self, '_battery_condemned', None)
        if condemned is None:
            condemned = self._battery_condemned = set()
        if (mid > sp.BATTERY_MAX_STEP_V or jumps >= sp.BATTERY_MAX_JUMPS
                or lows >= sp.BATTERY_MAX_LOWS):
            condemned.add(bid)
        elif jumps == 0 and lows == 0 and len(ring) == live.maxlen:
            condemned.discard(bid)
        return bid not in condemned

    def _baro_healthy(self):
        """True / False / None (never reported) from SYS_STATUS's health bitfield.

        Tri-state on purpose: "the board says the barometer is bad" and "we have not
        heard a SYS_STATUS yet" are different, and only the first should suppress a
        depth reading. Treating the second as unhealthy would blank depth for the first
        half-second of every connection.
        """
        msg = self._cache('SYS_STATUS')
        if msg is None:
            return None
        bit = mavutil.mavlink.MAV_SYS_STATUS_SENSOR_ABSOLUTE_PRESSURE
        return bool(int(getattr(msg, 'onboard_control_sensors_health', 0)) & bit)

    def _ahrs_healthy(self):
        """True / False / None (never reported) for the BNO085 behind ATTITUDE.

        The exact tri-state shape as `_baro_healthy`, and for the same reason: a
        board that has not sent SYS_STATUS yet has not said the IMU is bad.

        Measured on the vehicle 2026-09-11, which is why this exists. After a
        bad boot the board reported `present=0x80203c0b health=0x2408` -- 3D_GYRO
        (0x01) and 3D_ACCEL (0x02) present and NOT healthy -- with MAGACC 0.0,
        COMP_SEEN 0.0, YAW_REF 0.0, and it kept streaming ATTITUDE at 10 Hz with
        roll/pitch/yaw AND all three rates EXACTLY 0.0. `SCALED_IMU2` was zero in
        every field including accel, which the firmware packs as `s.lx + s.grx`
        (mav_stream.cpp:230) -- so at rest a live sensor owes ~1000 mG on one
        axis and zero is the sensor, not the encoding.

        A confident 0.0 is the worst possible failure here: `_effective_yaw_deg`
        would publish heading 0.0, and `turn` would believe it was already pointing north. Nothing
        anywhere logged a fault, because nothing asked.

        This is the barometer gate's twin. That half was fixed when a failing
        Bar30 saturated the depth PID; the attitude half was left open, in this
        same file, against the same bitfield.
        """
        msg = self._cache('SYS_STATUS')
        if msg is None:
            return None
        health = int(getattr(msg, 'onboard_control_sensors_health', 0))
        bits = (mavutil.mavlink.MAV_SYS_STATUS_SENSOR_3D_GYRO
                | mavutil.mavlink.MAV_SYS_STATUS_SENSOR_3D_ACCEL)
        # BOTH must be healthy. The attitude solution is a fusion of the two, so
        # either one failing makes the quaternion untrustworthy.
        return (health & bits) == bits

    def _drain_battery(self):
        """Fold the currently-cached BATTERY_STATUS in, once per message object.

        The identity guard is load-bearing for the same reason as `_drain_named`'s:
        pymavlink never clears its slot, so re-folding would re-stamp a dead link's
        last reading as fresh forever.
        """
        msg = self._cache('BATTERY_STATUS')
        if msg is not None and msg is not self._last_batt:
            self._last_batt = msg
            self.note_battery(msg)

    def get_batteries(self, max_age_s: float = 5.0):
        """{id: {'voltage','current'}} for every battery seen recently.

        id 0 = PM1 (electronics rail), id 1 = PM2 (thruster pack, via ESP-NOW from the
        2nd board). An id absent here means it has not been heard -- NOT that it reads
        zero. On this vehicle PM1 reads ~1.3 V because nothing is wired to GPIO36.
        """
        self._drain_battery()
        now = time.monotonic()
        out = {}
        for bid, (v, c, stamp) in self._battery_cache.items():
            if (now - stamp) > max_age_s:
                continue
            # An instance that is measurably noise reports NaN, which renders
            # `--`. Absence renders `--`, never a number -- and a pin that moves
            # 6.48 V between samples is absence wearing a value.
            if not self.battery_trusted(bid):
                v = math.nan
            out[bid] = {'voltage': v, 'current': c}
        return out

    def get_battery(self, max_age_s: float = 5.0):
        """{'voltage','current'} (V/A) for the MAIN battery (id 0), or None.

        The manager reads battery['voltage'] for /arati/state. Pinned to id 0 rather than 'whatever arrived
        last' -- see note_battery for why that distinction is not cosmetic.
        """
        self._drain_battery()
        hit = self._battery_cache.get(sp.BATTERY_ID_MAIN)
        if hit is None:
            return None
        voltage, current, stamp = hit
        # The same expiry as get_batteries: a minute-old reading is not the
        # pack's voltage now (issue #421).
        if time.monotonic() - stamp > max_age_s:
            return None
        if not self.battery_trusted(sp.BATTERY_ID_MAIN):
            voltage = math.nan            # a floating pin is absence (battery_trusted)
        return {'voltage': voltage, 'current': current}

    def get_statustext(self):
        st = self._statustext()
        return st or None

    def get_angular_rates(self, att_msg=None):
        """Body-frame angular rates (rad/s) from ATTITUDE:
        {'roll_rate','pitch_rate','yaw_rate','age_s'} or None. The manager's
        _imu_rates_tick reads the *_rate keys, so they MUST match exactly.

        Also returns `board_ms` -- ATTITUDE.time_boot_ms, THE BOARD'S OWN
        Capture time.

        Why that field matters and why it was being wasted. Measured on this
        vehicle at 50 Hz: the BOARD's interval is 20.00 ms with sd 0.00, and
        the HOST's arrival interval is 20.00 ms with sd 6.67 and p2p 35.12.
        The board's clock is exact; every bit of that jitter is transport
        (ESP32 UART FIFO thresholding plus USB-serial scheduling). Anything
        that stamps on arrival inherits all of it, and de-rotation subtracts
        `f*omega*dt`, so 5 ms costs 1.6 px at 0.64 rad/s.

        This field was already parsed and read by exactly one caller -- the
        unplanned-reboot detector -- and thrown away everywhere else. It is the
        jitter-free time base the flow pipeline needs; `flow_timing.ClockMap`
        maps it onto host time (the board does not implement MAVLink TIMESYNC:
        0 of 12 requests answered, measured).

        `board_ms` is None when the field is absent, never 0 -- absence is not
        the boot instant.

        `att_msg`: one ATTITUDE as the reader thread queued it. Omitted, the
        one-slot cache is read, which holds only the newest of a burst.
        """
        att = self._cache('ATTITUDE') if att_msg is None else att_msg
        if att is None:
            return None
        # ABSENCE, not zeros. A dead BNO streams exact 0.0 rates (measured), and
        # the flow node de-rotates by `f*omega*dt` -- so a zero rate is not a
        # harmless neutral, it is a claim that the hull did not turn.
        if self._ahrs_healthy() is False:
            return None
        age = _rx_age(att) if (getattr(att, '_mono', None) is not None or getattr(att, '_timestamp', 0.0)) else 0.0
        boot = getattr(att, 'time_boot_ms', None)
        return {'roll_rate': float(getattr(att, 'rollspeed', 0.0)),
                'pitch_rate': float(getattr(att, 'pitchspeed', 0.0)),
                'yaw_rate': float(getattr(att, 'yawspeed', 0.0)),
                # The heading of the same sample, so a history of both is paired.
                'yaw_deg': math.degrees(float(getattr(att, 'yaw', math.nan))) % 360.0,
                'age_s': age,
                'board_ms': None if boot is None else int(boot),
                'host_recv_s': float(getattr(att, '_timestamp', 0.0)) or None}

    def get_imu(self, imu_msg=None, att_msg=None):
        """Full 6-DoF inertial sample from SCALED_IMU2, or None.

        `imu_msg` / `att_msg`: a specific SCALED_IMU2 and its ATTITUDE, as the
        manager's reader thread queued them. Omitted, the one-slot cache is read
        -- which a 50 Hz poller of the board's ~44 Hz stream aliases (measured: 384
        of 2501 publishes were repeats, and 42.4 of 44.0 Hz of samples got out).

        {'gyro': (x,y,z) rad/s, 'accel': (x,y,z) m/s^2 INCLUDING gravity,
         'board_ms': int|None, 'host_recv_s': float|None}

        This data was already on the wire and entirely thrown away. The board
        streams SCALED_IMU2 at 50 Hz (60 messages in 6 s, measured) and this
        stack read exactly ONE field off it -- `temperature`, for the water-temp
        readout. Accel and gyro were decoded by pymavlink and discarded every
        single frame. Same shape as the ESC RPM finding: the sensor is paid for
        in bandwidth and never spent.

        The firmware packs accel as `(s.lx + s.grx) / 9.80665 * 1000` in mg and
        gyro as `s.gx * 1000` in mrad/s (mav_stream.cpp:230-240), so accel
        carries gravity and a level hull at rest owes ~1000 mg on one axis.
        Exact zero on all six is the dead-sensor signature, not a neutral
        reading -- which is why this shares `_ahrs_healthy` with the attitude
        path rather than trusting the numbers.

        `board_ms` is the board's own capture time, the jitter-free base
        `flow_timing.ClockMap` maps onto host time. None when absent, never 0.
        """
        imu = self._cache('SCALED_IMU2') if imu_msg is None else imu_msg
        if imu is None:
            return None
        if self._ahrs_healthy() is False:
            return None
        boot = getattr(imu, 'time_boot_ms', None)
        g = 9.80665 / 1000.0          # mg -> m/s^2
        # The board's OWN fused attitude, carried alongside the raw axes.
        # ATTITUDE and SCALED_IMU2 are packed from one `Snap` in one firmware
        # tick, so this is the same instant and needs no second stamp.
        att = self._cache('ATTITUDE') if imu_msg is None else att_msg
        rpy = None if att is None else (float(att.roll), float(att.pitch),
                                        float(att.yaw))
        raw = (float(imu.xacc) * g, float(imu.yacc) * g, float(imu.zacc) * g)
        gyro = (float(imu.xgyro) * 1e-3, float(imu.ygyro) * 1e-3, float(imu.zgyro) * 1e-3)
        self._note_gyro(gyro, rpy)
        return {
            'rpy': rpy,
            'gyro': gyro,
            # VEHICLE frame (FRD), or None until the frame is proven -- see
            # `_accel_in_vehicle_frame`. None, never the raw axes: a consumer
            # handed the wrong frame integrates gravity sideways.
            'accel': self._accel_in_vehicle_frame(raw, rpy),
            'accel_frame': getattr(self, '_accel_frame', None),
            'board_ms': None if boot is None else int(boot),
            'host_recv_s': float(getattr(imu, '_timestamp', 0.0)) or None,
        }

    def _accel_in_vehicle_frame(self, raw, rpy):
        """SCALED_IMU2 accel, rotated into the frame its own gyro and ATTITUDE use.

        Up to firmware rev 24 the board adds two vectors that are in different
        frames: gravity in the sensor's axes and the linear acceleration already
        in the vehicle's. From rev 25 the sum is in the vehicle's frame
        (`mav_stream.cpp:sendScaledImu`).

        At rest only gravity shows: measured 2026-09-15 at roll +1.57, pitch
        -15.10 deg, the accel read (-0.41, -2.56, +9.38) where the vehicle's
        frame says (-2.54, -0.26, -9.47). Turning the whole sum by
        (x, y, z) -> (y, x, -z) fixes the gravity and turns the motion the
        wrong way: on seven water runs the vertical acceleration came out
        inverted against the barometer (measured-bars 141). So the gravity is
        taken from the attitude of the same instant, and what is left over is
        the motion, which needs no turning.

        Which of the two a board does is proven at runtime, not read off its
        revision. Both hypotheses are scored against the
        gravity direction the board's own attitude predicts, and the frame is
        latched only after `_ACCEL_FRAME_VOTES` consecutive samples agree
        unambiguously. The two differ by the sign of z, so they are separable
        at any tilt. Until latched this returns None and the filter coasts on
        attitude, depth and flow -- absence, not a guess.
        """
        # Voting never stops. The manager builds one SrotFC per process, so a
        # board reflashed mid-session would otherwise keep a stale latch.
        frame = getattr(self, '_accel_frame', None)
        proven = self._vote_accel_frame(raw, rpy)
        if proven is not None and proven != frame:
            log = getattr(self, '_log', None)
            if log is not None:
                try:
                    # Two call sites: rclpy refuses one line that changes severity.
                    tail = (f'{proven!r} ({self._ACCEL_FRAME_VOTES} consecutive samples '
                            f'against the attitude-predicted gravity)')
                    if frame is None:
                        log.info(f'[SROT ] SCALED_IMU2 accel frame proven: {tail}')
                    else:
                        log.warning(f'[SROT ] SCALED_IMU2 accel frame CHANGED from '
                                    f'{frame!r} to: {tail}')
                except Exception:   # noqa: BLE001 -- logging must not break telemetry
                    pass
            self._accel_frame = frame = proven
        if frame is None:
            return None
        if frame == 'sensor':
            if rpy is None or any(math.isnan(c) for c in rpy):
                return None
            f = self._rest_force(rpy)
            return (f[0] + raw[0] - f[1], f[1] + raw[1] - f[0], f[2] + raw[2] + f[2])
        return raw

    @staticmethod
    def _rest_force(rpy):
        """Specific force at rest, FRD, for aerospace Z-Y-X Euler angles."""
        r, p, _ = rpy
        g = 9.80665
        return (g * math.sin(p), -g * math.sin(r) * math.cos(p),
                -g * math.cos(r) * math.cos(p))

    def _note_gyro(self, gyro, rpy=None, now=None):
        """Whether the gyro has been seen to move, and what the attitude did
        while it read three exact zeros.

        At rest it reads exactly 0: the firmware packs whole mrad/s, so noise
        under 1 mrad/s rounds away (Kutum bench, 2026-11-23, and it read the
        owner's turn). Exact zero is therefore no evidence; a turn the attitude
        made while the gyro read zero is (bead arati-5yn).
        """
        now = time.monotonic() if now is None else now
        if any(v != 0.0 for v in gyro):
            self._gyro_moved = now
            self._gyro_zero_rpy = None
            self._gyro_turned = 0.0
        elif rpy is not None:
            ref = getattr(self, '_gyro_zero_rpy', None)
            if ref is None:
                self._gyro_zero_rpy = ref = rpy
            d = max(abs(math.atan2(math.sin(a - b), math.cos(a - b))) for a, b in zip(rpy, ref))
            self._gyro_turned = max(getattr(self, '_gyro_turned', 0.0), math.degrees(d))
        self._gyro_last = now

    def gyro_state(self, now=None):
        """{'moved_s': seconds since it last read motion (None: never),
        'turned_deg': attitude change during the current zero run} or None."""
        if getattr(self, '_gyro_last', None) is None:
            return None
        now = time.monotonic() if now is None else now
        moved = getattr(self, '_gyro_moved', None)
        return {'moved_s': None if moved is None else now - moved,
                'turned_deg': getattr(self, '_gyro_turned', 0.0)}

    def accel_frame_state(self):
        """The accel-frame vote for the health board, or None before any
        sample at rest: {'frame', 'e_sensor_deg', 'e_vehicle_deg', 'agree_deg'}."""
        err = getattr(self, '_accel_frame_err', None)
        frame = getattr(self, '_accel_frame', None)
        if err is None and frame is None:
            return None
        e_s, e_v = err if err is not None else (float('nan'), float('nan'))
        return {'frame': frame, 'e_sensor_deg': e_s, 'e_vehicle_deg': e_v,
                'agree_deg': self._ACCEL_FRAME_AGREE_DEG}

    _ACCEL_FRAME_VOTES = 25          # 0.5 s at the board's 50 Hz
    _ACCEL_FRAME_AGREE_DEG = 10.0    # level-trim offsets measured at ~1 deg
    _ACCEL_FRAME_REJECT_DEG = 60.0

    def _vote_accel_frame(self, raw, rpy):
        if rpy is None or any(math.isnan(c) for c in rpy):
            return None
        mag = math.sqrt(sum(c * c for c in raw))
        # Only a hull near rest says where gravity is; a hard manoeuvre does not.
        if not (0.8 * 9.80665 < mag < 1.2 * 9.80665):
            self._accel_votes = (None, 0)
            return None
        g = 9.80665
        exp = self._rest_force(rpy)

        def ang(v):
            c = sum(a * b for a, b in zip(v, exp)) / (mag * g)
            return math.degrees(math.acos(max(-1.0, min(1.0, c))))

        e_sensor = ang((raw[1], raw[0], -raw[2]))
        e_vehicle = ang(raw)
        # Kept for the health board: an unproven frame silences /arati/imu,
        # and the operator must see why (arati-a9h).
        self._accel_frame_err = (e_sensor, e_vehicle)
        if e_sensor < self._ACCEL_FRAME_AGREE_DEG and e_vehicle > self._ACCEL_FRAME_REJECT_DEG:
            vote = 'sensor'
        elif e_vehicle < self._ACCEL_FRAME_AGREE_DEG and e_sensor > self._ACCEL_FRAME_REJECT_DEG:
            vote = 'vehicle'
        else:
            self._accel_votes = (None, 0)
            return None
        last, n = getattr(self, '_accel_votes', (None, 0))
        n = n + 1 if vote == last else 1
        self._accel_votes = (vote, n)
        return vote if n >= self._ACCEL_FRAME_VOTES else None
