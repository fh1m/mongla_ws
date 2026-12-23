"""Each subsystem's private dialect, translated once.

Every function here is a pure translation of something the vehicle ALREADY
knows into the one vocabulary in `health.py`. The value is not the plumbing --
it is that each translation writes down, in one place, what that subsystem's
numbers actually mean, including the several that read backwards.

The recurring shape, and it is the reason this file exists: **the absence of
bad news is not good news.** Every reporter below distinguishes "reporting, and
fine" from "not reporting", because the vehicle has been bitten by the second
being read as the first at least four times.
"""
from __future__ import annotations

import math
from typing import Optional

from arati_control.fc.srot_protocol import NAME_BARO_HEALTH

from .health import Health, degraded, failed, ok, unknown

# One copy. The autonomy bar for the pilot gain lives in the wire-constant
# module beside the firmware's own literals, and is imported rather than
# retyped -- `srot_protocol.GAIN_FOR_AUTONOMY`.
try:
    from arati_control.fc.srot_protocol import GAIN_FOR_AUTONOMY as _GFA
except Exception:                                                # noqa: BLE001
    _GFA = 1.0
GAIN_FULL_AUTHORITY = float(_GFA)

# BARO_HEALTH is a FAULT CODE, not a score (bar30.h:33). 0 is the good one, and
# 3 -- the largest -- means the barometer never initialised. Read as a score it
# looks like "mostly healthy", which is how it was read once.
_BARO = {0: (ok, 'healthy'),
         1: (degraded, 'jitter'),
         2: (degraded, 'read failures'),
         3: (failed, 'NOT INITIALISED -- depth hold is unavailable')}

# YAW_REF: ONLY 2 means ATTITUDE.yaw is absolute. Every other value is a
# refusal with a different cause, and on any of them an absolute turn is a
# turn to an unknown heading.
_YAW_REF = {0: (degraded, 'no reference yet'),
            1: (degraded, 'converging'),
            2: (ok, 'LOCKED -- heading is absolute'),
            3: (degraded, 'refused: sensor'),
            4: (degraded, 'refused: field strength'),
            5: (degraded, 'refused: noise')}


def board_link(fc) -> Health:
    """The srot serial link. Arrival time is the RIGHT clock here.

    Measured: the board emits ATTITUDE at exactly 100.000 ms (sd 0.000) and the
    host sees sd 4.741 ms, so all the jitter is ours. For LIVENESS that does
    not matter -- the question is whether anything arrived, not when it was
    measured -- and a board-side stamp would be actively worse, because
    `time_boot_ms` resets on reboot, which is exactly when liveness matters.
    """
    try:
        alive = bool(fc.link_alive())
    except Exception as exc:                     # noqa: BLE001
        return unknown('board_link', f'{type(exc).__name__}: {exc}')
    return ok('board_link', 'heartbeat fresh') if alive else \
        failed('board_link', 'no heartbeat within the stale window')


def mavlink_reader(is_alive, fault_count, last_fault) -> Health:
    """Is the HOST's MAVLink reader thread still running? (B40)

    This exists to stop one specific misdiagnosis. `reader_loop` is a bare
    `threading.Thread` target and the only thing draining the link. If it dies,
    `master.messages` stops updating, every reading ages out, and `board_link`
    above reports "no heartbeat within the stale window" -- i.e. a host-side
    software fault is indistinguishable from a dead cable. At the pool, with the
    hull in the water, that sends someone to re-seat a USB-C connector while the
    real cause sits in this process.

    So this is deliberately reported SEPARATELY from `board_link`, and its
    message says which side is at fault. A dead reader is FAILED; faults it
    survived are DEGRADED, because the telemetry they interrupted was real.
    """
    try:
        alive = bool(is_alive())
        faults = int(fault_count())
    except Exception as exc:                     # noqa: BLE001
        return unknown('mavlink_reader', f'{type(exc).__name__}: {exc}')
    if not alive:
        return failed('mavlink_reader',
                      'READER THREAD IS DEAD -- this is a HOST fault, not the '
                      'link. Do not go looking at the cable; restart the manager')
    if faults:
        return degraded('mavlink_reader',
                        f'{faults} fault(s) survived; last: {last_fault()}')
    return ok('mavlink_reader', 'draining the link')


def barometer(named_value, sys_healthy=None) -> Health:
    """`named_value` is a callable name -> float|None (None = not reporting);
    `sys_healthy` is SYS_STATUS's absolute-pressure bit (`SrotFC._baro_healthy`),
    True / False / None, graded as `bringup_check` grades it when the board's own
    BARO_HEALTH code is absent, so the row and the gate never disagree."""
    v = named_value(NAME_BARO_HEALTH)
    if v is None:
        if sys_healthy is False:
            return failed('barometer', (
                'Bar30 unhealthy (SYS_STATUS): PROM CRC failed, the sample is stale or the '
                'sensor is unplugged. The board refuses DEPTH_HOLD/AUTO, so every move verb is '
                'DENIED; check its wiring and power-cycle (the PROM is read at boot)'))
        if sys_healthy is True:
            return ok('barometer', 'healthy (SYS_STATUS): AUTO and DEPTH_HOLD available')
        return unknown('barometer', 'BARO_HEALTH absent and no SYS_STATUS yet')
    fn, why = _BARO.get(int(v), (failed, f'unknown code {int(v)}'))
    return fn('barometer', why)


def heading_reference(named_value) -> Health:
    v = named_value('YAW_REF')
    if v is None:
        return unknown('heading_ref', 'YAW_REF absent')
    fn, why = _YAW_REF.get(int(v), (degraded, f'unknown code {int(v)}'))
    return fn('heading_ref', why)


def imu_frame(state) -> Health:
    """Whether the board's accel frame is proven (`SrotFC.accel_frame_state`).

    Unproven, the manager publishes no `/arati/imu` at all -- correctly, since
    gravity in the wrong axes runs the filter away -- and the filter can say
    only that no IMU sample came. This line says why: both hypotheses' angle
    to the gravity the board's attitude predicts, against the bar.
    """
    if not state:
        return unknown('imu_frame', 'no accel sample at rest yet')
    if state.get('frame'):
        return ok('imu_frame', f"accel frame proven: {state['frame']}")
    return degraded('imu_frame', (
        f"accel frame not proven, so /arati/imu is withheld: sensor "
        f"{state['e_sensor_deg']:.1f} deg, vehicle {state['e_vehicle_deg']:.1f} deg "
        f"from the attitude's gravity (one must be under {state['agree_deg']:.0f}). "
        f"Board mounting or ATTITUDE roll sign unverified (bead arati-a9h)"))


GYRO_TURN_DEG = 3.0  # an attitude change this size with the gyro reading zero


def gyro(state) -> Health:
    """Whether the board's gyro sees turns (`SrotFC.gyro_state`).

    At rest it reads exactly 0 (whole mrad/s on the wire), so zero alone says
    nothing. Dead is the attitude turning while it reads zero; unproven is a
    gyro never yet seen to move. Flow's de-rotation and the filter's
    prediction both depend on it.
    """
    if not state:
        return unknown('gyro', 'no SCALED_IMU2 sample yet')
    if state['turned_deg'] >= GYRO_TURN_DEG:
        return degraded('gyro', (
            f"the attitude turned {state['turned_deg']:.0f} deg while the gyro read exactly 0: "
            f"no turn reaches flow's de-rotation or the filter (bead arati-5yn)"))
    if state['moved_s'] is None:
        return unknown('gyro', 'not yet seen to move: it reads 0 at rest (whole mrad/s on '
                               'the wire); turn the board to prove it')
    return ok('gyro', f"sees turns: last moved {state['moved_s']:.0f} s ago")


def leak_sensor(leak_enabled: Optional[bool], leaking: Optional[bool]) -> Health:
    """`LEAK_EN = 0` reads DRY, and that is the trap.

    With the failsafe disabled the sensor still answers "no leak", so the
    vehicle looks safe precisely when nothing is watching. Measured on this
    board: LEAK_EN = 0. Neither the leak failsafe nor the pre-arm refusal is
    armed, so a leak would neither block arming nor surface the hull.
    """
    if leak_enabled is None:
        return unknown('leak', 'LEAK_EN absent')
    if not leak_enabled:
        return failed('leak', 'LEAK_EN=0 -- NOTHING IS WATCHING (reads dry '
                              'either way; not a safe state)')
    if leaking is None:
        return unknown('leak', 'enabled but no reading')
    return failed('leak', 'LEAK DETECTED') if leaking else \
        ok('leak', 'enabled and dry')


def pilot_gain(gain: Optional[float]) -> Health:
    """The gain the board puts on OUR sticks (`SrotFC.companion_gain`).

    1.0 from firmware revision 24, where the live gain scales a human pilot only.
    Below it the live gain scales every MANUAL_CONTROL. The board boots at 0.5 and the parameter cannot change it. The firmware
    keeps the live gain in `s_gain_live`, which adopts `JS_GAIN_DEFAULT` "on
    first use" -- and the telemetry loop reads `pilotGain()` from boot, so the
    latch has always happened before a companion finishes connecting. Measured
    on this board: after our startup writes JS_GAIN_DEFAULT = 1.0, every GAIN
    sample across a 44 s capture read 0.500. The firmware's own source records
    what that cost: "They lost a whole pool session to exactly this ... leaving
    MANUAL_CONTROL at half authority with nothing to indicate it."

    That is the shape this file exists for. At 0.5 the vehicle arms, moves,
    reports healthy and obeys -- at half the authority the host computed. Every
    vision correction is halved, and sluggish water looks identical.

    Degraded, not failed, and deliberately. `vision_align` still converges at
    half gain, just slower, and health is a REPORT rather than a veto (see
    `health.py`). The in-session fix is the joystick button edge, not a
    parameter write: verified live, 0.5 -> 1.0 in five presses.
    """
    if gain is None:
        return unknown('pilot_gain', 'GAIN absent')
    if gain >= GAIN_FULL_AUTHORITY - 0.01:
        return ok('pilot_gain', f'{gain:.2f} -- full authority')
    return degraded(
        'pilot_gain',
        f'{gain:.2f} -- every MANUAL_CONTROL demand is scaled to {gain:.0%}. '
        f'The board boots at 0.5 and JS_GAIN_DEFAULT cannot reach the live '
        f'value; raise it on the joystick button edge.')


def sensor_offsets(offsets) -> Health:
    """Are the sensors' positions relative to the IMU known? (issues #19, #27)

    Degraded, not failed. An unmeasured offset leaves its correction OFF,
    which is exactly the behaviour before the correction existed -- the vehicle
    flies as it always has, and this line says what that costs. Refusing flow
    until a tape is run would disable the only velocity sensor before first
    water and put the filter in B-56's unobserved regime.

    `offsets` is `arati_localization.frames.Offsets`, or None if the frames
    file could not be read -- which is UNKNOWN, not OK.
    """
    if offsets is None:
        return unknown('sensor_offsets', 'frames.yaml unreadable')
    missing = offsets.unmeasured()
    if not missing:
        return ok('sensor_offsets', 'downward, forward and baro offsets measured')
    cost = []
    if 'downward_cam' in missing:
        cost.append('flow fused without omega x r (a turn in place reads as '
                    'sideways motion)')
    if 'downward_cam' in missing or 'baro' in missing:
        cost.append('flow height taken at the baro, not the lens (scale error '
                    '= offset / height)')
    if 'forward_cam' in missing:
        cost.append('a position fix from a prop places the hull only to 0.35 m')
    return degraded('sensor_offsets',
                    f'NOT MEASURED: {", ".join(missing)} -- ' + '; '.join(cost)
                    + '. Tape them into arati_localization/frames.yaml')


def allocator(sat) -> Health:
    """Grade the thrust allocator's per-group scale-down (srot-control-board#20).

    `sat` is `fc.allocator_saturation()` -- `(horizontal, vertical)`, each the
    DELIVERED fraction of that group's demand, or None when unseen.

    Why this is worth a line. `mixer::mix()` scales a group down uniformly
    when the mix exceeds unity, and then discards the factor. Downstream, a
    vehicle that is not turning looks the same whether the water is pushing
    back or the allocator quietly binned a third of the yaw command. Worse, the
    board's PIDs cannot see it either -- their anti-windup keys on each PID's
    own clamp, so an axis inside its clamp but scaled to 0.667 keeps
    integrating against a limit it cannot observe.

    Absent is unknown, not OK. A board flashed before srot-control-board#127 never sends these names,
    and reporting OK would assert the one thing we cannot see. Same rule as the
    thruster reporter: a silent allocator and a saturating one are
    indistinguishable, so say so.

    DEGRADED, never FAILED. Saturation is a legitimate state -- a hard
    manoeuvre is allowed to ask for more than the hull has. It is worth
    surfacing, not worth refusing to fly over.
    """
    h, v = (sat if sat is not None else (None, None))
    # A non-finite reading is an unseen one, not a clean one: NaN failed the
    # `< 0.98` test and graded OK (issue #411).
    h, v = (None if x is None or not math.isfinite(float(x)) else x for x in (h, v))
    if h is None and v is None:
        return unknown('allocator', 'MIX_SAT_* absent (a board before srot-control-board#127 does not send them)')
    parts, worst = [], 1.0
    for name, val in (('horiz', h), ('vert', v)):
        if val is None:
            parts.append(f'{name} ?')
            continue
        parts.append(f'{name} {val:.2f}')
        worst = min(worst, float(val))
    detail = ', '.join(parts)
    # A saturating group is a POSITIVE finding and outranks an unseen one --
    # what we did observe is true regardless of what we did not.
    if worst < 0.98:
        return degraded('allocator',
                        f'SATURATED -- {(1.0 - worst) * 100:.0f} % of a group\'s '
                        f'demand discarded ({detail}). The axis is not achieving '
                        f'its command.')
    # One group reading clean does not clear the other. Reporting OK here
    # would assert that the vertical stack is delivering when we never heard
    # from it -- the same false-OK the thruster reporter exists to avoid.
    if h is None or v is None:
        return unknown('allocator', f'only half the allocator is visible ({detail})')
    return ok('allocator', f'no saturation ({detail})')


def battery_compensation(scale) -> Health:
    """Is the same demand the same thrust on this pack? (BAT_COMP)

    `scale` is `fc.battery_compensation()`: the pack fraction the board divides
    each thruster's duty by, 0 when compensation is off, None when unseen.

    Off is DEGRADED, not FAILED: the vehicle flies, but every open-loop leg
    (`drive`, a timed move) and every tuned gain then depends on the charge.
    Absent is unknown: a board before srot-control-board#143 does not send it,
    and whether it compensates cannot be read from here.
    """
    if scale is None or not math.isfinite(float(scale)):
        return unknown('battery_compensation',
                       'BAT_COMP absent (a board before srot-control-board#143 does not send it)')
    scale = float(scale)
    if scale <= 0.0:
        return degraded('battery_compensation',
                        'OFF -- MOT_BAT_V_MAX is 0 or no thruster-pack voltage has '
                        'reached the board. The same demand gives less thrust as the '
                        'pack drains.')
    return ok('battery_compensation',
              f'on, pack at {scale * 100:.0f} % of full; thrust per demand does not '
              f'depend on the charge')


def thrusters(health) -> Health:
    """Grade the DRIVER's own presence verdict. Never a message count.

    The obvious gate is a false OK. The board streams `ESC_STATUS` for all
    eight slots whether or not an ESC is attached -- measured, 958 CRC-valid
    frames across two recorded sessions with NOTHING plugged in, every rpm
    exactly 0. So "frames are arriving" and "len(rpm) == 8" are both TRUE on a
    vehicle with no thrusters, and gating on them would report OK to the
    pre-fire gate this reporter exists to feed. A count of messages measures
    the LINK; it says nothing about what is on the end of it.

    `health` is `fc.thruster_health()` -- `(ok, reason)`, built on the board's
    first-arm presence announcement -- or None when the backend has no such
    method. `ok is None` is UNKNOWN and must stay UNKNOWN: on this hull today
    that is the CORRECT answer, not a defect to engineer away.
    """
    if health is None:
        return unknown('thrusters', 'backend reports no thruster health')
    ok_flag, reason = health
    if ok_flag is None:
        return unknown('thrusters', reason)
    if ok_flag is False:
        return failed('thrusters', reason)
    return ok('thrusters', reason)


def thruster_power(kill, source=None, inhibit=None) -> Health:
    """The 2nd-board rotary kill switch. Three states, because the wire has three.

    Unknown is not OK here, and it is not failed either. The switch lives on
    the second board and reaches this one over ESP-NOW; the firmware reports
    kill=false on link loss on purpose (`espnow_link.cpp:49`, justified as
    "display-only" -- but it is not, it goes onto the wire as NAMED_VALUE_FLOAT
    "KILL"). So a missing second board is indistinguishable from a live one
    unless BATTERY_STATUS instance 1 is also present, which is what `srot_fc`
    uses to fold the third state back in.

    Reported UNKNOWN rather than FAILED because a bench vehicle with no second
    board is a legitimate configuration, not a fault -- but it is emphatically
    not OK, because nothing is watching the switch that can stop the hull dead.

    The board's own KILL_ST (srot #219) adds who says so: underwater the power board's
    ESP-NOW dies about 15 cm down, and from there the ESCs witness the power. That is
    OK with its reason, not unseen, because it is what the board flies on. `inhibit`
    is the board's output latch: set, the thrusters are off whatever the switch says.
    """
    if inhibit:
        why = ('thruster power CUT' if kill else 'thruster power state UNKNOWN' if kill is None
               else 'power back, latched until disarm')
        return failed('thruster_power', f'outputs INHIBITED by the board -- {why}')
    if kill is None:
        return unknown('thruster_power', 'no 2nd-board link -- kill state unseen')
    if kill:
        return failed('thruster_power', 'kill switch ENGAGED -- thruster power CUT')
    if source == 'ESC witness':
        return ok('thruster_power', 'thruster power live, witnessed by the ESCs '
                  '(power board out of reach)')
    return ok('thruster_power', 'thruster power live')


def detector(rate_hz: Optional[float], min_hz: float = 5.0) -> Health:
    if rate_hz is None:
        # The rate is read from a vision verb's subscription, so before the
        # first one runs it is unknown even while the detectors publish.
        return unknown('detector', 'no usable observation rate yet')
    if rate_hz <= 0.0:
        return failed('detector', 'no usable detection frames in the receive window')
    return ok('detector', f'{rate_hz:.1f} Hz') if rate_hz >= min_hz else \
        degraded('detector', f'{rate_hz:.1f} Hz (below {min_hz:.0f})')


def target_lock(authority: Optional[float], rung: str = '') -> Health:
    """The lock ladder's own decay, restated.

    DEGRADED rather than FAILED while a lower rung still holds: buying time on
    the follower or the anchor is the ladder working, not the ladder failing.
    Authority at zero IS the loss, and it is reported as one.
    """
    if authority is None:
        return unknown('target_lock', 'ladder not running')
    if authority <= 0.0:
        return failed('target_lock', f'authority 0 ({rung or "lost"})')
    if authority >= 1.0:
        return ok('target_lock', f'full authority ({rung or "detection"})')
    return degraded('target_lock',
                    f'authority {authority:.2f} on {rung or "a lower rung"}')


def target_pose(pose_msg, max_tilt_deg: float = 0.0) -> Health:
    """The 6-DoF pose, judged against the aim gate that would use it.

    No pose is not square. And the WORSE flip branch is what counts -- the
    point estimate alone is the lucky branch.
    """
    if pose_msg is None:
        return unknown('target_pose', 'no pose published')
    if not pose_msg.ok:
        return degraded('target_pose', pose_msg.reason or 'refused')
    worst = float(pose_msg.off_axis_deg) + max(float(pose_msg.yaw_spread_deg),
                                               float(pose_msg.pitch_spread_deg))
    if max_tilt_deg > 0.0 and worst > max_tilt_deg:
        return degraded('target_pose',
                        f'{worst:.1f} deg worst-case > {max_tilt_deg:.0f} gate')
    return ok('target_pose', f'{worst:.1f} deg worst-case, '
                             f'range {pose_msg.range_m:.2f} m')
