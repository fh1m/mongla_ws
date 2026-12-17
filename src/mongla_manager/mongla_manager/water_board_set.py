"""The board parameters Mongla flew its own missions on, in water (measured-bars §124).

Tuned in the pool on 2026-12-15 against the board's PID trace, then flown by the
six mission runs that held 0.2 m in AUTO, four of them untethered. Read back off
the board in the lab on 2026-12-16 and identical to the end-of-day snapshot.

The board keeps these in its own flash, so nothing on the host sends them. What
can lose them is a reflash that resets parameters, a swapped board, or a hand edit
in Bondor. bringup_check compares the live board against this set and names each
difference with the command that puts it back. A deliberate change made in water
belongs here too, with its measurement in the ledger.

DEPTH_FLTE and DEPTH_SLEW exist only in firmware carrying srot #191; a board that
does not answer for them is running a build without it.
"""

from __future__ import annotations

WATER_SET = {
    # Depth loop: P/I/D tuned at 0.2 m; the filter and slew remove the 4 cm
    # single-sample barometer steps that made the hold jerk.
    'DEPTH_P': 1.2,
    'DEPTH_I': 0.3,
    'DEPTH_D': 0.2,
    'DEPTH_FLTE': 2.0,
    'DEPTH_SLEW': 2.0,
    'MOVE_DEPTH_RATE': 0.1,
    # 0.15 made the vertical pair bang-bang between off and a 15 % floor.
    'MOT_SPIN_MIN': 0.03,
    # Attitude rate loops and the acceleration limits that shape setpoints.
    'ATC_RAT_RLL_P': 0.035,
    'ATC_RAT_RLL_D': 0.0006,
    'ATC_RAT_PIT_P': 0.045,
    'ATC_RAT_PIT_D': 0.0015,
    'ATC_ACC_R_MAX': 70.0,
    'ATC_ACC_P_MAX': 70.0,
    'ATC_ACC_Y_MAX': 90.0,
    'MOVE_ACCEL': 1.25,
    # Turns: ANG_YAW_P 3.5 was tried and refused (9 deg overshoot); 6 flew.
    'ATC_ANG_YAW_P': 6.0,
    'ATC_RAT_YAW_I': 0.05,
    'ATC_RAT_YAW_IMAX': 0.222,
    'MOVE_YAW_RATE': 45.0,
}

#: Settings new since that water, on the board for the next water A/B, each with the
#: firmware pull request that added it and the value to compare against. These are
#: BUILT, NEVER FLOWN: they are kept apart from WATER_SET so a pass here never reads
#: as water evidence. A value that water confirms moves up into WATER_SET.
TRIAL_SET = {
    # srot #210: the depth cascade (0 = the single loop flown on 2026-12-15).
    'DEPTH_VEL_MAX': (0.10, 'srot #210'),
    'MOVE_DEPTH_ACC': (0.10, 'srot #210'),
    'DEPTH_SEAT_M': (0.10, 'srot #210'),
    # srot #211: board turns hold the yaw rate integrator.
    'TURN_HOLD_I': (1.0, 'srot #211'),
    # srot #200: the yaw feedforward fitted from the 12-15 turns; the board keeps its
    # own stored value, which read 0 after a reflash.
    'ATC_RAT_YAW_FF': (0.08, 'srot #200'),
}

#: Relative tolerance. The board stores float32, so 0.035 reads back 0.0350000001.
_REL_TOL = 1e-4


def trial_set_state(read: dict[str, float | None]) -> tuple[list[str], list[str], list[str]]:
    """(missing, off, on) for TRIAL_SET. `off` names a setting at another value."""
    missing, off, on = [], [], []
    for name, (want, pr) in TRIAL_SET.items():
        got = read.get(name)
        if got is None:
            missing.append(f'{name} ({pr})')
        elif abs(got - want) > _REL_TOL * max(abs(want), 1e-9):
            off.append(f'{name} {got:g} (trial {want:g})')
        else:
            on.append(name)
    return missing, off, on


def water_set_differences(read: dict[str, float | None]) -> tuple[list[str], list[str]]:
    """(missing, differing) against WATER_SET. `read` maps name -> value or None."""
    missing, differing = [], []
    for name, want in WATER_SET.items():
        got = read.get(name)
        if got is None:
            missing.append(name)
        elif abs(got - want) > _REL_TOL * max(abs(want), 1e-9):
            differing.append(f'{name} {got:g} (water {want:g})')
    return missing, differing
