"""How well the hull is holding, scored from the board's CTRL_TRACE against the water bars.

One copy, two readers: `tools/pool/srot_replay.py --review` scores a recorded tlog
after the run, and the manager scores the live trace once a second
(`/mongla/hold_score`, Batighor's Hold instrument), so the crew reads the same
numbers at the pool that the review prints that night. On 2026-12-18 two changes
(`TRIM_EN`, the yaw feed-forward) were judged by eye and scored only afterwards with
one-off scripts (measured-bars §129); this is that scoring, live.

The trace runs only while the board's `CTRL_TRACE` is 1 (firmware
include/control_trace.h, schema 2, 20 Hz). Without it there is no score, never zero.
"""
from __future__ import annotations

import math
import statistics as st
from collections import deque

import numpy as np

from mongla_control.actuation_model import DSHOT_SPAN, dshot_signed, inverse_thrust_expo
from mongla_control.fc import srot_protocol as sp

# The bars, each from a measurement. Tighten one only on a measurement; never loosen
# one to make a run pass.
BARS = {
    # Depth sd about the hold's own mean. 2026-12-15 legs and turns: 0.8 to 1.3 cm.
    'depth_sd_m': 0.013,
    # Roll and pitch rms about level. First water hands-off: 2.3 deg (§122).
    'tilt_rms_deg': 2.3,
    # Output chatter: sd of the 50 ms step of each thruster's THRUST, as a fraction of
    # full. Duty is converted back through the thrust curve (MOT_THST_EXPO): near zero
    # thrust the curve makes duty move faster than thrust, so a bar on duty failed a
    # hull that was not jerking. 2026-12-15 video holds: 0.021 to 0.024 (measured-bars
    # §125); the depth estimator's 2.6x cut in D noise predicts about half.
    'thrust_step_sd': 0.012,
    # Board-clock holes in the trace while armed. 2026-12-15: none armed, seven disarmed.
    'armed_holes': 0,
    # Hottest ESC during the hold, deg C: the board warns at FS_ESC_TEMP - 10 (srot #198,
    # 100 - 10). 2026-12-15: the port roll ESC reached 83 in ten armed minutes.
    'esc_temp_c': 90.0,
    # Share of the heave output's variance between 1 and 3 Hz: the depth loop buzzing
    # through the four off-centre thrusters, which is what shook roll and pitch on
    # 2026-12-18. 0.59 at DEPTH_VEL_P 2.0, 0.06 with the flown set (measured-bars §129).
    'heave_buzz_1_3hz': 0.20,
    # Sign changes of a thruster's thrust per second, the worst output; passing through
    # stopped counts. 3 to 4 a second before MOT_REV_HYST and the softer loop, 0 after (§129).
    'reversals_per_s': 0.5,
}
# What the live score reports: the bars a trace alone can decide.
LIVE = ('depth_sd_m', 'tilt_rms_deg', 'thrust_step_sd', 'heave_buzz_1_3hz', 'reversals_per_s')
BUZZ_BAND_HZ = (1.0, 3.0)
TRACE_HOLE_S = 0.3   # the trace runs at 20 Hz; 6 missing samples is a hole, not jitter
# The live window: long enough for the 1 to 3 Hz band and a few slow cycles of the
# depth loop, short enough that a gain changed between dives shows within a hold.
WINDOW_S = 20.0
MIN_SPAN_S = 10.0


def dshot_fraction(code):
    """DShot code to signed fraction of full (forward band positive); 0 is stopped."""
    try:
        return dshot_signed(code) / DSHOT_SPAN
    except ValueError:      # ESC command codes 1..47 carry no throttle
        return 0.0


def thrust_fraction(code):
    """DShot code to signed fraction of full THRUST, through the mixer's thrust curve."""
    duty = dshot_fraction(code)
    return math.copysign(inverse_thrust_expo(abs(duty)), duty)


def band_share(stamps, xs, lo, hi):
    """Share of the variance of xs in [lo, hi] Hz, by FFT, resampled to a uniform grid.

    The trace is 20 Hz on the board's clock with the odd late sample; resampling onto
    the median step keeps the spectrum honest across a hole. NaN for under 2 s or a
    constant signal, so a short or empty hold fails its bar rather than passing it.
    """
    t = np.asarray(stamps, float)
    x = np.asarray(xs, float)
    ok = np.isfinite(t) & np.isfinite(x)
    t, x = t[ok], x[ok]
    if len(t) < 3 or t[-1] - t[0] < 2.0:
        return math.nan
    dt = float(np.median(np.diff(t)))
    if not dt > 0:
        return math.nan
    grid = np.arange(t[0], t[-1], dt)
    y = np.interp(grid, t, x)
    y = y - y.mean()
    power = np.abs(np.fft.rfft(y)) ** 2
    freq = np.fft.rfftfreq(len(y), dt)
    total = power[1:].sum()
    if not total > 0:
        return math.nan
    return float(power[(freq >= lo) & (freq <= hi)].sum() / total)


def reversals_per_s(stamps, fractions, eps=1e-3):
    """Sign changes of one thruster's thrust per second, ignoring the stopped samples."""
    signs = [math.copysign(1, f) for f in fractions if abs(f) > eps]
    flips = sum(1 for a, b in zip(signs, signs[1:]) if a != b)
    dur = stamps[-1] - stamps[0] if len(stamps) > 1 else 0.0
    return flips / dur if dur > 0 else math.nan


def score(samples):
    """The LIVE measures over CTRL_TRACE samples, each (board_s, data); None if too few.

    Returns {measure: value} plus 'per_output' {output number: (step sd, reversals/s)}
    and 'span_s'. A measure that cannot be computed is NaN, which fails its bar.
    """
    F = sp.CTRL_TRACE_FIELDS
    rows = [(t, d) for t, d in samples if math.isfinite(d[F['depth'][0]])]
    if len(rows) < 40 or rows[-1][0] - rows[0][0] < MIN_SPAN_S:
        return None
    board = [t for t, _ in rows]
    depth = [d[F['depth'][0]] for _, d in rows]
    att = [d[F['attitude'][0]:F['attitude'][0] + 2] for _, d in rows]
    mask = int(rows[-1][1][F['mask'][0]])
    lo, hi = F['demand']
    active = [k for k in range(hi - lo) if not mask or mask & (1 << k)]
    outs = [[thrust_fraction(int(d[lo + k])) for k in active] for _, d in rows]
    per = {}
    for j, k in enumerate(active):
        series = [o[j] for o in outs]
        per[k + 1] = (st.pstdev([y - x for x, y in zip(series, series[1:])]),
                      reversals_per_s(board, series))
    tilt = max(math.degrees(math.sqrt(st.fmean([r[i] ** 2 for r in att]))) for i in (0, 1))
    return {
        'depth_sd_m': st.pstdev(depth),
        'tilt_rms_deg': tilt,
        'thrust_step_sd': max((v[0] for v in per.values()), default=math.nan),
        'heave_buzz_1_3hz': band_share(board, [d[F['depth_output'][0]] for _, d in rows],
                                       *BUZZ_BAND_HZ),
        'reversals_per_s': max((v[1] for v in per.values()), default=math.nan),
        'per_output': per,
        'span_s': board[-1] - board[0],
        'depth_m': st.fmean(depth),
    }


class LiveHold:
    """The last WINDOW_S of trace, on the board's clock; cleared when it steps back."""

    def __init__(self, window_s: float = WINDOW_S):
        self.window_s = float(window_s)
        self._q = deque()

    def clear(self) -> None:
        self._q.clear()

    def add(self, board_s: float, data) -> None:
        if not math.isfinite(board_s):
            return
        if self._q and board_s <= self._q[-1][0]:
            if board_s < self._q[-1][0] - 1.0:
                self._q.clear()             # the board rebooted: a new clock
            else:
                return                      # a repeat or a late sample
        self._q.append((board_s, list(data)))
        while self._q and board_s - self._q[0][0] > self.window_s:
            self._q.popleft()

    def score(self):
        return score(list(self._q))
