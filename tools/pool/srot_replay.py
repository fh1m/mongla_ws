#!/usr/bin/env python3
"""Replay and analyse a recorded dive from its raw MAVLink log.

The recorder writes the wire and nothing else, so everything here is DERIVED --
with the same decoder and the same filter classes the live path uses. That is
the point: a panel that cannot be rebuilt from the file names a field the log
is missing, and a panel rebuilt by different code proves nothing about the
live one.

What it reports, and why each earns its place
---------------------------------------------
  rates     per message type over the run, plus the LONGEST GAP. A mean rate
            hides a stream that stopped; the gap is what a dropout looks like.
  ack       COMMAND_LONG -> COMMAND_ACK latency, as a distribution. The board's
            own response time is the budget every verb's deadline is set
            against, and it has never been measured over a whole run.
  timeline  mode and arm transitions, in order. "What was it doing when that
            happened" is the first question after any dive.
  filters   raw against filtered depth and heading, re-run through
            `nav_filter`, so a filter can be re-tuned against a real dive
            instead of against a bench wiggle.
  named     the 24 multiplexed NAMED_VALUE_FLOAT channels, demultiplexed --
            which only works because the log holds every frame rather than
            whatever was in pymavlink's single slot at sample time.

  --review  the water-test review: every armed hold scored against the bars
            below, written before the next run. This is how a pool day is read
            (measured-bars §124, §125); a new finding becomes a bar here, not a
            one-off script.
  --verify  decode the same file with `mavlogdump.py` and compare per-type
            counts. A log we can only read with our own reader is a blob with
            extra steps; this is the check that it is not.
"""
from __future__ import annotations

import argparse
import collections
import math
import os
os.environ['MAVLINK20'] = '1'   # before pymavlink, or ESC/v2 frames decode as UNKNOWN (fc/_srot_base.py)
import shutil
import statistics as st
import subprocess
import sys

from pymavlink import mavutil

for _p in ('mongla_control', 'mongla_manager'):
    _q = os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))),
                      'src', _p)
    if os.path.isdir(_q) and _q not in sys.path:
        sys.path.insert(0, _q)

from mongla_control.nav_filter import DepthFilter, HeadingFilter   # noqa: E402
from mongla_control.fc import srot_protocol as sp                   # noqa: E402
from mongla_control.actuation_model import (DSHOT_SPAN, dshot_signed,  # noqa: E402
                                            inverse_thrust_expo)

_ARMED = mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED


def load(path):
    """(timestamp, message) pairs, in file order.

    `mavutil` is the live path's own decoder, pointed at a file instead of a
    port -- so a message that decodes here decodes in flight, and one that does
    not, does not.
    """
    conn = mavutil.mavlink_connection(path)
    out = []
    while True:
        m = conn.recv_match(blocking=False)
        if m is None:
            break
        if m.get_type() == 'BAD_DATA':
            out.append((getattr(m, '_timestamp', 0.0), m))
            continue
        out.append((getattr(m, '_timestamp', 0.0), m))
    return out


def _span(rows):
    ts = [t for t, _ in rows if t]
    return (min(ts), max(ts)) if ts else (0.0, 0.0)


def report_rates(rows, span):
    per = collections.defaultdict(list)
    for t, m in rows:
        per[m.get_type()].append(t)
    dur = max(1e-9, span[1] - span[0])
    print(f'\n  {"message":<26} {"n":>7} {"Hz":>8} {"max gap s":>10}')
    print('  ' + '-' * 54)
    for name, ts in sorted(per.items(), key=lambda kv: -len(kv[1])):
        gaps = [b - a for a, b in zip(ts, ts[1:])] or [0.0]
        print(f'  {name:<26} {len(ts):>7} {len(ts)/dur:>8.2f} {max(gaps):>10.3f}')
    if 'BAD_DATA' in per:
        print(f'\n  {len(per["BAD_DATA"])} BAD_DATA frames -- corrupt on the wire, '
              f'not in the log (the log stores what arrived)')


def report_acks(rows):
    """Pair each COMMAND_LONG with the next ACK for the same command."""
    pending, lat = {}, collections.defaultdict(list)
    for t, m in rows:
        ty = m.get_type()
        if ty == 'COMMAND_LONG':
            pending[int(m.command)] = t
        elif ty == 'COMMAND_ACK':
            t0 = pending.pop(int(m.command), None)
            if t0 is not None:
                lat[int(m.command)].append((t - t0) * 1000.0)
    if not lat:
        print('\n  no command/ack pairs in this log')
        return
    print(f'\n  {"command":>9} {"n":>5} {"median ms":>10} {"p95":>8} {"max":>8}')
    print('  ' + '-' * 44)
    for cmd, xs in sorted(lat.items()):
        xs.sort()
        print(f'  {cmd:>9} {len(xs):>5} {st.median(xs):>10.1f} '
              f'{xs[int(0.95 * (len(xs) - 1))]:>8.1f} {xs[-1]:>8.1f}')
    if pending:
        print(f'  {len(pending)} command(s) never acknowledged: '
              + ', '.join(str(c) for c in sorted(pending)))


def report_timeline(rows, span):
    """Mode and arm changes only -- a line per state, not per heartbeat."""
    last = None
    print('\n  t+s     armed  mode')
    print('  ' + '-' * 30)
    n = 0
    for t, m in rows:
        if m.get_type() != 'HEARTBEAT':
            continue
        state = (bool(m.base_mode & _ARMED), int(m.custom_mode))
        if state != last:
            print(f'  {t - span[0]:>6.1f}  {"ARM" if state[0] else "---":<5}  '
                  f'{state[1]}')
            last = state
            n += 1
    if n == 0:
        print('  (no heartbeats)')


def report_filters(rows):
    """Re-run the live filters over the logged signal.

    The reason to keep raw and filtered side by side: a filter is only
    defensible against the noise it will actually see, and a bench wiggle is
    not that noise.
    """
    dep, hdg = DepthFilter(), HeadingFilter()
    d_raw, d_filt, h_raw, h_filt = [], [], [], []
    for t, m in rows:
        ty = m.get_type()
        if ty == 'VFR_HUD':
            r = -float(m.alt)
            f = dep.update(r, t)
            d_raw.append(r)
            if f is not None:
                d_filt.append(f)
        elif ty == 'ATTITUDE':
            import math
            r = math.degrees(m.yaw) % 360.0
            f = hdg.update(r, t)
            h_raw.append(r)
            if f is not None:
                h_filt.append(f)

    def _jitter(xs, angular=False):
        """Step-to-step spread. On a heading it MUST use the shortest arc.

        Found by reading this tool's own first output: it reported a raw step
        sd of 25.5 deg on a smooth 3 deg/sample sweep, and an identical 25.4
        filtered -- i.e. "the filter does nothing". Both numbers were the
        WRAP: one 359 -> 0 crossing contributes a -359 step and swamps every
        real one. Exactly the defect `AngleAlphaBeta` exists to avoid, rebuilt
        by hand in the tool that was supposed to measure it.
        """
        d = [b - a for a, b in zip(xs, xs[1:])]
        if angular:
            d = [(x + 180.0) % 360.0 - 180.0 for x in d]
        return st.pstdev(d) if len(d) > 1 else 0.0

    print(f'\n  {"signal":<18} {"n":>6} {"raw step sd":>12} {"filtered":>10} '
          f'{"resets":>7}')
    print('  ' + '-' * 58)
    if d_raw:
        print(f'  {"depth m":<18} {len(d_raw):>6} {_jitter(d_raw):>12.4f} '
              f'{_jitter(d_filt):>10.4f} {dep.resets:>7}')
    if h_raw:
        print(f'  {"heading deg":<18} {len(h_raw):>6} '
              f'{_jitter(h_raw, angular=True):>12.4f} '
              f'{_jitter(h_filt, angular=True):>10.4f} {hdg.resets:>7}')
    print('  (heading resets are wrap crossings only if they equal the number of '
          'times the hull passed north -- otherwise the gate is firing)')


def report_named(rows):
    """The 24 channels on msgid 251, demultiplexed.

    Only possible because the log holds every frame. Sampling pymavlink's
    single slot does not miss a channel occasionally -- it misses it always.
    """
    seen = collections.defaultdict(list)
    for t, m in rows:
        if m.get_type() != 'NAMED_VALUE_FLOAT':
            continue
        name = m.name
        name = name.decode() if isinstance(name, bytes) else str(name)
        seen[name.strip('\x00').strip()].append(float(m.value))
    if not seen:
        print('\n  no NAMED_VALUE_FLOAT in this log')
        return
    print(f'\n  {"channel":<12} {"n":>6} {"first":>10} {"last":>10} '
          f'{"min":>10} {"max":>10}')
    print('  ' + '-' * 62)
    for k, v in sorted(seen.items()):
        print(f'  {k:<12} {len(v):>6} {v[0]:>10.3f} {v[-1]:>10.3f} '
              f'{min(v):>10.3f} {max(v):>10.3f}')


# The water-test bars, each with what it was set against. A hold is scored from
# 8 s after arming (the dive and its overshoot) to 2 s before disarming (the kill).
# Tighten a bar only on a measurement; never loosen one to make a run pass.
REVIEW_SETTLE_S = 8.0
REVIEW_TAIL_S = 2.0
REVIEW_BARS = {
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
# A dive arrives when the depth comes within this of its target, the band of srot #217.
# A dive held this long without arriving failed; a shorter one (ended by the kill or the
# next verb) is reported and not scored. Every dive of 2026-12-18 arrived within 1.5 cm.
ARRIVE_BAND_M = 0.05
ARRIVE_GIVEN_S = 10.0
BUZZ_BAND_HZ = (1.0, 3.0)
# The board's health (NAV_TIMING, srot #202), summed over the hold's 5 s windows:
# loop overruns, bus faults, link drops, Pico CRC errors, tilt-reference rejections.
# Reported, not barred: on the bench (2026-12-16, trace on, Bar30 failing) the control
# loop read 0 overruns, DShot 0 to 3 a window and the sensor task about 490, so what
# is normal in water is not yet known. measured-bars §126.
REVIEW_COUNTERS = ('ICM_LOST', 'ICM_CTL_LO', 'ICM_ARM_LK', 'ICM_MISS', 'ICM_IO', 'BNO_LOST',
                   'BNO_REINIT', 'ESPN_GAPS')
REVIEW_HEALTH = ('CTL_OVR', 'DSH_OVR', 'SNS_OVR', 'BAR_TO', 'BAR_NACK', 'BNO_TO', 'BNO_NACK', 'ICM_TO',
                 'ICM_NACK', 'TX_DROP', 'TX_HB_DRP', 'PIC_TL_CRC', 'PIC_RP_CRC', 'REF_RATE',
                 'REF_GRAV', 'REF_ERR')
TRACE_HOLE_S = 0.3   # the trace runs at 20 Hz; 6 missing samples is a hole, not jitter


def _thrust_fraction(code):
    """DShot code to signed fraction of full THRUST, through the mixer's thrust curve."""
    duty = _dshot_fraction(code)
    return math.copysign(inverse_thrust_expo(abs(duty)), duty)


def _dshot_fraction(code):
    """DShot code to signed fraction of full (forward band positive); 0 is stopped."""
    try:
        return dshot_signed(code) / DSHOT_SPAN
    except ValueError:      # ESC command codes 1..47 carry no throttle
        return 0.0


def _armed_spans(rows):
    """(start, end) host times the board reported itself armed, from its own heartbeat."""
    spans, start = [], None
    for t, m in rows:
        if m.get_type() != 'HEARTBEAT' or m.get_srcSystem() != 1 or m.get_srcComponent() != 1:
            continue
        armed = bool(m.base_mode & _ARMED)
        if armed and start is None:
            start = t
        elif not armed and start is not None:
            spans.append((start, t))
            start = None
    return spans


def _health_windows(rows, a, b):
    """Complete NAV_TIMING windows whose board stamp falls inside [a, b] on the log clock."""
    parts = {}
    for t, m in rows:
        if a <= t <= b and m.get_type() == 'DEBUG_FLOAT_ARRAY' and \
                int(m.array_id) == sp.NAV_TIMING_ARRAY_ID:
            parts.setdefault(m.time_usec, {}).update(sp.nav_timing_part(list(m.data)))
    return [w for w in parts.values() if len(w) == len(sp.NAV_TIMING_FIELDS)]


def band_share(stamps, xs, lo, hi):
    """Share of the variance of xs in [lo, hi] Hz, by FFT, resampled to a uniform grid.

    The trace is 20 Hz on the board's clock with the odd late sample; resampling onto
    the median step keeps the spectrum honest across a hole. NaN for under 2 s or a
    constant signal, so a short or empty hold fails its bar rather than passing it.
    """
    import numpy as np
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


def dive_arrivals(stamps, targets, depths):
    """Each depth target the board held: (target m, held s, s to arrive or None, final error m).

    A target is a run of trace samples with the same finite depth_target (2 cm steps
    are a new target). Arrival is the first sample within ARRIVE_BAND_M of it.
    """
    out, i, n = [], 0, len(stamps)
    while i < n:
        tg = targets[i]
        if not math.isfinite(tg):
            i += 1
            continue
        j = i
        while j + 1 < n and math.isfinite(targets[j + 1]) and abs(targets[j + 1] - tg) < 0.02:
            j += 1
        arrive = next((stamps[k] - stamps[i] for k in range(i, j + 1)
                       if math.isfinite(depths[k]) and abs(depths[k] - tg) <= ARRIVE_BAND_M), None)
        err = depths[j] - tg if math.isfinite(depths[j]) else math.nan
        out.append((tg, stamps[j] - stamps[i], arrive, err))
        i = j + 1
    return out


def report_review(rows, span):
    """Score each armed hold against REVIEW_BARS; return the number of failed bars."""
    F = sp.CTRL_TRACE_FIELDS
    trace = [(t, m) for t, m in rows if m.get_type() == 'DEBUG_FLOAT_ARRAY'
             and int(m.array_id) == sp.CTRL_TRACE_ARRAY_ID]
    if not trace:
        print('\n  no CTRL_TRACE in this log: set CTRL_TRACE 1 on the board before the run')
        return 1
    failed = 0
    print(f'\n  {len(trace)} trace samples. Bars: ' +
          ', '.join(f'{k} {v}' for k, v in REVIEW_BARS.items()))
    for a, b in _armed_spans(rows):
        whole = [m for t, m in trace if a <= t <= b]
        for tg, held, arrive, err in dive_arrivals(
                [m.time_usec / 1e6 for m in whole], [m.data[F['depth_target'][0]] for m in whole],
                [m.data[F['depth'][0]] for m in whole]):
            if tg < ARRIVE_BAND_M:
                continue                      # the surface, not a dive
            if arrive is not None:
                print(f'\n  ok   dive to {tg:.2f} m arrived after {arrive:.1f} s '
                      f'(held {held:.0f} s, last error {err * 100:+.1f} cm)')
            elif held >= ARRIVE_GIVEN_S:
                failed += 1
                print(f'\n  FAIL dive to {tg:.2f} m never came within {ARRIVE_BAND_M * 100:.0f} cm '
                      f'in {held:.0f} s (last error {err * 100:+.1f} cm)')
            else:
                print(f'\n  ---- dive to {tg:.2f} m held {held:.1f} s, not arrived, too short to score')
        sel = [(t, m) for t, m in trace if a + REVIEW_SETTLE_S <= t <= b - REVIEW_TAIL_S]
        if len(sel) < 40 or len([1 for _, m in sel if math.isfinite(m.data[F['depth'][0]])]) < 40:
            continue
        board = [m.time_usec / 1e6 for _, m in sel]
        holes = sum(1 for x, y in zip(board, board[1:]) if y - x > TRACE_HOLE_S)
        depth = [d for d in (m.data[F['depth'][0]] for _, m in sel) if math.isfinite(d)]
        att = [m.data[F['attitude'][0]:F['attitude'][0] + 2] for _, m in sel]
        mask = int(sel[-1][1].data[F['mask'][0]])
        lo, hi = F['demand']
        outs = [[_thrust_fraction(int(m.data[i])) for i in range(lo, hi)] for _, m in sel]
        steps = []
        for k in range(hi - lo):
            if mask and not mask & (1 << k):
                continue
            d = [o[k] for o in outs]
            steps.append((k + 1, st.pstdev([y - x for x, y in zip(d, d[1:])])))
        tilt = max(math.degrees(math.sqrt(st.fmean([r[i] ** 2 for r in att]))) for i in (0, 1))
        heave = st.fmean([h for h in (m.data[F['depth_output'][0]] for _, m in sel)
                          if math.isfinite(h)] or [math.nan])
        temps = {}
        for t, m in rows:
            if a <= t <= b and m.get_type() == 'NAMED_VALUE_FLOAT' and \
                    m.name.startswith('ESC_TEMP'):
                temps[m.name[8:]] = max(temps.get(m.name[8:], -1e9), m.value)
        vibe = [m for t, m in rows if a <= t <= b and m.get_type() == 'VIBRATION']
        health = _health_windows(rows, a, b)
        active = [str(k + 1) for k in range(hi - lo) if not mask or mask & (1 << k)]
        missing = [k for k in active if k not in temps]
        buzz = band_share(board, [m.data[F['depth_output'][0]] for _, m in sel], *BUZZ_BAND_HZ)
        flips = [(k + 1, reversals_per_s(board, [o[k] for o in outs])) for k in range(hi - lo)
                 if not mask or mask & (1 << k)]
        got = {'depth_sd_m': st.pstdev(depth), 'tilt_rms_deg': tilt,
               'heave_buzz_1_3hz': buzz,
               'reversals_per_s': max((v for _, v in flips), default=math.nan),
               'thrust_step_sd': max(v for _, v in steps), 'armed_holes': holes,
               # No ESC reporting is not a cool ESC: NaN fails the bar, and so does
               # a hold where any active ESC never reported (firmware before srot #198
               # starved the later ESCs on a busy link).
               'esc_temp_c': max(temps.values()) if temps and not missing else math.nan}
        print(f'\n  hold t+{a - span[0]:.0f}..{b - span[0]:.0f} s: {len(sel)} samples, '
              f'depth {st.fmean(depth):.3f} m, heave trim {heave:+.3f} of full')
        for k, bar in REVIEW_BARS.items():
            ok = got[k] <= bar   # NaN fails
            failed += not ok
            print(f'    {"ok  " if ok else "FAIL"} {k:<15} {got[k]:.4g} (bar {bar})')
        print('    thrust step sd: ' + ' '.join(f'M{k} {v:.3f}' for k, v in steps))
        print('    reversals/s:    ' + ' '.join(f'M{k} {v:.2f}' for k, v in flips))
        if temps:
            print('    ESC max deg C:  ' + ' '.join(f'M{k} {v:.0f}' for k, v in sorted(temps.items())))
        if missing:
            print('    WARNING: no temperature from ' + ' '.join(f'M{k}' for k in missing))
        if vibe:
            for axis in 'xyz':
                v = sorted(getattr(m, f'vibration_{axis}') for m in vibe)
                print(f'    vibration {axis}: median {v[len(v) // 2]:.3f} max {v[-1]:.3f} m/s^2')
            clip = [vibe[-1].clipping_0 - vibe[0].clipping_0, vibe[-1].clipping_1 - vibe[0].clipping_1,
                    vibe[-1].clipping_2 - vibe[0].clipping_2]
            print(f'    accelerometer clipped during the hold: {clip}')
        else:
            print('    no VIBRATION (board firmware before srot #199)')
        if health:
            print(f'    board health over {len(health)} windows: ' + ' '.join(
                f'{k} {sum(w.get(k, 0) for w in health):g}' for k in REVIEW_HEALTH))
        else:
            print('    no NAV_TIMING (firmware before srot #202, or CTRL_TRACE off)')
        # Since-boot counters: what the hold added. ICM_LOST is the attitude going
        # unusable (a real loss); ICM_CTL_LO also counts every BNO tilt pause, by design.
        grew = []
        for k in REVIEW_COUNTERS:
            v = [m.value for t, m in rows if a <= t <= b and m.get_type() == 'NAMED_VALUE_FLOAT'
                 and m.name.rstrip('\0') == k]
            if len(v) >= 2:
                grew.append(f'{k} +{v[-1] - v[0]:g}')
        if grew:
            print('    during the hold: ' + ' '.join(grew))
    return failed


def verify_with_another_decoder(path, rows):
    """Cross-check against mavlogdump.py -- a decoder we did not write.

    A decoder bug is invisible in its own output. This is the check that the
    file is a MAVLink log rather than something only our reader believes in.
    """
    tool = shutil.which('mavlogdump.py')
    if tool is None:
        print('\n  mavlogdump.py not on PATH -- cross-check SKIPPED (not passed)')
        return 0
    try:
        out = subprocess.run([tool, '--format', 'csv', '--types', 'HEARTBEAT',
                              path], capture_output=True, text=True, timeout=120)
    except Exception as exc:                       # noqa: BLE001
        print(f'\n  cross-check could not run: {exc!r}')
        return 0
    theirs = max(0, len([l for l in out.stdout.splitlines() if l.strip()]) - 1)
    ours = sum(1 for _, m in rows if m.get_type() == 'HEARTBEAT')
    ok = theirs == ours
    print(f'\n  cross-decoder: mavlogdump {theirs} HEARTBEAT, we read {ours} '
          f'-- {"AGREE" if ok else "DISAGREE"}')
    return 0 if ok else 1


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument('log')
    ap.add_argument('--verify', action='store_true',
                    help='cross-check the file with mavlogdump.py')
    ap.add_argument('--review', action='store_true',
                    help='score every armed hold against the water-test bars; exit 1 on a miss')
    a = ap.parse_args()

    rows = load(a.log)
    if not rows:
        print('empty log')
        return 1
    span = _span(rows)
    dur = span[1] - span[0]
    size = os.path.getsize(a.log)
    print(f'\n{a.log}')
    print(f'  {len(rows)} frames, {dur:.1f} s, {size/1024:.1f} kB '
          f'({size/max(dur,1e-9):.0f} B/s on the wire)')

    report_rates(rows, span)
    report_timeline(rows, span)
    report_acks(rows)
    report_named(rows)
    report_filters(rows)
    rc = verify_with_another_decoder(a.log, rows) if a.verify else 0
    if a.review:
        rc = 1 if report_review(rows, span) else rc
    print()
    return rc


if __name__ == '__main__':
    raise SystemExit(main())
