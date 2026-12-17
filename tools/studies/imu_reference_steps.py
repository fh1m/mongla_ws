#!/usr/bin/env python3
"""Do the board's IMU dropouts make the jerks? Read one board tlog and answer it (measured-bars §127).

    python3 tools/studies/imu_reference_steps.py LOG.tlog [LOG.tlog ...]

Three questions, each answered from the board's own clock, not the host's:

1. Did the attitude stream drop while armed? ATTITUDE gaps on `time_boot_ms`.
2. Where were the jerks (roll/pitch rate above 35 deg/s, one per 1.5 s), and
   did each one sit on a dropout or a "BNO tilt stale" notice?
3. Did the attitude STEP when the BNO tilt reference was refused or came back?
   An unexplained step is the change in roll and pitch the reported body rates
   do not account for (trapezoid over the board's own dt), compared with the
   same residual everywhere else in the armed log.

What would falsify "the reference handover is not the jerk": a p99 step within
0.3 s of a "restored" notice well above the armed p99 elsewhere, most jerks
within 0.3 s of a "tilt stale" notice, or an armed hole (over 0.5 s). ATTITUDE
is a 50 Hz MAVLink stream, so a gap of two or three periods is the link; the
ICM's own freshness is ICM_OK and ICM_MISS in the board's named values.
"""
from __future__ import annotations

import os
import sys
import time

os.environ.setdefault('MAVLINK20', '1')
import numpy as np  # noqa: E402
from pymavlink import mavutil  # noqa: E402

JERK_DEG_S = 35.0
JERK_SEPARATION_S = 1.5
NEAR_S = 0.3


def read(path):
    m = mavutil.mavlink_connection(path)
    att, notes, armed = [], [], False
    while True:
        x = m.recv_match(type=['ATTITUDE', 'HEARTBEAT', 'STATUSTEXT'])
        if x is None:
            break
        if x.get_srcSystem() != 1 or x.get_srcComponent() != 1:
            continue
        kind = x.get_type()
        if kind == 'HEARTBEAT':
            armed = bool(x.base_mode & 128)
        elif kind == 'STATUSTEXT':
            notes.append((x._timestamp, x.text))
        else:
            att.append((x._timestamp, x.time_boot_ms / 1000, x.roll, x.pitch,
                        x.rollspeed, x.pitchspeed, armed))
    return np.array(att, dtype=float), notes


def stamps(notes, word):
    return np.array([t for t, s in notes if word in s])


def near(t, events):
    hit = np.zeros(len(t), dtype=bool)
    for e in events:
        hit |= np.abs(t - e) < NEAR_S
    return hit


def report(path):
    a, notes = read(path)
    name = os.path.basename(path)
    if not len(a) or not a[:, 6].any():
        print(f'{name}: never armed')
        return
    t, boot = a[1:, 0], a[:, 1]
    dt = np.diff(boot)
    armed = a[1:, 6] > 0
    rate = np.degrees(np.hypot(a[:, 4], a[:, 5]))
    print(f'{name}: armed {armed.mean() * 100:.0f} % of {len(a)} ATTITUDE')
    print(f'  1. armed board-clock gap: median {np.median(dt[armed]) * 1000:.0f} ms, '
          f'max {dt[armed].max() * 1000:.0f} ms')
    stale, back = stamps(notes, 'tilt stale'), stamps(notes, 'restored')
    jerks, last = [], -1e9
    for i in np.where((a[:, 6] > 0) & (rate > JERK_DEG_S))[0]:
        if a[i, 0] - last > JERK_SEPARATION_S:
            jerks.append(i)
            last = a[i, 0]
    jt = a[jerks, 0] if jerks else np.array([])
    print(f'  2. jerks while armed: {len(jerks)}, armed rate p95 {np.percentile(rate[a[:, 6] > 0], 95):.0f} '
          f'max {rate[a[:, 6] > 0].max():.0f} deg/s; within {NEAR_S} s of a stale notice: '
          f'{int(near(jt, stale).sum()) if len(jt) else 0}')
    level = (np.abs(np.degrees(a[1:, 2])) < 15) & (np.abs(np.degrees(a[1:, 3])) < 15)
    ok = armed & level & (dt > 0) & (dt < 0.06)
    step = np.degrees(np.hypot(np.diff(a[:, 2]) - 0.5 * (a[1:, 4] + a[:-1, 4]) * dt,
                               np.diff(a[:, 3]) - 0.5 * (a[1:, 5] + a[:-1, 5]) * dt))
    by_restore, by_stale = near(t, back), near(t, stale)
    for label, mask in (('elsewhere', ok & ~by_restore & ~by_stale),
                        ('near a restore', ok & by_restore), ('near a stale', ok & by_stale)):
        s = step[mask]
        if len(s):
            print(f'  3. unexplained step, {label:15} n={len(s):6}  p99 {np.percentile(s, 99):.2f}  '
                  f'max {s.max():.2f} deg')
    holes = [(a[i, 0], dt[i]) for i in np.where(dt > 0.5)[0]]
    for when, gap in holes:
        said = '; '.join(s for tt, s in notes if when - 3 < tt < when + gap + 3)
        print(f'  hole {time.strftime("%H:%M:%S", time.localtime(when))} {gap:.1f} s '
              f'armed={bool(a[np.searchsorted(a[:, 0], when), 6])}: {said[:160]}')


if __name__ == '__main__':
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    for p in sys.argv[1:]:
        report(p)
