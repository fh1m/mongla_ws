#!/usr/bin/env python3
"""Score a bottom-tracking run against taped truth, with bars written before the run.

The run is `bottom_track` (mongla_planner missions): move_distance legs forward,
back, left and right, and turns between them. After the run the taped legs go in a
JSON truth file, in the body frame at each leg's start, signed:

    {"legs": [{"forward_m": 1.0, "right_m": 0.0},
              {"forward_m": 0.0, "right_m": 0.5}, ...]}

Legs are cut from /mongla/move_report (the board's running move): a leg starts at a
translational move (forward, back, strafe_left, strafe_right, arc) and ends when the
hull is at rest, `SETTLE_S` after the move is done or at the next move. Its
displacement on /mongla/flow_path (NED, from flow and the board's heading) is rotated
into the body frame by the yaw at its start, so a back leg reads negative forward
and a left leg negative right: every direction is scored, not just a length.
The board's own velocity (/mongla/board_velocity, body frame) is integrated over the
same leg beside it, rotated by the heading change, and the filter's /mongla/odom
displacement (NED) is printed too, when its frame does not change across the leg:
three paths, and where they disagree one of them is wrong. Only the flow path is
graded; the bars were set for it.

Bars (bottom-tracking.md section 5; measured-bars section 131):
- each leg's displacement within max(5 % of its length, 2.5 cm) of the tape;
- refused (blind) flow time under 10 % of each leg;
- the path closes within 10 % of its taped length, when the truth says it
  returns to the start ("closes": true); "loop_legs": N scores the closure over
  the first N legs only, so a leg that does not return (an arc) can follow.
Falsified by a leg outside its bar with the lever arm, the height source and the
exposure all logged. `--self-test` runs the scorer on synthetic runs whose answer
was chosen, and fails unless it passes the right one and fails each wrong one.

    tools/pool/bottom_track_score.py RUN/bag truth.json
    tools/pool/bottom_track_score.py --self-test
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from bisect import bisect_left
from pathlib import Path

# The board's MV_TYPE names (srot_protocol.MV_TYPE_NAMES) for a move that
# translates. 'distance' is move_distance, every leg of bottom_track.
TRANSLATIONS = ('forward', 'back', 'strafe_left', 'strafe_right', 'arc', 'distance')
SETTLE_S = 2.0          # a leg is scored at rest: the tape is read on a still hull
LEG_FRACTION = 0.05
LEG_FLOOR_M = 0.025
REFUSED_MAX = 0.10
CLOSURE_FRACTION = 0.10


def cut_legs(reports):
    """[(t, type, phase)] -> [(t0, t1, type)], one per translational move."""
    legs, cur = [], None
    for t, typ, phase in reports:
        active = phase not in ('', 'idle', 'done') and not phase.startswith('unknown')
        if cur and (typ != cur[2] or not active) and cur[1] is None:
            cur[1] = t
        if active and typ in TRANSLATIONS and (cur is None or cur[1] is not None or typ != cur[2]):
            if cur:
                legs.append(cur)
            cur = [t, None, typ]
        elif active and cur and cur[1] is not None and typ != cur[2]:
            legs.append(cur)
            cur = None
    if cur:
        legs.append(cur)
    out = []
    for i, (t0, done, typ) in enumerate(legs):
        nxt = legs[i + 1][0] if i + 1 < len(legs) else math.inf
        end = (done if done is not None else t0) + SETTLE_S
        out.append((t0, min(end, nxt), typ))
    return out


def _at(series, t):
    """Value of a [(t, value)] series at t, the last sample at or before it."""
    if not series:
        return None
    i = bisect_left([s[0] for s in series], t + 1e-9) - 1
    return series[max(i, 0)][1]


def _body(dn, de, yaw_deg):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return dn * c + de * s, -dn * s + de * c


def score(run, truth):
    """run: dict of series. Returns (rows, closure, passed)."""
    path, yaw, blind = run['path'], run['yaw'], run.get('blind', [])
    legs = cut_legs(run['reports'])
    rows, ok = [], True
    if len(legs) != len(truth['legs']):
        return [], None, False
    for (t0, t1, typ), tape in zip(legs, truth['legs']):
        p0, p1, y0 = _at(path, t0), _at(path, t1), _at(yaw, t0)
        if p0 is None or p1 is None or y0 is None:
            rows.append({'type': typ, 'error': 'no flow path or heading over the leg'})
            ok = False
            continue
        fwd, right = _body(p1[0] - p0[0], p1[1] - p0[1], y0)
        tf, tr = float(tape['forward_m']), float(tape['right_m'])
        length = math.hypot(tf, tr)
        err = math.hypot(fwd - tf, right - tr)
        bar = max(LEG_FRACTION * length, LEG_FLOOR_M)
        b0, b1 = _at(blind, t0), _at(blind, t1)
        refused = ((b1 - b0) / (t1 - t0)) if b0 is not None and b1 is not None and t1 > t0 else 0.0
        board = None
        bv = [s for s in run.get('board', []) if t0 <= s[0] <= t1]
        if len(bv) > 1:
            bf = br = 0.0
            for (ta, va), (tb, _) in zip(bv, bv[1:]):
                dy = math.radians((_at(yaw, ta) or y0) - y0)
                bf += (va[0] * math.cos(dy) - va[1] * math.sin(dy)) * (tb - ta)
                br += (va[0] * math.sin(dy) + va[1] * math.cos(dy)) * (tb - ta)
            board = (bf, br)
        # The filter's track beside it: NED like the flow path, read only when its
        # frame is the same at both ends (anchoring to the pool moves the origin).
        odom = None
        o0, o1 = _at(run.get('odom', []), t0), _at(run.get('odom', []), t1)
        if o0 is not None and o1 is not None and o0[2] == o1[2]:
            odom = _body(o1[0] - o0[0], o1[1] - o0[1], y0)
        passed = err <= bar and refused <= REFUSED_MAX
        ok = ok and passed
        rows.append({'type': typ, 'seconds': t1 - t0, 'tape': (tf, tr), 'flow': (fwd, right),
                     'error_m': err, 'bar_m': bar, 'refused': refused, 'board': board, 'odom': odom,
                     'pass': passed})
    closure = None
    loop = int(truth.get('loop_legs', len(legs)))
    if truth.get('closes') and legs and 0 < loop <= len(legs):
        a, b = _at(path, legs[0][0]), _at(path, legs[loop - 1][1])
        perimeter = sum(math.hypot(float(t['forward_m']), float(t['right_m']))
                        for t in truth['legs'][:loop])
        if a is not None and b is not None and perimeter > 0:
            gap = math.hypot(b[0] - a[0], b[1] - a[1])
            closure = (gap, CLOSURE_FRACTION * perimeter)
            ok = ok and gap <= closure[1]
    return rows, closure, ok


def report(rows, closure, ok, latency=None):
    for i, r in enumerate(rows, 1):
        if 'error' in r:
            print(f'leg {i} {r["type"]}: FAIL {r["error"]}')
            continue
        board = f', board {r["board"][0]:+.3f}/{r["board"][1]:+.3f}' if r['board'] else ', board --'
        board += f', odom {r["odom"][0]:+.3f}/{r["odom"][1]:+.3f}' if r.get('odom') else ', odom --'
        print(f'leg {i} {r["type"]:<12} tape {r["tape"][0]:+.3f}/{r["tape"][1]:+.3f} m, '
              f'flow {r["flow"][0]:+.3f}/{r["flow"][1]:+.3f}{board}; '
              f'error {r["error_m"]:.3f} m (bar {r["bar_m"]:.3f}), refused {100 * r["refused"]:.0f} % '
              f'{"ok" if r["pass"] else "FAIL"}')
    if closure:
        print(f'closure {closure[0]:.3f} m (bar {closure[1]:.3f}) {"ok" if closure[0] <= closure[1] else "FAIL"}')
    if latency is not None:
        print(f'flow path latency, median bag receipt minus stamp: {1000 * latency:.0f} ms')
    print('PASS' if ok else 'FAIL')


def read_bag(bag: Path):
    """The series score() needs, from a recorded MCAP bag."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id='mcap'),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    wanted = ['/mongla/move_report', '/mongla/flow_path', '/mongla/flow_path/status',
              '/mongla/state', '/mongla/board_velocity', '/mongla/odom']
    reader.set_filter(rosbag2_py.StorageFilter(topics=[w for w in wanted if w in types]))
    run = {'reports': [], 'path': [], 'yaw': [], 'blind': [], 'board': [], 'odom': []}
    lags = []
    while reader.has_next():
        topic, raw, t_ns = reader.read_next()
        m = deserialize_message(raw, get_message(types[topic]))
        t = t_ns * 1e-9
        if topic == '/mongla/move_report':
            run['reports'].append((t, m.type, m.phase))
        elif topic == '/mongla/flow_path':
            stamp = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            run['path'].append((t, (m.point.x, m.point.y)))
            if stamp > 0:
                lags.append(t - stamp)
        elif topic == '/mongla/flow_path/status':
            run['blind'].append((t, float(json.loads(m.data).get('blind_s', 0.0))))
        elif topic == '/mongla/state' and math.isfinite(m.yaw_deg):
            run['yaw'].append((t, float(m.yaw_deg)))
        elif topic == '/mongla/board_velocity':
            run['board'].append((t, (m.twist.twist.linear.x, m.twist.twist.linear.y)))
        elif topic == '/mongla/odom':
            q = m.pose.pose.position
            run['odom'].append((t, (q.x, q.y, m.header.frame_id)))
    lags.sort()
    return run, (lags[len(lags) // 2] if lags else None)


def synthetic(scale=1.0, yaw_sign=1.0, seed=7, turning=False):
    """A closed route with its answer chosen: a box of forward, right, back and left
    legs on a held heading, or (turning) a square of forward legs with 90 degree turns."""
    import random
    rng = random.Random(seed)
    # Typed as the board reports bottom_track's legs: every one is a move_distance.
    legs = ([('distance', 1.0, 0.0)] * 4 if turning else
            [('distance', 1.0, 0.0), ('distance', 0.0, 0.5), ('distance', -1.0, 0.0), ('distance', 0.0, -0.5)])
    turn_deg = 90.0 if turning else 0.0
    run = {'reports': [], 'path': [], 'yaw': [], 'blind': [], 'board': []}
    t, n, e, yaw = 0.0, 0.0, 0.0, 30.0
    dt = 0.02
    for typ, f, r in legs:
        dur = 5.0
        steps = int(dur / dt)
        for k in range(steps + int(SETTLE_S / dt)):
            moving = k < steps
            run['reports'].append((t, typ, 'cruise' if moving else 'done'))
            if moving:
                df, dr = f / steps, r / steps
                c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
                n += df * c - dr * s
                e += df * s + dr * c
                run['board'].append((t, (f / dur + rng.gauss(0, 0.01), r / dur + rng.gauss(0, 0.01))))
            else:
                run['board'].append((t, (0.0, 0.0)))
            run['path'].append((t, (scale * n + rng.gauss(0, 0.002), scale * e + rng.gauss(0, 0.002))))
            run['yaw'].append((t, yaw_sign * yaw))
            run['blind'].append((t, 0.0))
            t += dt
        for _ in range(int(3.0 / dt)):                       # a 90 degree turn in place
            run['reports'].append((t, 'turn', 'turn'))
            yaw += turn_deg * dt / 3.0
            run['path'].append((t, (scale * n, scale * e)))
            run['yaw'].append((t, yaw_sign * yaw))
            run['blind'].append((t, 0.0))
            t += dt
    truth = {'closes': True, 'legs': [{'forward_m': f, 'right_m': r} for _, f, r in legs]}
    return run, truth


def self_test() -> int:
    cases = []
    run, truth = synthetic()
    cases.append(('the right answer, a box on a held heading', run, truth, True))
    run, truth = synthetic(turning=True)
    cases.append(('the right answer, a square with turns', run, truth, True))
    run, truth = synthetic(turning=True, yaw_sign=-1.0)
    cases.append(('a square with the heading mirrored', run, truth, False))
    run, truth = synthetic(scale=1.10)
    cases.append(('flow 10 % long', run, truth, False))
    run, truth = synthetic(yaw_sign=-1.0)
    cases.append(('heading mirrored', run, truth, False))
    run, truth = synthetic()
    truth['legs'][1], truth['legs'][3] = truth['legs'][3], truth['legs'][1]
    cases.append(('left and right swapped in the tape', run, truth, False))
    run, truth = synthetic()
    blind = run['blind']
    run['blind'] = [(t, max(0.0, t - 2.0) if t > 2.0 else 0.0) for t, _ in blind]
    cases.append(('flow refused from 2 s on', run, truth, False))
    bad = 0
    for name, run, truth, expect in cases:
        _, _, got = score(run, truth)
        verdict = 'ok' if got == expect else 'WRONG'
        bad += got != expect
        print(f'{verdict:5} {name}: scored {"PASS" if got else "FAIL"}, expected {"PASS" if expect else "FAIL"}')
    print('self-test passed' if not bad else f'self-test FAILED ({bad})')
    return 1 if bad else 0


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    ap.add_argument('bag', nargs='?', type=Path)
    ap.add_argument('truth', nargs='?', type=Path)
    ap.add_argument('--self-test', action='store_true')
    a = ap.parse_args(argv)
    if a.self_test:
        return self_test()
    if not a.bag or not a.truth:
        ap.error('a bag and a truth file, or --self-test')
    run, latency = read_bag(a.bag)
    rows, closure, ok = score(run, json.loads(a.truth.read_text()))
    if not rows:
        print(f'FAIL: {len(cut_legs(run["reports"]))} legs in the bag, '
              f'{len(json.loads(a.truth.read_text())["legs"])} in the truth file')
        return 1
    report(rows, closure, ok, latency)
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
