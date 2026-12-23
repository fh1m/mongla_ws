#!/usr/bin/env python3
"""Score a bottom-tracking run against taped truth, with bars written before the run.

The run is `bottom_track` (arati_planner missions): move_distance legs forward,
back, left and right, and turns between them. After the run the taped legs go in a
JSON truth file, in the body frame at each leg's start, signed:

    {"legs": [{"forward_m": 1.0, "right_m": 0.0},
              {"forward_m": 0.0, "right_m": 0.5}, ...]}

A leg is one Move goal (/arati/move/_action/status, recorded with the hidden
topics): it begins one report period before the first translational phase the
board reports for it on /arati/move_report (forward, back, strafe_left,
strafe_right, arc, distance), never before the goal was accepted, and ends when the
action result comes back. Only a SUCCEEDED result ends a leg; a timer, the last phase
seen or an aborted goal does not, and that leg fails as incomplete. A cancelled goal is
not a leg: leave a search that a sighting cut short out of the truth file. Every series is read at an instant only from samples on both sides of
it, close enough together (`*_GAP_S`), interpolated (yaw the short way round, so
zero and north are valid): a stream that stopped, or started late, is a hole and
the leg fails, never a stale value. Times are the messages' own stamps.

Each leg's displacement on /arati/flow_path (NED, flow and the board's heading)
is rotated into the body frame by the yaw at its start, so a back leg reads
negative forward and a left leg negative right. Every flow-path point inside the
leg is also scored against the straight reference from its start along the taped
vector, so a detour with the right endpoints fails. A move_distance that turned is scored
against its arc when its leg says so, "curve": {"metres": 2.0, "turn_deg": 90}, and its bars
are taken on the arc's length; a timed arc is scored on its chord only. The board's own velocity (/arati/board_velocity) and
the filter's /arati/odom are printed beside it; only the flow path is graded.

Bars (bottom-tracking.md section 5; measured-bars section 131):
- each leg's displacement within max(5 % of its length, 2.5 cm) of the tape;
- every point of a straight leg within max(5 % of its length, 5 cm) of its
  reference line (5 cm is the board's own cross-track tolerance);
- refused (blind) flow time under 10 % of each leg, from the blind stream,
  which must be present;
- each closure within 10 % of its taped length. Closures are named in the truth
  file, "closures": [{"name": "box", "legs": [1, 4]}, ...], legs counted from 1,
  inclusive; an arc may not be in one. The older "closes" / "loop_legs" form is
  one closure over legs 1..loop_legs. A closure outside the legs fails.
Falsified by a leg outside its bar with the lever arm, the height source and the
exposure all logged.

FOUR VERDICTS (issue #813). The grade above says only that the flow MEASURED what
the tape says. A 1 m command that stopped at 0.8 m, with flow and tape both 0.8,
passes it; so does a run whose holds lost their point. So the release decision
is four independent verdicts, each PASS, FAIL or INCONCLUSIVE (its truth missing):
- measurement: the grade above, unchanged;
- arrival: the tape against what was planned, per leg, within the leg bar. The
  truth file says what was planned: "planned": {"forward_m": .., "right_m": ..}
  on each leg (the mission's own numbers, as `mission --dry-run` prints them);
- hold: every pause between legs drifts under HOLD_DRIFT_MAX_M, measured
  independently ("holds": [{"after_leg": k, "drift_m": x}]), and the board's
  /arati/pos_hold shows no loss or re-take;
- route: every leg's goal SUCCEEDED, and each closure closes on the TAPE turned by
  the board's heading at each leg's start, not on flow: did the hull come back.
The run passes only when all four pass; any INCONCLUSIVE blocks a pass. Exit 0
pass, 1 fail, 2 inconclusive. An endpoint tape cannot grade a curve or a dwell: that a curve
kept to its arc is flow's word, and an external trajectory would be needed to check it. `--self-test` runs the scorer on synthetic runs whose answer
was chosen, and fails unless it passes the right ones and fails each wrong one.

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
# The verbs that fly them, as /arati/doing names each goal.
LEG_VERBS = ('move_forward', 'move_back', 'move_left', 'move_right', 'move_arc', 'move_distance')
LEG_FRACTION = 0.05
LEG_FLOOR_M = 0.025
DETOUR_FLOOR_M = 0.05
REFUSED_MAX = 0.10
CLOSURE_FRACTION = 0.10
# The pause between bottom_track legs (bead arati-4ch.21 acceptance: the
# hold between legs moves under 5 cm), measured by tape or a diver, not by flow.
HOLD_DRIFT_MAX_M = 0.05
# How far apart two samples may be and still say what lies between them.
PATH_GAP_S = 0.35       # /arati/flow_path, 10 Hz while flow is accepted
REPORT_PERIOD_S = 0.3   # /arati/move_report while a move runs: a leg began up to one of these
                        # before its first report, 6 degrees into an arc at 20 deg/s
YAW_GAP_S = 1.2         # /arati/state, 2 Hz
BLIND_GAP_S = 1.5       # /arati/flow_path/status, 10 Hz from a timer (2 Hz in bags before 2026-12-23)
ODOM_GAP_S = 0.5
SUCCEEDED = 'SUCCEEDED'
CANCELED = 'CANCELED'


def _times(series):
    return [s[0] for s in series]


def _interp(series, ts, t, gap, angle=False):
    """series at t from the samples on both sides of it, at most `gap` from t,
    linear (angles in degrees the short way round); None when there is no such
    pair. Tuple values interpolate element-wise; a non-number element (a frame
    name) must be equal on both sides."""
    if not series:
        return None
    i = bisect_left(ts, t)
    if i < len(ts) and ts[i] == t:
        return series[i][1]
    if i == 0 or i == len(ts) or t - ts[i - 1] > gap or ts[i] - t > gap:
        return None
    (ta, va), (tb, vb) = series[i - 1], series[i]
    f = (t - ta) / (tb - ta)
    if angle:
        return (va + f * ((vb - va + 180.0) % 360.0 - 180.0)) % 360.0
    if isinstance(va, tuple):
        out = []
        for a, b in zip(va, vb):
            if isinstance(a, (int, float)):
                out.append(a + f * (b - a))
            elif a != b:
                return None
            else:
                out.append(a)
        return tuple(out)
    return va + f * (vb - va)


def _body(dn, de, yaw_deg):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return dn * c + de * s, -dn * s + de * c


def _ned(f, r, yaw_deg):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return f * c - r * s, f * s + r * c


def _off_line(p, a, b):
    """Distance from point p to the segment a-b (2-D)."""
    ab = (b[0] - a[0], b[1] - a[1])
    L2 = ab[0] ** 2 + ab[1] ** 2
    u = 0.0 if L2 == 0 else max(0.0, min(1.0, ((p[0] - a[0]) * ab[0] + (p[1] - a[1]) * ab[1]) / L2))
    return math.hypot(p[0] - a[0] - u * ab[0], p[1] - a[1] - u * ab[1])


def _curve_line(curve, end):
    """A leg that turned: points along the arc it was asked, body frame at its start, bent
    evenly so the last one is where the tape says it ended (a straight leg's reference
    ends there too)."""
    metres, turn = float(curve['metres']), math.radians(float(curve['turn_deg']))
    n, out = 200, []
    for k in range(n + 1):
        a = turn * k / n
        out.append((metres * math.sin(a) / turn, metres * (1 - math.cos(a)) / turn))
    ex, ey = end[0] - out[-1][0], end[1] - out[-1][1]
    return [(x + ex * k / n, y + ey * k / n) for k, (x, y) in enumerate(out)]


def _length(tape):
    """How far a leg went: along its arc if it turned, else its tape."""
    if 'curve' in tape:
        return abs(float(tape['curve']['metres']))
    return math.hypot(float(tape['forward_m']), float(tape['right_m']))


def legs_from(run):
    """One leg per Move goal the board flew as a translation:
    [{'goal', 't0', 't1', 'type', 'status'}], t1 the result's time (None if none came)."""
    reports, verbs = run.get('reports', []), run.get('verbs', {})
    out = []
    for gid, t_acc, t_end, status in sorted(run.get('goals', []), key=lambda g: g[1]):
        # The goal's own name settles it. The board's clock and the action's differ by tens
        # of ms, so a set_mode just before a leg holds that leg's first report (BUGS B-180).
        if verbs.get(gid[:8], LEG_VERBS[0]) not in LEG_VERBS:
            continue
        # A search leg ends when the target is sighted, wherever that is: nobody can tape it.
        # A taped leg that was cancelled still fails, on the count.
        if status == CANCELED:
            continue
        end = t_end if t_end is not None else math.inf
        active = [(t, typ) for t, typ, phase in reports
                  if t_acc <= t <= end and typ
                  and phase not in ('', 'idle') and not phase.startswith('unknown')]
        types = [typ for _, typ in active]
        # What the goal was is what the board flew for most of it: a report at
        # its boundary belongs to the neighbour.
        kind = max(set(types), key=types.count) if types else ''
        if kind not in TRANSLATIONS:
            continue
        first = next(t for t, typ in active if typ == kind)
        out.append({'goal': gid, 't0': max(t_acc, first - REPORT_PERIOD_S),
                    't1': t_end, 'type': kind, 'status': status})
    return out


def oldest_sample_s(run):
    """How old the board's newest camera sample got during a leg, or None. It gives a
    leg up at 0.4 s, so near that the fault is the computer's pace, not the floor."""
    seen, worst = run.get('camera', []), None
    for leg in legs_from(run):
        for (_, stamp), (t, _) in zip(seen, seen[1:]):
            if leg['t0'] <= t <= (leg['t1'] or math.inf):
                worst = max(worst or 0.0, t - stamp)
    return worst


def closures_of(truth, legs):
    """[(name, first, last)] 1-based inclusive, or (None, why) when invalid."""
    n = len(legs)
    if 'closures' in truth:
        spec = truth['closures']
    elif truth.get('closes'):
        spec = [{'name': 'loop', 'legs': [1, truth.get('loop_legs', n)]}]
    else:
        return [], ''
    out = []
    for c in spec:
        span = c.get('legs') if isinstance(c, dict) else None
        if (not isinstance(span, (list, tuple)) or len(span) != 2
                or not all(isinstance(k, int) and not isinstance(k, bool) for k in span)):
            return None, f'closure {c!r}: legs must be [first, last], integers'
        a, b = span
        if not 1 <= a < b <= n:
            return None, f'closure {c.get("name", "?")}: legs {a}..{b} outside 1..{n}'
        if any(legs[k - 1]['type'] == 'arc' for k in range(a, b + 1)):
            return None, f'closure {c.get("name", "?")}: an arc does not return; keep it out'
        out.append((str(c.get('name', f'{a}-{b}')), a, b))
    return out, ''


def score(run, truth):
    """run: dict of series. Returns (rows, closures, passed)."""
    path, yaw, blind = run.get('path', []), run.get('yaw', []), run.get('blind', [])
    tp, ty, tb = _times(path), _times(yaw), _times(blind)
    board_s, odom_s = run.get('board', []), run.get('odom', [])
    to = _times(odom_s)
    legs = legs_from(run)
    if len(legs) != len(truth['legs']):
        return [], [], False
    rows, ok = [], True
    for leg, tape in zip(legs, truth['legs']):
        typ, t0, t1 = leg['type'], leg['t0'], leg['t1']
        why = ''
        if leg['status'] != SUCCEEDED or t1 is None:
            why = f'goal {leg["goal"][:8]} ended {leg["status"] or "without a result"}'
        p0 = _interp(path, tp, t0, PATH_GAP_S)
        p1 = _interp(path, tp, t1, PATH_GAP_S) if t1 is not None else None
        y0 = _interp(yaw, ty, t0, YAW_GAP_S, angle=True)
        b0 = _interp(blind, tb, t0, BLIND_GAP_S)
        b1 = _interp(blind, tb, t1, BLIND_GAP_S) if t1 is not None else None
        if not why and (p0 is None or p1 is None):
            why = 'no fresh flow path at the leg\'s start or end'
        if not why and y0 is None:
            why = 'no heading at the leg\'s start'
        if not why and (b0 is None or b1 is None):
            why = 'no blind stream over the leg: refused time unknown'
        if why:
            rows.append({'type': typ, 'error': f'incomplete: {why}'})
            ok = False
            continue
        fwd, right = _body(p1[0] - p0[0], p1[1] - p0[1], y0)
        tf, tr = float(tape['forward_m']), float(tape['right_m'])
        length = _length(tape)
        err = math.hypot(fwd - tf, right - tr)
        bar = max(LEG_FRACTION * length, LEG_FLOOR_M)
        refused = (b1 - b0) / (t1 - t0) if t1 > t0 else 0.0
        detour = detour_bar = None
        if typ != 'arc':
            line = _curve_line(tape['curve'], (tf, tr)) if 'curve' in tape else [(0.0, 0.0), (tf, tr)]
            line = [(p0[0] + dn, p0[1] + de) for dn, de in (_ned(f, r, y0) for f, r in line)]
            detour = max((min(_off_line(pt, a, b) for a, b in zip(line, line[1:]))
                          for t, pt in path if t0 <= t <= t1), default=0.0)
            detour_bar = max(LEG_FRACTION * length, DETOUR_FLOOR_M)
        board = None
        bv = [s for s in board_s if t0 <= s[0] <= t1]
        if len(bv) > 1:
            bf = br = 0.0
            for (ta, va), (tb_, _) in zip(bv, bv[1:]):
                ya = _interp(yaw, ty, ta, YAW_GAP_S, angle=True)
                if ya is None:
                    bf = br = None
                    break
                dy = math.radians(ya - y0)
                bf += (va[0] * math.cos(dy) - va[1] * math.sin(dy)) * (tb_ - ta)
                br += (va[0] * math.sin(dy) + va[1] * math.cos(dy)) * (tb_ - ta)
            board = (bf, br) if bf is not None else None
        # The filter's track beside it, read only within one frame (anchoring to
        # the pool moves the origin).
        odom = None
        o0, o1 = _interp(odom_s, to, t0, ODOM_GAP_S), _interp(odom_s, to, t1, ODOM_GAP_S)
        if o0 is not None and o1 is not None and o0[2] == o1[2]:
            odom = _body(o1[0] - o0[0], o1[1] - o0[1], y0)
        passed = (err <= bar and refused <= REFUSED_MAX
                  and (detour is None or detour <= detour_bar))
        ok = ok and passed
        rows.append({'type': typ, 'seconds': t1 - t0, 'tape': (tf, tr), 'flow': (fwd, right),
                     'error_m': err, 'bar_m': bar, 'refused': refused, 'detour_m': detour,
                     'detour_bar_m': detour_bar, 'board': board, 'odom': odom, 'pass': passed})
    spans, why = closures_of(truth, legs)
    if spans is None:
        return rows, [('invalid', why, None)], False
    closures = []
    for name, a, b in spans:
        pa = _interp(path, tp, legs[a - 1]['t0'], PATH_GAP_S)
        t_end = legs[b - 1]['t1']
        pb = _interp(path, tp, t_end, PATH_GAP_S) if t_end is not None else None
        perimeter = sum(map(_length, truth['legs'][a - 1:b]))
        if pa is None or pb is None or perimeter <= 0:
            closures.append((name, None, None))
            ok = False
            continue
        gap = math.hypot(pb[0] - pa[0], pb[1] - pa[1])
        closures.append((name, gap, CLOSURE_FRACTION * perimeter))
        ok = ok and gap <= CLOSURE_FRACTION * perimeter
    return rows, closures, ok


def _verdict_arrival(legs, truth):
    planned = [leg.get('planned') for leg in truth['legs']]
    if not planned or any(p is None for p in planned):
        return 'INCONCLUSIVE', 'the truth file does not say what each leg planned'
    for i, (tape, plan) in enumerate(zip(truth['legs'], planned), 1):
        tf, tr = float(tape['forward_m']), float(tape['right_m'])
        pf, pr = float(plan['forward_m']), float(plan['right_m'])
        bar = max(LEG_FRACTION * _length({**plan, **({'curve': tape['curve']} if 'curve' in tape else {})}),
                  LEG_FLOOR_M)
        miss = math.hypot(tf - pf, tr - pr)
        if miss > bar:
            return 'FAIL', (f'leg {i}: travelled {tf:+.3f}/{tr:+.3f} m, planned '
                            f'{pf:+.3f}/{pr:+.3f} m, off by {miss:.3f} m (bar {bar:.3f})')
    return 'PASS', f'{len(planned)} legs arrived within their bars'


def _verdict_hold(run, truth, legs):
    _, retakes, losses = hold_summary(run.get('holds', []))
    if losses or retakes:
        return 'FAIL', f'the board reports {retakes} re-take(s), losses {", ".join(losses) or "none"}'
    measured = truth.get('holds')
    if not measured:
        return 'INCONCLUSIVE', 'no independently measured hold drift in the truth file'
    for h in measured:
        k = h.get('after_leg')
        if not isinstance(k, int) or not 1 <= k <= len(legs):
            return 'INCONCLUSIVE', f'hold {h!r}: after_leg must name a leg 1..{len(legs)}'
        if float(h['drift_m']) > HOLD_DRIFT_MAX_M:
            return 'FAIL', f'the pause after leg {k} drifted {float(h["drift_m"]):.3f} m (bar {HOLD_DRIFT_MAX_M})'
    return 'PASS', f'{len(measured)} pause(s) within {HOLD_DRIFT_MAX_M} m'


def _verdict_route(run, truth, legs):
    bad = [(i, leg['status'] or 'no result') for i, leg in enumerate(legs, 1) if leg['status'] != SUCCEEDED]
    if bad:
        return 'FAIL', 'leg ' + ', '.join(f'{i} ended {st}' for i, st in bad)
    spans, why = closures_of(truth, legs)
    if spans is None:
        return 'FAIL', why
    if not spans:
        return 'INCONCLUSIVE', 'no closure named: nothing says where the route should end'
    yaw = run.get('yaw', [])
    ty = _times(yaw)
    for name, a, b in spans:
        n = e = perimeter = 0.0
        for k in range(a, b + 1):
            y = _interp(yaw, ty, legs[k - 1]['t0'], YAW_GAP_S, angle=True)
            if y is None:
                return 'INCONCLUSIVE', f'closure {name}: no heading at leg {k}\'s start'
            tf, tr = float(truth['legs'][k - 1]['forward_m']), float(truth['legs'][k - 1]['right_m'])
            dn, de = _ned(tf, tr, y)
            n, e, perimeter = n + dn, e + de, perimeter + math.hypot(tf, tr)
        gap = math.hypot(n, e)
        if gap > CLOSURE_FRACTION * perimeter:
            return 'FAIL', f'closure {name}: the taped route ends {gap:.3f} m from its start (bar {CLOSURE_FRACTION * perimeter:.3f})'
    return 'PASS', f'every leg succeeded; {len(spans)} taped closure(s) within bar'


def verdicts(run, truth, measurement_ok):
    """{'measurement'|'arrival'|'hold'|'route': (state, why)} and the overall
    decision: PASS only when all four pass, INCONCLUSIVE when none fails but one
    lacks its truth, else FAIL."""
    legs = legs_from(run)
    if len(legs) != len(truth['legs']):
        v = {k: ('FAIL', f'{len(legs)} legs in the bag, {len(truth["legs"])} in the truth file')
             for k in ('measurement', 'arrival', 'hold', 'route')}
        return v, 'FAIL'
    v = {'measurement': ('PASS' if measurement_ok else 'FAIL', 'flow against the tape, per leg and closure'),
         'arrival': _verdict_arrival(legs, truth),
         'hold': _verdict_hold(run, truth, legs),
         'route': _verdict_route(run, truth, legs)}
    states = [st for st, _ in v.values()]
    overall = 'FAIL' if 'FAIL' in states else 'INCONCLUSIVE' if 'INCONCLUSIVE' in states else 'PASS'
    return v, overall


def hold_summary(holds):
    """(anchors, re-takes, losses) from /arati/pos_hold: how often a hold between
    legs took a new point. A re-take mid-pause means the hull was held against a
    new origin while the tape was read, so that leg's rest is not one point."""
    active = [h for _, h in holds if h.get('active')]
    anchors = sorted({h['anchor'] for h in active})
    retakes = max((h['reacquisitions'] for h in active), default=0)
    losses = sorted({h['loss'] for h in active if h.get('loss') not in (None, 'none')})
    return anchors, retakes, losses


def report(rows, closures, ok, latency=None, holds=None):
    for i, r in enumerate(rows, 1):
        if 'error' in r:
            print(f'leg {i} {r["type"]}: FAIL {r["error"]}')
            continue
        board = f', board {r["board"][0]:+.3f}/{r["board"][1]:+.3f}' if r['board'] else ', board --'
        board += f', odom {r["odom"][0]:+.3f}/{r["odom"][1]:+.3f}' if r.get('odom') else ', odom --'
        detour = (f', off line {r["detour_m"]:.3f} m (bar {r["detour_bar_m"]:.3f})'
                  if r['detour_m'] is not None else ', off line -- (arc)')
        print(f'leg {i} {r["type"]:<12} tape {r["tape"][0]:+.3f}/{r["tape"][1]:+.3f} m, '
              f'flow {r["flow"][0]:+.3f}/{r["flow"][1]:+.3f}{board}; '
              f'error {r["error_m"]:.3f} m (bar {r["bar_m"]:.3f}){detour}, '
              f'refused {100 * r["refused"]:.0f} % {"ok" if r["pass"] else "FAIL"}')
    for name, gap, bar in closures:
        if bar is None:
            print(f'closure {name}: FAIL {gap if isinstance(gap, str) else "no fresh flow path at its ends"}')
        else:
            print(f'closure {name} {gap:.3f} m (bar {bar:.3f}) {"ok" if gap <= bar else "FAIL"}')
    if holds:
        anchors, retakes, losses = hold_summary(holds)
        print(f'holds: {len(anchors)} anchor(s), {retakes} re-take(s) after a loss'
              + (f'; WARNING: losses {", ".join(losses)}' if losses else ''))
    if latency is not None:
        print(f'flow path latency, median bag receipt minus stamp: {1000 * latency:.0f} ms')
    print('PASS' if ok else 'FAIL')


GOAL_STATUS = {4: SUCCEEDED, 5: CANCELED, 6: 'ABORTED'}
ACTION_STATUS = '/arati/move/_action/status'
WANTED = ('/arati/move_report', '/arati/flow_path', '/arati/flow_path/status', '/arati/state',
          '/arati/board_velocity', '/arati/odom', '/arati/pos_hold', '/arati/doing',
          '/arati/vision/downward/control_velocity', ACTION_STATUS)


def read_bag(bag: Path):
    """The series score() needs, from a recorded MCAP bag, on the messages' own
    stamps (bag receipt time only where a message carries none)."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id='mcap'),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    reader.set_filter(rosbag2_py.StorageFilter(topics=[w for w in WANTED if w in types]))
    run = {'reports': [], 'path': [], 'yaw': [], 'blind': [], 'board': [], 'odom': [],
           'holds': [], 'camera': []}
    verbs = {}                           # a goal's first eight hex digits -> its verb
    goals = {}                           # uuid -> [accepted, ended, status]
    lags = []

    def stamped(m, t_bag):
        st = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        return st if st > 0 else t_bag

    while reader.has_next():
        topic, raw, t_ns = reader.read_next()
        m = deserialize_message(raw, get_message(types[topic]))
        t = t_ns * 1e-9
        if topic == '/arati/move_report':
            run['reports'].append((stamped(m, t), m.type, m.phase))
        elif topic == '/arati/flow_path':
            st = stamped(m, t)
            run['path'].append((st, (m.point.x, m.point.y)))
            if st != t:
                lags.append(t - st)
        elif topic == '/arati/pos_hold':
            d = json.loads(m.data)
            run['holds'].append((float(d.get('t', t)), d))
        elif topic == '/arati/flow_path/status':
            d = json.loads(m.data)
            if 'blind_s' in d:
                run['blind'].append((float(d.get('t', t)), float(d['blind_s'])))
        elif topic == '/arati/state' and math.isfinite(m.yaw_deg):
            run['yaw'].append((stamped(m, t), float(m.yaw_deg)))
        elif topic == '/arati/board_velocity':
            run['board'].append((stamped(m, t), (m.twist.twist.linear.x, m.twist.twist.linear.y)))
        elif topic == '/arati/odom':
            q = m.pose.pose.position
            run['odom'].append((stamped(m, t), (q.x, q.y, m.header.frame_id)))
        elif topic == '/arati/vision/downward/control_velocity':
            run['camera'].append((t, stamped(m, t)))
        elif topic == '/arati/doing':
            d = json.loads(m.data)
            for entry in [d.get('now') or {}] + (d.get('recent') or []):
                if entry.get('goal'):
                    verbs[entry['goal'][:8]] = entry.get('verb', '')
        elif topic == ACTION_STATUS:
            for gs in m.status_list:
                uid = bytes(gs.goal_info.goal_id.uuid).hex()
                acc = gs.goal_info.stamp.sec + gs.goal_info.stamp.nanosec * 1e-9
                g = goals.setdefault(uid, [acc if acc > 0 else t, None, ''])
                if gs.status in GOAL_STATUS and g[1] is None:
                    g[1], g[2] = t, GOAL_STATUS[gs.status]
    for series in run.values():
        series.sort(key=lambda s: s[0])
    run['goals'] = [(uid, a, e, st) for uid, (a, e, st) in goals.items()]
    run['verbs'] = verbs
    lags.sort()
    return run, (lags[len(lags) // 2] if lags else None)


def synthetic(scale=1.0, yaw_sign=1.0, seed=7, turning=False, yaw0=30.0):
    """A closed route with its answer chosen: a box of forward, right, back and left
    legs on a held heading, or (turning) a square of forward legs with 90 degree
    turns. Each leg and turn is a Move goal that SUCCEEDED; yaw is reported 0..360."""
    import random
    rng = random.Random(seed)
    # Typed as the board reports bottom_track's legs: every one is a move_distance.
    legs = ([('distance', 1.0, 0.0)] * 4 if turning else
            [('distance', 1.0, 0.0), ('distance', 0.0, 0.5), ('distance', -1.0, 0.0), ('distance', 0.0, -0.5)])
    turn_deg = 90.0 if turning else 0.0
    run = {'reports': [], 'path': [], 'yaw': [], 'blind': [], 'board': [], 'goals': []}
    t, n, e, yaw = 0.0, 0.0, 0.0, yaw0
    dt = 0.02
    settle = 0.6

    def sample(moving_type, phase, board):
        run['reports'].append((t, moving_type, phase))
        run['board'].append((t, board))
        run['path'].append((t, (scale * n + rng.gauss(0, 0.002), scale * e + rng.gauss(0, 0.002))))
        run['yaw'].append((t, (yaw_sign * yaw) % 360.0))
        run['blind'].append((t, 0.0))

    for _ in range(int(1.0 / dt)):                           # the bag runs before the first leg
        sample('', '', (0.0, 0.0))
        t += dt
    for k_leg, (typ, f, r) in enumerate(legs):
        dur = 5.0
        steps = int(dur / dt)
        run['goals'].append((f'leg{k_leg}', t - 0.05, t + dur + settle, SUCCEEDED))
        for k in range(steps):
            df, dr = f / steps, r / steps
            c, s_ = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
            n += df * c - dr * s_
            e += df * s_ + dr * c
            sample(typ, 'cruise', (f / dur + rng.gauss(0, 0.01), r / dur + rng.gauss(0, 0.01)))
            t += dt
        for _ in range(int(settle / dt) + int(2.0 / dt)):    # settled, then the pause
            sample(typ if _ < int(settle / dt) else '', 'done' if _ < int(settle / dt) else '', (0.0, 0.0))
            t += dt
        run['goals'].append((f'turn{k_leg}', t - 0.05, t + 3.0, SUCCEEDED))
        for _ in range(int(3.0 / dt)):                       # a 90 degree turn in place
            yaw += turn_deg * dt / 3.0
            sample('turn', 'turn', (0.0, 0.0))
            t += dt
    truth = {'closures': [{'name': 'loop', 'legs': [1, len(legs)]}],
             'legs': [{'forward_m': f, 'right_m': r} for _, f, r in legs]}
    return run, truth


def synthetic_arc(late):
    """One fast arc at 0.14 m/s, its move reports 0.3 s apart from `late` on."""
    run = {'reports': [], 'path': [], 'yaw': [], 'blind': [], 'board': [],
           'goals': [('leg0', 0.98, 6.0, SUCCEEDED)]}
    n = e = 0.0
    dt, rate, chord = 0.02, math.radians(-20.0), None
    for k in range(int(8.0 / dt)):
        t = k * dt
        turned = min(max(t - 1.0, 0.0), 4.5)
        if 0.0 < turned < 4.5:
            n, e = n + 0.14 * dt * math.cos(rate * turned), e + 0.14 * dt * math.sin(rate * turned)
        chord = (n, e)
        run['path'].append((t, chord))
        run['yaw'].append((t, math.degrees(rate * turned) % 360.0))
        run['blind'].append((t, 0.0))
    run['reports'] = [(1.0 + late + 0.3 * k, 'arc', 'cruise') for k in range(15)]
    return run, {'legs': [{'forward_m': chord[0], 'right_m': chord[1]}]}


def synthetic_curve(bulge=0.0):
    """A 2 m leg through 90 degrees; `bulge` metres off its arc half way, back by its end."""
    run = {'reports': [], 'path': [], 'yaw': [], 'blind': [], 'board': [],
           'goals': [('leg0', 0.98, 12.0, SUCCEEDED)]}
    dt, turn = 0.02, math.radians(90.0)
    for k in range(int(14.0 / dt)):
        t = k * dt
        u = min(max((t - 1.0) / 10.0, 0.0), 1.0)
        off = bulge * math.sin(math.pi * u)
        a = turn * u
        run['path'].append((t, (2 / turn * math.sin(a) + off * math.sin(a),
                                2 / turn * (1 - math.cos(a)) - off * math.cos(a))))
        run['yaw'].append((t, math.degrees(a)))
        run['blind'].append((t, 0.0))
        run['reports'].append((t, 'distance' if 1.0 <= t < 12.0 else '', 'cruise' if 1.0 <= t < 12.0 else ''))
    end = 2 / turn
    return run, {'legs': [{'forward_m': end, 'right_m': end, 'curve': {'metres': 2.0, 'turn_deg': 90.0}}]}


def _leg_window(run, k):
    g = [g for g in run['goals'] if g[0] == f'leg{k}'][0]
    return g[1], g[2]


def self_test() -> int:
    cases = []
    run, truth = synthetic()
    cases.append(('the right answer, a box on a held heading', run, truth, True))
    run, truth = synthetic(yaw0=0.0)
    cases.append(('the right answer, a box heading due north (yaw 0)', run, truth, True))
    run, truth = synthetic(turning=True)
    cases.append(('the right answer, a square with turns', run, truth, True))
    run, truth = synthetic(turning=True, yaw0=350.0)
    cases.append(('the right answer, a square turning through north', run, truth, True))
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
    run['blind'] = [(t, max(0.0, t - 2.0)) for t, _ in run['blind']]
    cases.append(('flow refused from 2 s on', run, truth, False))
    run, truth = synthetic()
    run['blind'] = []
    cases.append(('no blind stream', run, truth, False))
    run, truth = synthetic()
    t0, _ = _leg_window(run, 0)
    run['yaw'] = [s for s in run['yaw'] if s[0] > t0 + 1.0]
    cases.append(('no heading until after the first leg began', run, truth, False))
    run, truth = synthetic()
    _, t1 = _leg_window(run, 1)
    run['path'] = [s for s in run['path'] if not t1 - 1.0 < s[0] < t1 + 1.0]
    cases.append(('flow path silent for the last second of a leg (stale end)', run, truth, False))
    run, truth = synthetic()
    run['goals'] = [(g, a, e, 'ABORTED' if g == 'leg2' else st) for g, a, e, st in run['goals']]
    cases.append(('a leg whose goal was aborted', run, truth, False))
    run, truth = synthetic()
    run['goals'] = [(g, a, e, CANCELED if g == 'leg2' else st) for g, a, e, st in run['goals']]
    cases.append(('a taped leg that was cancelled', run, truth, False))
    run, truth = synthetic()
    run['goals'] = [(g, a, e, CANCELED if g == 'leg3' else st) for g, a, e, st in run['goals']]
    del truth['legs'][3]
    truth['closures'] = []
    cases.append(('a search leg cut short by a sighting, not taped', run, truth, True))
    run, truth = synthetic()
    run['goals'] = [(g, a, None if g == 'leg2' else e, '' if g == 'leg2' else st)
                    for g, a, e, st in run['goals']]
    cases.append(('a leg with no result', run, truth, False))
    run, truth = synthetic()
    run['goals'] = []
    cases.append(('no action status in the bag', run, truth, False))
    run, truth = synthetic()
    t0, t1 = _leg_window(run, 0)
    mid = 0.5 * (t0 + t1)
    c, s_ = math.cos(math.radians(30.0 + 90.0)), math.sin(math.radians(30.0 + 90.0))
    run['path'] = [(t, (p[0] + 0.3 * c * max(0.0, 1 - abs(t - mid) / 2.0),
                        p[1] + 0.3 * s_ * max(0.0, 1 - abs(t - mid) / 2.0))) for t, p in run['path']]
    cases.append(('a 30 cm detour with the right endpoints', run, truth, False))
    cases.append(('a measured curve, on its arc', *synthetic_curve(), True))
    cases.append(('a measured curve 15 cm off its arc half way', *synthetic_curve(0.15), False))
    run, truth = synthetic_curve()
    del truth['legs'][0]['curve']
    cases.append(('a curve taped as a straight leg', run, truth, False))
    # The board reports every 0.3 s, so an arc's first report finds it turned already.
    for late in (0.0, 0.29):
        run, truth = synthetic_arc(late)
        cases.append((f'a 20 deg/s arc first reported {late:.2f} s in', run, truth, True))
    run, truth = synthetic()
    truth['closures'] = [{'name': 'loop', 'legs': [1, 9]}]
    cases.append(('a closure past the last leg', run, truth, False))
    run, truth = synthetic()
    truth['closures'] = [{'name': 'loop', 'legs': [1, 2.5]}]
    cases.append(('a closure with a fractional leg count', run, truth, False))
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
        print(f'FAIL: {len(legs_from(run))} legs in the bag, '
              f'{len(json.loads(a.truth.read_text())["legs"])} in the truth file')
        return 1
    report(rows, closure, ok, latency, run.get('holds'))
    cut = sum(g[3] == CANCELED for g in run.get('goals', []))
    if cut:
        print(f'{cut} cancelled goal(s) not scored')
    oldest = oldest_sample_s(run)
    if oldest is not None:
        print(f'oldest camera sample the board steered on: {1000 * oldest:.0f} ms (it gives a leg up at 400)')
    v, overall = verdicts(run, json.loads(a.truth.read_text()), ok)
    for name, (state, why) in v.items():
        print(f'{name:<12} {state}: {why}')
    print(f'run: {overall}')
    return {'PASS': 0, 'FAIL': 1}.get(overall, 2)


if __name__ == '__main__':
    sys.exit(main())
