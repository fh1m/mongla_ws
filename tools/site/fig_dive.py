#!/usr/bin/env python3
"""The dive plunge, drawn: one real dive from 2026-12-15 beside the firmware's model of it.

Water, from the board's own trace (CTRL_TRACE, 20 Hz): the worst of that day's nine
AUTO dives to 0.2 m, target and measured depth. Model, from the firmware's host case
`test/host/fixtures/depth_dive.cpp` (srot #210) on its hull model of that vehicle: the
single loop flown that day, and the cascade that replaced it. The two kinds are drawn
apart, the water solid and the model dashed, and the picture says which is which:
a model curve is not a water result (measured-bars §128).

    python3 tools/site/fig_dive.py                     # draw from docs/data/dive_20261215.json
    python3 tools/site/fig_dive.py --tlog flight.tlog --model model.csv   # rebuild the data first

`model.csv` is `cascade,t,z` rows: the fixture's `dive()` printed every 20 ms, for the
hull needing +0.05 at depth with the trim right. The SVG draws itself in with SMIL, which
GitHub's image proxy and every browser play; a reader with reduced motion sees it drawn.
"""
import argparse
import json
import os
import sys
from pathlib import Path

os.environ['MAVLINK20'] = '1'   # before pymavlink, or v2-only frames decode as UNKNOWN

ROOT = Path(__file__).resolve().parents[2]
DATA = ROOT / 'docs' / 'data' / 'dive_20261215.json'
OUT = ROOT / 'docs' / 'imgs' / 'dive-plunge.svg'
INK, INK2, RULE, BG = '#e4e8ef', '#98a2b4', '#2b3448', '#05070c'
WATER, SINGLE, CASCADE, TARGET = '#22d3c5', '#ff2a14', '#5a8dff', '#f88701'


def from_tlog(tlog: Path) -> dict:
    """The dive whose depth went furthest past its goal, 1 s before its ramp until the
    mission's next target (or 10 s): a window that ran on into the next dive counted it."""
    sys.path.insert(0, str(ROOT / 'src' / 'mongla_control'))
    from pymavlink import mavutil
    from mongla_control.fc import srot_protocol as sp
    f = sp.CTRL_TRACE_FIELDS
    m = mavutil.mavlink_connection(str(tlog), dialect='ardupilotmega')
    rows = []
    while (x := m.recv_match(type='DEBUG_FLOAT_ARRAY')) is not None:
        if int(x.array_id) == sp.CTRL_TRACE_ARRAY_ID:
            rows.append((x._timestamp, x.data[f['depth_target'][0]], x.data[f['depth'][0]]))
    best, i = None, 0
    while i < len(rows) - 1:
        j = i
        while j + 1 < len(rows) and rows[j + 1][1] > rows[j][1] + 1e-4:
            j += 1
        if j > i + 5 and rows[j][1] - rows[i][1] > 0.08:
            k = j
            while (k + 1 < len(rows) and abs(rows[k + 1][1] - rows[j][1]) < 1e-3
                   and rows[k + 1][0] - rows[j][0] < 10):
                k += 1
            over = max(r[2] for r in rows[j:k + 1]) - rows[j][1]
            if best is None or over > best[0]:
                best = (over, i, j, k)
        i = j + 1
    over, i, j, k = best
    t0 = rows[i][0]
    seg = [r for r in rows if t0 - 1 <= r[0] <= rows[k][0]]
    return {'goal': round(rows[j][1], 3), 'overshoot_m': round(over, 4),
            't': [round(r[0] - t0, 3) for r in seg], 'target': [round(r[1], 4) for r in seg],
            'depth': [round(r[2], 4) for r in seg]}


def from_model(csv: Path) -> dict:
    out = {'single': {'t': [], 'z': []}, 'cascade': {'t': [], 'z': []}}
    for line in csv.read_text().split():
        c, t, z = line.split(',')
        arm = out['cascade' if c == '1' else 'single']
        arm['t'].append(float(t))
        arm['z'].append(float(z))
    return out


def svg(d: dict) -> str:
    W, H, L, R, T, B = 760, 340, 64, 196, 34, 46
    t_max, z_max = 12.0, 0.40

    def X(t):
        return L + (W - L - R) * t / t_max

    def Y(z):
        return T + (H - T - B) * z / z_max

    def path(ts, zs):
        pts = [(X(t), Y(z)) for t, z in zip(ts, zs) if 0 <= t <= t_max]
        return 'M' + ' L'.join(f'{x:.1f},{y:.1f}' for x, y in pts)

    w = d['water']
    tw = [t - w['t'][0] - 1 for t in w['t']]                  # ramp start at t = 0
    goal = d['water']['goal']
    out = [f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {W} {H}" width="{W}" height="{H}" '
           'role="img" aria-labelledby="ttl dsc" font-family="ui-monospace,Menlo,monospace">',
           '<title id="ttl">The dive plunge of 2026-12-15, and the cascade that ends it</title>',
           f'<desc id="dsc">Depth against time for a dive to {goal:.1f} m. In water the hull went '
           f'{d["water"]["overshoot_m"] * 100:.1f} cm past its goal. The firmware model of the same '
           'vehicle repeats the plunge with the single loop and stops within 1.5 cm with the '
           'cascade.</desc>',
           '<style>.l{fill:none;stroke-width:2.2;stroke-linecap:round;stroke-linejoin:round}'
           '@media (prefers-reduced-motion:reduce){animate{display:none}}</style>',
           f'<rect width="{W}" height="{H}" fill="{BG}" rx="6"/>']
    for z in (0.0, 0.1, 0.2, 0.3, 0.4):
        out.append(f'<line x1="{L}" x2="{W - R}" y1="{Y(z):.1f}" y2="{Y(z):.1f}" stroke="{RULE}"/>'
                   f'<text x="{L - 8}" y="{Y(z) + 4:.1f}" fill="{INK2}" font-size="11" '
                   f'text-anchor="end">{z:.1f} m</text>')
    for t in range(0, 13, 2):
        out.append(f'<text x="{X(t):.1f}" y="{H - B + 18}" fill="{INK2}" font-size="11" '
                   f'text-anchor="middle">{t} s</text>')
    out.append(f'<text x="{L}" y="20" fill="{INK}" font-size="13">depth, down the page</text>')
    lines = [(path(tw, w['target']), TARGET, '', 'the target'),
             (path(tw, w['depth']), WATER, '', 'water, 12-15'),
             (path(d['model']['single']['t'], d['model']['single']['z']), SINGLE, '6 4',
              'model, as flown'),
             (path(d['model']['cascade']['t'], d['model']['cascade']['z']), CASCADE, '6 4',
              'model, cascade')]
    for k, (p, colour, dash, label) in enumerate(lines):
        dash_attr = f' stroke-dasharray="{dash}"' if dash else ''
        if dash:     # the model: drawn whole, so nothing is ever hidden behind an animation
            out.append(f'<path class="l" d="{p}" stroke="{colour}"{dash_attr}/>')
        else:        # water draws itself in, as it happened, from the first frame
            out.append(f'<path class="l" d="{p}" stroke="{colour}" pathLength="1">'
                       '<animate attributeName="stroke-dasharray" values="0 1;1 0" dur="3s" '
                       'begin="0s" fill="freeze"/></path>')
        y = T + 18 + 26 * k
        out.append(f'<line x1="{W - R + 16}" x2="{W - R + 40}" y1="{y}" y2="{y}" stroke="{colour}" '
                   f'stroke-width="2.2"{dash_attr}/><text x="{W - R + 46}" y="{y + 4}" fill="{INK}" '
                   f'font-size="11">{label}</text>')
    peak_i = max(range(len(w['depth'])), key=lambda i: w['depth'][i])
    px, py = X(tw[peak_i]), Y(w['depth'][peak_i])
    out.append(f'<text x="{px + 14:.1f}" y="{py + 4:.1f}" fill="{WATER}" font-size="12">'
               f'+{d["water"]["overshoot_m"] * 100:.1f} cm past the goal</text>')
    out.append(f'<text x="{W - R + 16}" y="{H - B - 30}" fill="{INK2}" font-size="10">solid: measured in water</text>'
               f'<text x="{W - R + 16}" y="{H - B - 14}" fill="{INK2}" font-size="10">dashed: firmware model</text>')
    out.append('</svg>')
    return '\n'.join(out) + '\n'


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('--tlog', type=Path)
    ap.add_argument('--model', type=Path)
    ap.add_argument('-o', '--out', type=Path, default=OUT)
    args = ap.parse_args()
    if args.tlog or args.model:
        if not (args.tlog and args.model):
            ap.error('--tlog and --model go together')
        data = {'_source': 'water: CTRL_TRACE of flight.tlog, 2026-12-15 (the worst of nine '
                           'AUTO dives); model: srot test/host/fixtures/depth_dive.cpp dive(), '
                           'hull needing +0.05, trim right (srot #210)',
                'water': from_tlog(args.tlog), 'model': from_model(args.model)}
        DATA.write_text(json.dumps(data) + '\n', encoding='utf-8')
    data = json.loads(DATA.read_text(encoding='utf-8'))
    args.out.write_text(svg(data), encoding='utf-8')
    print(f'{args.out.relative_to(ROOT)}: water +{data["water"]["overshoot_m"] * 100:.1f} cm')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
