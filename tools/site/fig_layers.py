#!/usr/bin/env python3
"""Draw docs/imgs/layers-clock.svg: half a second of Mongla, slowed tenfold.

Each layer is a row of ticks at the rate it runs, appearing as a cursor sweeps
past, so the reader sees the board's 500 Hz reflexes beside the Pi's slower
thinking. SMIL animation, so it plays inside a GitHub README's <img>.

The rates are the measured or configured ones, each with its source in RATES;
change one there and re-run:

    tools/site/fig_layers.py [-o docs/imgs/layers-clock.svg]
"""
import argparse
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]

# (label, Hz, colour, where the number comes from)
RATES = [
    ('board: attitude, depth, mixer', 500, '#ff2a14', 'CLAUDE.md §1, ESP32 core 1'),
    ('board to Pi: MAVLink', 100, '#f88701', 'CLAUDE.md §1, ESP32 core 0'),
    ('forward camera', 60, '#22d3c5', 'measured-bars, pi_forward.fps 15 -> 60'),
    ('detector on the Hailo-8', 53.9, '#22d3c5', 'measured-bars §3, through the ROS graph'),
    ('localisation: odometry', 10, '#5a8dff', 'measured-bars §91'),
    ('/mongla/state to the operator', 2, '#5a8dff', 'CLAUDE.md §3, the 0.5 s telemetry tick'),
]
WINDOW_S = 0.5      # of vehicle time
PLAY_S = 5.0        # to draw it: ten times slower
HOLD_S = 1.5        # then rest on the full picture before looping


def svg() -> str:
    w, row, top, left, right = 760, 38, 54, 272, 24
    h = top + row * len(RATES) + 46
    span = w - left - right
    loop = PLAY_S + HOLD_S
    out = [f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {w} {h}" width="{w}" height="{h}" '
           'font-family="ui-monospace,SFMono-Regular,Menlo,monospace">',
           f'<rect width="{w}" height="{h}" rx="12" fill="#05070c"/>',
           '<text x="24" y="30" fill="#e4e8ef" font-size="15">half a second of Mongla, ten times slower</text>',
           f'<text x="{w - right}" y="30" fill="#8a93a3" font-size="11" text-anchor="end">'
           'each tick is one cycle of that layer</text>']
    for i, (label, hz, colour, _) in enumerate(RATES):
        y = top + i * row
        out.append(f'<line x1="{left}" y1="{y + row / 2}" x2="{w - right}" y2="{y + row / 2}" '
                   'stroke="#1a2130" stroke-width="1"/>')
        out.append(f'<text x="24" y="{y + row / 2 - 3:.1f}" fill="#e4e8ef" font-size="12">{label}</text>')
        out.append(f'<text x="24" y="{y + row / 2 + 12:.1f}" fill="{colour}" font-size="11">'
                   f'{hz:g} Hz, every {1000 / hz:.3g} ms</text>')
        n = int(WINDOW_S * hz + 1e-9)
        tall = 18 if hz < 300 else 12
        thick = 1.0 if hz >= 300 else 2.0 if hz >= 50 else 3.0
        for k in range(n + 1):
            t = k / hz
            if t > WINDOW_S + 1e-9:
                break
            x = left + span * t / WINDOW_S
            at = PLAY_S * t / WINDOW_S
            # each tick fades in when the cursor reaches it, and out with the loop
            kt = [0, at / loop, min(at + 0.08, loop) / loop, (loop - 0.2) / loop, 1]
            out.append(
                f'<line x1="{x:.1f}" y1="{y + row / 2 - tall / 2:.1f}" x2="{x:.1f}" '
                f'y2="{y + row / 2 + tall / 2:.1f}" stroke="{colour}" stroke-width="{thick}" opacity="0">'
                f'<animate attributeName="opacity" dur="{loop}s" repeatCount="indefinite" '
                f'keyTimes="{";".join(f"{v:.4f}" for v in kt)}" values="0;0;1;1;0"/></line>')
    base = top + row * len(RATES) + 10
    for ms in range(0, int(WINDOW_S * 1000) + 1, 100):
        x = left + span * ms / (WINDOW_S * 1000)
        out.append(f'<text x="{x:.1f}" y="{base + 14}" fill="#8a93a3" font-size="10" '
                   f'text-anchor="middle">{ms} ms</text>')
    out.append(
        f'<line x1="{left}" y1="{top - 6}" x2="{left}" y2="{base}" stroke="#e4e8ef" stroke-width="1" opacity=".6">'
        f'<animate attributeName="x1" dur="{loop}s" repeatCount="indefinite" '
        f'keyTimes="0;{PLAY_S / loop:.4f};1" values="{left};{w - right};{w - right}"/>'
        f'<animate attributeName="x2" dur="{loop}s" repeatCount="indefinite" '
        f'keyTimes="0;{PLAY_S / loop:.4f};1" values="{left};{w - right};{w - right}"/></line>')
    out.append(f'<text x="24" y="{base + 32}" fill="#8a93a3" font-size="10">'
               'red and amber run on the board; the rest on Kutum. The board corrects 250 times '
               'before the operator hears once.</text>')
    out.append('</svg>')
    return '\n'.join(out) + '\n'


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('-o', '--out', type=Path, default=ROOT / 'docs' / 'imgs' / 'layers-clock.svg')
    a = ap.parse_args()
    a.out.write_text(svg(), encoding='utf-8')
    print(f'{a.out.relative_to(ROOT)}: {sum(int(WINDOW_S * hz) + 1 for _, hz, _, _ in RATES)} ticks')


if __name__ == '__main__':
    main()
