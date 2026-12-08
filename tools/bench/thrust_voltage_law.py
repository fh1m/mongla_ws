#!/usr/bin/env python3
"""Does battery compensation hold on our thrusters? A load-cell test, scored.

The board divides each thruster's duty by the pack's fraction of full so the
same demand gives the same thrust as the pack drains (srot-control-board#131).
Two things can be asked of the thruster, and they are not the same question:

    1. Does thrust depend on duty and supply voltage only through their product
       (the winding sees duty x volts)? If so compensation is exact, whatever
       the curve: the board raises the duty by exactly the factor the voltage
       fell, so the product, and the thrust, do not move.
    2. Does thrust against that product follow the board's curve,
       thrust = k * ((1 - e) * x + e * x^2),  x = duty * V / V_max,
       with e = MOT_THST_EXPO? This decides whether half the demand is half
       the thrust. It does NOT decide whether the pack matters. The self-test
       below is what showed that: a thruster with the wrong expo and the right
       law passes question 1 to the last digit.

The control bench proves the arithmetic. Only a load cell says whether the
thruster agrees. This is the analysis, written before the run, so what comes
back is a CSV and the verdict is not up for negotiation.

The model fitted is  thrust = k * g(duty * (V / V_max)^p),  g as above.
p = 1 is premise 1. e is what MOT_THST_EXPO should be.

What would falsify it, decided here:
    * the worst error compensation makes, anywhere in the run, is above
      MAX_COMP_ERROR: at that demand the vehicle's thrust depends on the pack;
    * |p - 1| is above MAX_P_ERROR: no value of MOT_THST_EXPO fixes it, the law's
      form is wrong for this thruster, and that is a firmware change;
    * (a WARNING, not a failure of compensation) under the board's expo, thrust
      is off a straight line in demand by more than MAX_LINEARITY_ERROR: set
      MOT_THST_EXPO to the fitted value;
    * the curve fitted WITHOUT one voltage predicts that voltage worse than
      MAX_HOLDOUT_ERROR: the fit describes the rows it was given, not the motor.
The hold-out is the independent observation. The fit's own residual is not.

Usage:
    python3 tools/bench/thrust_voltage_law.py --plan            # what to run
    python3 tools/bench/thrust_voltage_law.py run.csv           # score it
    python3 tools/bench/thrust_voltage_law.py --self-test
    # CSV, a header then rows: volts, duty, thrust_n [, rpm]
    # duty is the fraction of the ESC band actually sent, signed, -1..1
"""
from __future__ import annotations

import csv
import math
import sys
from dataclasses import dataclass

V_MAX = 16.8                 # MOT_BAT_V_MAX on our board
BOARD_EXPO = 0.65            # DEF_MOT_THST_EXPO
MAX_COMP_ERROR = 0.05        # thrust may move this fraction across the pack
MAX_P_ERROR = 0.10
MAX_HOLDOUT_ERROR = 0.05
MAX_LINEARITY_ERROR = 0.10
PLAN_VOLTS = (16.8, 15.0, 13.2)
PLAN_DUTY = (0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0)
DEMANDS = (0.1, 0.25, 0.5, 0.75)


def curve(x: float, e: float) -> float:
    x = min(max(x, 0.0), 1.0)
    return (1.0 - e) * x + e * x * x


def inverse(t: float, e: float) -> float:
    if e < 1e-3:
        return t
    return ((e - 1.0) + math.sqrt((1.0 - e) ** 2 + 4.0 * e * t)) / (2.0 * e)


@dataclass(frozen=True)
class Law:
    k_n: float               # thrust at full duty on a full pack
    expo: float
    p: float
    rms_n: float
    n: int

    def thrust(self, duty: float, volts: float) -> float:
        return self.k_n * curve(abs(duty) * (volts / V_MAX) ** self.p, self.expo)


def fit(rows, *, p_fixed: float | None = None) -> Law:
    """Least squares over a grid in (e, p); k is linear and solved exactly."""
    rows = [(v, abs(d), abs(t)) for v, d, t in rows]
    if len(rows) < 6:
        raise ValueError('need at least 6 rows to fit three numbers')
    best = None
    ps = [p_fixed] if p_fixed is not None else [0.50 + 0.01 * i for i in range(151)]
    for p in ps:
        xs = [d * (v / V_MAX) ** p for v, d, _ in rows]
        for i in range(101):
            e = 0.01 * i
            g = [curve(x, e) for x in xs]
            den = sum(a * a for a in g)
            if den <= 0.0:
                continue
            k = sum(a * t for a, (_, _, t) in zip(g, rows)) / den
            sse = sum((k * a - t) ** 2 for a, (_, _, t) in zip(g, rows))
            if best is None or sse < best[0]:
                best = (sse, k, e, p)
    sse, k, e, p = best
    return Law(k, e, p, math.sqrt(sse / len(rows)), len(rows))


def compensation_error(law: Law, volts: float, demand: float,
                       board_expo: float = BOARD_EXPO) -> float | None:
    """Thrust the thruster makes under the board's compensation, relative to the
    same demand on a full pack. None where the pack cannot reach the demand."""
    v = volts / V_MAX
    duty = inverse(demand, board_expo) / v
    if duty > 1.0:
        return None
    full = law.thrust(inverse(demand, board_expo), V_MAX)
    return law.thrust(duty, volts) / full - 1.0 if full > 0.0 else None


def linearity_error(law: Law, board_expo: float = BOARD_EXPO) -> float:
    """Worst departure of thrust from a straight line in demand, on a full pack."""
    return max(abs(curve(inverse(t, board_expo), law.expo) / t - 1.0) for t in DEMANDS)


def holdout_error(rows) -> tuple[float, float] | None:
    """Fit without each voltage in turn; the worst relative error predicting it."""
    volts = sorted({round(v, 1) for v, _, _ in rows})
    if len(volts) < 3:
        return None
    worst = (0.0, volts[0])
    for held in volts:
        train = [r for r in rows if round(r[0], 1) != held]
        test = [r for r in rows if round(r[0], 1) == held and abs(r[2]) > 0.0]
        law = fit(train)
        # Relative to the reading, but never to less than a tenth of full thrust:
        # at the smallest duties the load cell's own noise is a large fraction.
        err = max(abs(law.thrust(d, v) - abs(t)) / max(abs(t), 0.1 * law.k_n)
                  for v, d, t in test)
        if err > worst[0]:
            worst = (err, held)
    return worst


def verdict(rows, board_expo: float = BOARD_EXPO) -> tuple[bool, list[str], Law]:
    law = fit(rows)
    volts = sorted({round(v, 1) for v, _, _ in rows}, reverse=True)
    lines = [f'fit: {law.n} rows, full-pack thrust {law.k_n:.2f} N, expo {law.expo:.2f} '
             f'(board uses {board_expo:.2f}), voltage exponent p {law.p:.2f}, '
             f'residual {law.rms_n:.3f} N rms']
    ok = True
    worst = 0.0
    for v in volts:
        cells = []
        for t in DEMANDS:
            err = compensation_error(law, v, t, board_expo)
            cells.append('  --  ' if err is None else f'{err * 100:+5.1f}%')
            if err is not None:
                worst = max(worst, abs(err))
        lines.append(f'  {v:5.1f} V  ' + '  '.join(cells))
    lines.insert(1, 'thrust under compensation, against the same demand on a full pack, at demand '
                 + ', '.join(f'{t:g}' for t in DEMANDS) + ':')
    if worst > MAX_COMP_ERROR:
        ok = False
        lines.append(f'FAIL: compensation is off by up to {worst * 100:.1f} % '
                     f'(bar {MAX_COMP_ERROR * 100:.0f} %)')
    if abs(law.p - 1.0) > MAX_P_ERROR:
        ok = False
        lines.append(f'FAIL: thrust does not follow duty x volts (p = {law.p:.2f}, bar '
                     f'1 +/- {MAX_P_ERROR}). No MOT_THST_EXPO fixes this: the law needs '
                     f'the exponent, which is a firmware change')
    lin = linearity_error(law, board_expo)
    if lin > MAX_LINEARITY_ERROR:
        lines.append(f'WARNING: demand is not linear in thrust with MOT_THST_EXPO '
                     f'{board_expo:.2f} (off by up to {lin * 100:.0f} %). Set it to '
                     f'{law.expo:.2f}. This does not make thrust depend on the pack')
    held = holdout_error(rows)
    if held is None:
        ok = False
        lines.append('FAIL: fewer than three supply voltages, so nothing checks the fit '
                     'against a voltage it was not given')
    elif held[0] > MAX_HOLDOUT_ERROR:
        ok = False
        lines.append(f'FAIL: fitted without {held[1]} V, the curve misses it by '
                     f'{held[0] * 100:.1f} % (bar {MAX_HOLDOUT_ERROR * 100:.0f} %)')
    else:
        lines.append(f'hold-out: fitted without {held[1]} V, the curve predicts it within '
                     f'{held[0] * 100:.1f} %')
    lines.append('ok: the same demand is the same thrust on this thruster, on any pack'
                 if ok else 'FAIL: thrust depends on the pack with the board as it is')
    return ok, lines, law


def read_csv(path: str):
    rows = []
    with open(path, newline='') as f:
        for rec in csv.reader(f):
            try:
                v, d, t = (float(x) for x in rec[:3])
            except (ValueError, IndexError):
                continue                       # the header, or a comment
            if not all(math.isfinite(x) for x in (v, d, t)):
                raise ValueError(f'non-finite value in {rec}')
            if not 5.0 <= v <= 26.0 or not 0.0 < abs(d) <= 1.0:
                raise ValueError(f'out of range (volts 5-26, duty 0-1): {rec}')
            rows.append((v, d, t))
    return rows


PLAN = f'''One thruster on the load cell, in water deep enough that it does not draw air.
Propeller on. A bench supply, or packs at three states of charge, measured at the ESC.

Set MOT_BAT_V_MAX to 0 for the run (compensation off: the test is of the thruster)
and note MOT_THST_EXPO and MOT_SPIN_MIN. Restore all three afterwards.

For each supply voltage {', '.join(f'{v:g}' for v in PLAN_VOLTS)} V:
  for each duty {', '.join(f'{d:g}' for d in PLAN_DUTY)}, forward, then the same in reverse:
    hold 4 s, discard the first 2 s, record the mean thrust (N) and the voltage at the ESC.
    Rest 3 s between steps.
"duty" is the fraction of the ESC band actually sent, the Pico console's out= value
over 999 (tools/bench/mixer_map.py reads it), not the demand asked for.

Write volts, duty, thrust_n [, rpm], one row per step, forward and reverse in separate
files: propellers are not symmetric. {len(PLAN_VOLTS) * len(PLAN_DUTY)} rows a direction, about ten minutes.
Then: python3 tools/bench/thrust_voltage_law.py forward.csv
'''


def _synthetic(expo: float, p: float, k: float = 30.0, noise: float = 0.0, seed: int = 7):
    import random
    rng = random.Random(seed)
    return [(v, d, k * curve(d * (v / V_MAX) ** p, expo) + rng.gauss(0.0, noise))
            for v in PLAN_VOLTS for d in PLAN_DUTY]


def self_test() -> int:
    cases = [
        ('the board is right',                0.65, 1.00, True),
        ('wrong expo, right law',             0.25, 1.00, True),
        ('thrust goes as volts to the 1.2',   0.65, 1.20, False),
        ('thrust ignores half the voltage',   0.65, 0.50, False),
    ]
    failed = 0
    for name, e, p, want in cases:
        rows = _synthetic(e, p, noise=0.05)
        ok, lines, law = verdict(rows)
        good = (ok == want and abs(law.expo - e) <= 0.05 and abs(law.p - p) <= 0.05)
        print(f"{'ok  ' if good else 'FAIL'} {name}: verdict {'ok' if ok else 'FAIL'}, "
              f'recovered expo {law.expo:.2f} (true {e}), p {law.p:.2f} (true {p})')
        failed += not good
    _, lines, _ = verdict(_synthetic(0.25, 1.0, noise=0.05))
    warned = any(line.startswith('WARNING: demand is not linear') for line in lines)
    _, lines, _ = verdict(_synthetic(0.65, 1.0, noise=0.05))
    quiet = not any(line.startswith('WARNING') for line in lines)
    print(f"{'ok  ' if warned and quiet else 'FAIL'} a wrong expo is a warning about "
          f'linearity, and the right one is quiet')
    failed += not (warned and quiet)
    two = [r for r in _synthetic(0.65, 1.0) if r[0] != 15.0]
    ok, _, _ = verdict(two)
    print(f"{'ok  ' if not ok else 'FAIL'} two voltages only is refused, not passed")
    failed += ok
    return 1 if failed else 0


def main(argv) -> int:
    if '--self-test' in argv:
        return self_test()
    if '--plan' in argv or len(argv) < 2:
        print(PLAN)
        return 0 if '--plan' in argv else 2
    ok, lines, _ = verdict(read_csv(argv[1]))
    print('\n'.join(lines))
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main(sys.argv))
