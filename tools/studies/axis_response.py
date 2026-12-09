#!/usr/bin/env python3
"""How hard each axis of the hull answers a demand, from the CAD.

Why this exists. With a geometric frame class a demand of 1.0 means the whole
authority of an axis, so the plant a control loop sees is that authority over
the axis's inertia. The gains the board ships with were found on a different
hull with a different mixer. This prints the six numbers a first set of gains
can be scaled from, and it is exact about which part of each is known.

    linear axis    a = authority * T / (m * (1 + k))        m/s^2
    angular axis   a = authority * T / (I * (1 + k'))       rad/s^2

`authority` is the largest pure wrench the seven thrusters can make on that
axis with the others held at zero (`geometric_allocation.py`, from
`hull_geometry.yaml`, read from Mongla.step). `k` are Lamb's added-mass
coefficients for the hull's fineness (`hydrodynamics.py`). `T` is one
thruster's full force in newtons and `m` the mass: neither is measured, so the
table is per newton and across the mass band, and the RATIOS between axes,
which need neither, are printed apart. They are the result.

What is weak, in order. Roll inertia: a uniform spheroid knows nothing of the
roll pods 116 mm out or the battery pairs, so the true roll figure is lower.
Mass: a band until the hull is weighed. Thrust: no value exists for these
motors. A free-decay test in roll and a thruster on a load cell replace all
three; `--thrust-n` and `--mass-kg` take the measured values when they exist.

The same acceleration-at-full-demand is the first of the two numbers the
board's velocity estimator takes as its thrust model per axis; the second,
drag, comes from a terminal speed and cannot be computed here.

`--self-test` checks the arithmetic against cases whose answer is known and
the authority against the firmware's own allocator, a second implementation
working from the same CAD.
"""
from __future__ import annotations

import argparse
import importlib.util
import sys
from pathlib import Path

_CONTROL = Path(__file__).resolve().parents[2] / 'src' / 'mongla_control' / 'mongla_control'

LINEAR = ('surge', 'sway', 'heave')
ANGULAR = ('roll', 'pitch', 'yaw')

# The firmware's allocator on the same seven hubs (srot-control-board,
# test/native/test_mongla7.cpp). Not an input: the self-test compares against it.
FIRMWARE_AUTHORITY = {'sway': 1.9906, 'surge': 1.0000, 'heave': 3.9876,
                      'pitch': 0.5162, 'roll': 0.2313, 'yaw': 0.3531}


def _load(name: str):
    """One pure module of `mongla_control`, without importing the package (ROS)."""
    spec = importlib.util.spec_from_file_location(f'_axis_response_{name}',
                                                  _CONTROL / f'{name}.py')
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


def authority() -> dict:
    """The largest pure wrench on each axis: force in thruster units, moment in
    thruster units times metres."""
    ga = _load('geometric_allocation')
    allocator = ga.GeometricAllocator()
    out = {}
    for axis in ga.AXES:
        # Far past the limit, scaled back uniformly: what survives is the most
        # this axis can have with nothing on the others.
        got = allocator.allocate(**{axis: 100.0}, prioritise=False)
        out[axis] = abs(got.achieved[ga.AXES.index(axis)])
    return out


def inertia(mass_kg: float) -> dict:
    """What each axis has to accelerate: kg for the linear axes, kg m^2 for the
    angular ones, added mass included."""
    hd = _load('hydrodynamics')
    k = hd.hull_added_mass()
    along, across = hd.uniform_inertia_per_kg()
    return {
        'surge': mass_kg * (1.0 + k.k1),
        'sway': mass_kg * (1.0 + k.k2),
        'heave': mass_kg * (1.0 + k.k2),
        # A body of revolution turning about its own axis drags no water with it.
        'roll': mass_kg * along,
        'pitch': mass_kg * across * (1.0 + k.kp),
        'yaw': mass_kg * across * (1.0 + k.kp),
    }


def response(mass_kg: float, thrust_n: float = 1.0, auth: dict | None = None) -> dict:
    """Acceleration at full demand per axis: m/s^2 or rad/s^2."""
    if not mass_kg > 0.0 or not thrust_n > 0.0:
        raise ValueError('mass and thrust must be positive')
    auth = authority() if auth is None else auth
    inert = inertia(mass_kg)
    return {axis: auth[axis] * thrust_n / inert[axis] for axis in LINEAR + ANGULAR}


# Drag coefficients for a streamlined body of fineness about 4, on the area the
# flow meets: along the hull on the frontal ellipse, across it on the side
# profile. A band from the handbook figures for such bodies (Hoerner, Fluid-
# Dynamic Drag, chapters 3 and 6), not a measurement: appendages, the roll pods
# and the open tunnels all add drag, so the low end is the optimistic one. A
# terminal speed timed in the pool replaces the band (`--cd-surge`).
CD_BAND = {'surge': (0.15, 0.40), 'sway': (0.8, 1.2), 'heave': (0.8, 1.2)}


def flow_area_m2(hd) -> dict:
    """The area each linear axis pushes through the water."""
    import math
    length, beam, height = (hd.HULL_LENGTH_MM / 1e3, hd.HULL_BEAM_MM / 1e3,
                            hd.HULL_HEIGHT_MM / 1e3)
    return {'surge': math.pi / 4 * beam * height,
            'sway': math.pi / 4 * length * height,
            'heave': math.pi / 4 * length * beam}


def terminal_speed(force_n: float, cd: float, area_m2: float, rho: float) -> float:
    """Steady speed where drag 0.5 rho Cd A v^2 equals the force."""
    if not force_n > 0.0 or not cd > 0.0 or not area_m2 > 0.0:
        raise ValueError('force, Cd and area must be positive')
    return (2.0 * force_n / (rho * cd * area_m2)) ** 0.5


def ratios(resp: dict) -> dict:
    """The comparisons that survive not knowing the mass or the thrust."""
    return {
        'roll / pitch': resp['roll'] / resp['pitch'],
        'roll / yaw': resp['roll'] / resp['yaw'],
        'pitch / yaw': resp['pitch'] / resp['yaw'],
        'heave / surge': resp['heave'] / resp['surge'],
        'sway / surge': resp['sway'] / resp['surge'],
    }


def self_test() -> int:
    failures = []

    def check(name, ok, detail=''):
        print(f"{'ok  ' if ok else 'FAIL'} {name} {detail}")
        if not ok:
            failures.append(name)

    # 1. Arithmetic on a case with a known answer: authority 2, 10 N, and an
    #    inertia read back from the function itself, so only the formula is tested.
    inert = inertia(10.0)
    made = response(10.0, 10.0, {a: 2.0 for a in LINEAR + ANGULAR})
    check('acceleration is authority times thrust over inertia',
          all(abs(made[a] - 2.0 * 10.0 / inert[a]) < 1e-9 for a in made))

    # 2. Doubling the thrust doubles every axis; doubling the mass halves it.
    base = response(10.0, 1.0)
    twice_t, twice_m = response(10.0, 2.0), response(20.0, 1.0)
    check('linear in thrust', all(abs(twice_t[a] / base[a] - 2.0) < 1e-9 for a in base))
    check('inverse in mass', all(abs(twice_m[a] / base[a] - 0.5) < 1e-9 for a in base))

    # 3. So the ratios cannot depend on either.
    r1, r2 = ratios(base), ratios(response(13.5, 37.0))
    check('ratios are free of mass and thrust',
          all(abs(r1[k] - r2[k]) < 1e-9 for k in r1))

    # 4. The authority against a second implementation of the same geometry.
    auth = authority()
    worst = max(abs(auth[a] / FIRMWARE_AUTHORITY[a] - 1.0) for a in auth)
    check('authority agrees with the firmware allocator', worst < 0.01,
          f'(worst {100 * worst:.2f} %)')

    # 5. Sideways and vertical motion drag more water than motion along the hull.
    check('added mass is larger across the hull than along it',
          inert['sway'] > 1.5 * inert['surge'] and inert['heave'] == inert['sway'])

    # 6. Terminal speed: 0.5 * 1000 * 1.0 * 0.02 * v^2 = 10 N gives v = 1 m/s,
    #    and four times the force doubles it.
    v1, v4 = terminal_speed(10.0, 1.0, 0.02, 1000.0), terminal_speed(40.0, 1.0, 0.02, 1000.0)
    check('terminal speed balances drag against force',
          abs(v1 - 1.0) < 1e-9 and abs(v4 / v1 - 2.0) < 1e-9)

    # 7. The hull meets less water going forwards than sideways.
    area = flow_area_m2(_load('hydrodynamics'))
    check('frontal area is the smallest', area['surge'] < min(area['sway'], area['heave']))

    # 8. A refusal, not a number, for a hull with no mass.
    try:
        response(0.0)
        check('zero mass is refused', False)
    except ValueError:
        check('zero mass is refused', True)
    return 1 if failures else 0


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('--self-test', action='store_true')
    parser.add_argument('--mass-kg', type=float, help='the weighed hull, when it exists')
    parser.add_argument('--thrust-n', type=float, default=1.0,
                        help="one thruster's full force; default 1, so the table is per newton")
    args = parser.parse_args()
    if args.self_test:
        return self_test()

    hd = _load('hydrodynamics')
    masses = (args.mass_kg,) if args.mass_kg else hd.mass_band_kg()
    auth = authority()
    unit = '' if args.thrust_n != 1.0 else ' per newton of one thruster'
    print(f'Acceleration at full demand{unit} (m/s^2 linear, rad/s^2 angular)\n')
    print('axis     authority   ' + '   '.join(f'{m:5.1f} kg' for m in masses))
    for axis in LINEAR + ANGULAR:
        row = '   '.join(f'{response(m, args.thrust_n, auth)[axis]:8.4f}' for m in masses)
        print(f'{axis:<8} {auth[axis]:8.4f}   {row}')
    area, rho = flow_area_m2(hd), hd.RHO_FRESH
    print(f'\nTerminal speed at full demand{unit}, fresh water (m/s; Cd band, not measured)\n')
    print('axis     area m^2   Cd band      speed band')
    for axis in LINEAR:
        lo_cd, hi_cd = CD_BAND[axis]
        force = auth[axis] * args.thrust_n
        fast, slow = (terminal_speed(force, lo_cd, area[axis], rho),
                      terminal_speed(force, hi_cd, area[axis], rho))
        print(f'{axis:<8} {area[axis]:8.4f}   {lo_cd:4.2f}-{hi_cd:4.2f}   {slow:5.3f}-{fast:5.3f}')
    print('Speed grows as the square root of the thrust: 4 N of one thruster doubles these.')
    print('\nFree of mass and thrust:')
    for name, value in ratios(response(masses[0], 1.0, auth)).items():
        print(f'  {name:<14} {value:5.2f}')
    print('\nNot known: roll inertia (uniform spheroid assumed), the mass '
          f'({"given" if args.mass_kg else "a band"}), one thruster\'s force '
          f'({"given" if args.thrust_n != 1.0 else "per newton"}), and drag (a band).\n'
          'What measures each: the hull on a scale (mass); one thruster on a load cell\n'
          '(tools/bench/thrust_voltage_law.py: force); a timed run at full demand per\n'
          'axis in the pool (terminal speed, so Cd); a roll free-decay (roll inertia).')
    return 0


if __name__ == '__main__':
    sys.exit(main())
