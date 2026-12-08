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

    # 6. A refusal, not a number, for a hull with no mass.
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
    print('\nFree of mass and thrust:')
    for name, value in ratios(response(masses[0], 1.0, auth)).items():
        print(f'  {name:<14} {value:5.2f}')
    print('\nNot known: roll inertia (uniform spheroid assumed), the mass '
          f'({"given" if args.mass_kg else "a band"}), one thruster\'s force '
          f'({"given" if args.thrust_n != 1.0 else "per newton"}), and drag.')
    return 0


if __name__ == '__main__':
    sys.exit(main())
