"""The per-axis response the first gains are scaled from (tools/studies/axis_response.py).

The tool's own --self-test checks its arithmetic. This file holds the facts
about THIS hull that a control decision rests on, so a change to the geometry
or to the inertia model that moves them is seen.
"""
import importlib.util
import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
TOOL = ROOT / 'tools' / 'studies' / 'axis_response.py'

_spec = importlib.util.spec_from_file_location('axis_response', TOOL)
ar = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(ar)


def test_the_self_test_passes():
    r = subprocess.run([sys.executable, str(TOOL), '--self-test'],
                       capture_output=True, text=True)
    assert r.returncode == 0, r.stdout + r.stderr
    assert 'FAIL' not in r.stdout


def test_authority_is_the_pure_axis_limit_of_the_seven_thrusters():
    auth = ar.authority()
    # One axial unit: surge is exactly one thruster, with no reserve.
    assert auth['surge'] == pytest.approx(1.0, abs=1e-6)
    # Two laterals and four verticals, less what cancelling their small
    # off-axis moments costs. Never more than the thrusters there are.
    assert 1.95 < auth['sway'] <= 2.0
    assert 3.95 < auth['heave'] <= 4.0
    # Moments are thruster units times metres: the arms are the CAD's.
    assert auth['roll'] < auth['yaw'] < auth['pitch'] < 0.6


def test_roll_answers_several_times_faster_than_pitch_and_yaw():
    """The fact the roll gains must respect: the same demand turns the hull in
    roll about six times as hard as in pitch. It does not depend on the mass
    or on the thruster, so it is checked at two of each."""
    for mass, thrust in ((8.0, 1.0), (13.5, 40.0)):
        r = ar.ratios(ar.response(mass, thrust))
        assert 5.0 < r['roll / pitch'] < 7.5
        assert 7.5 < r['roll / yaw'] < 11.0
        assert 1.2 < r['pitch / yaw'] < 1.8
        assert 2.0 < r['heave / surge'] < 2.6
        assert 1.0 < r['sway / surge'] < 1.3


def test_the_table_is_per_newton_until_a_thrust_is_given():
    one = ar.response(10.2)
    forty = ar.response(10.2, 40.0)
    for axis in one:
        assert forty[axis] == pytest.approx(40.0 * one[axis])
    out = subprocess.run([sys.executable, str(TOOL)], capture_output=True, text=True).stdout
    assert 'per newton of one thruster' in out
    assert 'Not known' in out


def test_terminal_speed_is_banded_and_slowest_sideways():
    """Moving sideways meets the most water, so at one newton per unit of
    authority it is the slowest axis in either end of the drag band."""
    hd = ar._load('hydrodynamics')
    area, auth = ar.flow_area_m2(hd), ar.authority()
    for end in (0, 1):
        speed = {a: ar.terminal_speed(auth[a], ar.CD_BAND[a][end], area[a], hd.RHO_FRESH)
                 for a in ar.LINEAR}
        assert speed['sway'] < speed['heave'] < speed['surge'], speed
