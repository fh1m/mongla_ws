"""The load-cell scorer, checked against thrusters whose law we chose.

It will be handed one CSV from one afternoon on a rig. If it cannot tell a
thruster that obeys duty x volts from one that does not, on data we made, it
will return a confident verdict on real data and nobody will know.
"""
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools' / 'bench'))
import thrust_voltage_law as tv  # noqa: E402


@pytest.mark.parametrize('expo, p', [(0.65, 1.0), (0.25, 1.0), (0.65, 1.2), (0.40, 0.8)])
def test_the_fit_recovers_the_law_it_was_given(expo, p):
    law = tv.fit(tv._synthetic(expo, p, noise=0.05))
    assert abs(law.expo - expo) <= 0.05 and abs(law.p - p) <= 0.05
    assert abs(law.k_n - 30.0) < 0.3


@pytest.mark.parametrize('expo', [0.0, 0.25, 0.65, 1.0])
def test_a_thruster_that_obeys_duty_times_volts_passes_whatever_its_curve(expo):
    ok, lines, _ = tv.verdict(tv._synthetic(expo, 1.0, noise=0.05))
    assert ok, lines


@pytest.mark.parametrize('p', [0.5, 0.8, 1.2, 1.5])
def test_a_thruster_that_does_not_is_failed_and_told_why(p):
    ok, lines, _ = tv.verdict(tv._synthetic(0.65, p, noise=0.05))
    assert not ok
    assert any('does not follow duty x volts' in line for line in lines)


def test_a_wrong_expo_is_a_warning_about_linearity_and_not_a_failure():
    ok, lines, law = tv.verdict(tv._synthetic(0.25, 1.0, noise=0.05))
    assert ok
    assert any(line.startswith('WARNING: demand is not linear') and '0.25' in line for line in lines)
    assert tv.linearity_error(law) > tv.MAX_LINEARITY_ERROR
    _, lines, _ = tv.verdict(tv._synthetic(0.65, 1.0, noise=0.05))
    assert not any(line.startswith('WARNING') for line in lines)


def test_two_voltages_cannot_pass_because_nothing_checks_the_fit():
    rows = [r for r in tv._synthetic(0.65, 1.0) if r[0] != 15.0]
    ok, lines, _ = tv.verdict(rows)
    assert not ok and any('fewer than three supply voltages' in line for line in lines)


def test_the_hold_out_catches_a_voltage_the_curve_does_not_explain():
    """The middle supply read 7 % low. The whole-run fit absorbs it into its
    three numbers and passes every other bar; only a voltage it was not given
    shows the curve does not describe the motor."""
    rows = [(v, d, t * (0.93 if v == 15.0 else 1.0)) for v, d, t in tv._synthetic(0.65, 1.0)]
    ok, lines, _ = tv.verdict(rows)
    fails = [line for line in lines if line.startswith('FAIL')]
    assert not ok
    assert len(fails) == 2 and 'the curve misses it' in fails[0]


def test_the_csv_reader_skips_the_header_and_refuses_nonsense(tmp_path):
    good = tmp_path / 'run.csv'
    good.write_text('volts,duty,thrust_n,rpm\n' + '\n'.join(
        f'{v},{d},{t:.4f},0' for v, d, t in tv._synthetic(0.65, 1.0)) + '\n')
    assert len(tv.read_csv(str(good))) == 27
    assert tv.main(['x', str(good)]) == 0
    for bad in ('16.8,1.4,10\n', '168,0.5,10\n', '16.8,0.5,nan\n'):
        f = tmp_path / 'bad.csv'
        f.write_text(bad)
        with pytest.raises(ValueError):
            tv.read_csv(str(f))


def test_the_self_test_passes_and_the_plan_names_what_to_restore():
    assert tv.self_test() == 0
    assert 'MOT_BAT_V_MAX to 0' in tv.PLAN and 'Restore' in tv.PLAN


def test_compensation_error_is_zero_by_construction_when_p_is_one():
    law = tv.Law(30.0, 0.25, 1.0, 0.0, 27)
    for v in (15.0, 13.2):
        for t in (0.1, 0.25, 0.5):
            assert abs(tv.compensation_error(law, v, t)) < 1e-9
    assert tv.compensation_error(law, 13.2, 0.75) is None      # the pack cannot reach it
