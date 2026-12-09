"""The thruster map from the mission host (tools/pool/srot_gate0.py map).

The map is the evidence firmware #82 asks for before the seven-thruster class
can be trusted: which output turns which ESC, that nothing else turns with it,
and that it stops. A cable swap between two outputs, or an ESC that never
answers, must read as exactly that and never as a clean map.
"""
import importlib.util
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
_spec = importlib.util.spec_from_file_location(
    'srot_gate0', ROOT / 'tools' / 'pool' / 'srot_gate0.py')
g0 = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(g0)


def _rows(spin, stop_at=2.4, rpm=4000):
    """Telemetry at 5 Hz: `spin` channels turn until `stop_at`."""
    out = []
    for i in range(20):
        t = i * 0.2
        row = [0] * 8
        if 0.2 <= t < stop_at:
            for ch in spin:
                row[ch - 1] = rpm
        out.append((t, tuple(row)))
    return out


def test_the_output_that_turned_is_named_with_its_peak():
    got = g0.answered(_rows([3]))
    assert got == {3: 4000}


def test_silence_answers_nothing():
    assert g0.answered(_rows([])) == {}
    assert g0.answered([(0.0, None), (0.2, None)]) == {}


def test_settle_is_measured_from_the_last_keep_alive():
    assert abs(g0.settle_s(_rows([3]), 2.0, 3) - 0.4) < 1e-9


def test_a_thruster_that_never_stops_has_no_settle():
    assert g0.settle_s(_rows([3], stop_at=99), 2.0, 3) is None


def test_verdict_flags_a_crossed_cable_and_a_silent_esc():
    assert g0.verdict(3, {3: 4000}, 0.4) == 'ok'
    assert 'turned instead' in g0.verdict(3, {5: 4000}, 0.4)
    assert 'also turned' in g0.verdict(3, {3: 4000, 4: 900}, 0.4)
    assert 'no ESC answered' in g0.verdict(3, {}, None)
    assert 'did not stop' in g0.verdict(3, {3: 4000}, None)
    assert 'slow to stop' in g0.verdict(3, {3: 4000}, 1.6)


def test_axis_summary_is_the_median_of_the_held_half():
    # Spin-up in the first half is ignored; a single telemetry spike is not the level.
    rows = [(0.1 * i, (0, 0, 100 * i, None, 0, 0, 0, 0)) for i in range(10)]
    rows[8] = (0.8, (0, 0, 9999, None, 0, 0, 0, 0))
    got = g0.held_level(rows, hold_s=1.0)
    assert got[2] == 700 and got[0] == 0
    assert got[3] is None          # never heard is not zero


def test_axis_legs_cover_both_signs_of_every_axis():
    legs = g0.axis_legs(0.3)
    assert {(a, s > 0) for a, s in legs} == {
        (a, p) for a in ('fwd', 'lat', 'up', 'yaw') for p in (True, False)}
