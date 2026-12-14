"""The thruster map from the mission host (tools/pool/srot_gate0.py map).

The map is the evidence firmware #82 asks for before the seven-thruster class
can be trusted: which output turns which ESC, that nothing else turns with it,
and that it stops. A cable swap between two outputs, or an ESC that never
answers, must read as exactly that and never as a clean map.
"""
import importlib.util
import time
from pathlib import Path
from types import SimpleNamespace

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


# ── What the sampler admits as evidence (GitHub #707) ────────────────────────
class _Board:
    """pymavlink's cache: the last block of each kind, for ever."""
    def __init__(self):
        self.messages, self.status = {}, {}

    def _cache(self, name):
        return self.messages.get(name)

    def esc_status_blocks(self):
        return self.status

    def hear(self, rpm, first=0, age=0.0):
        name = 'ESC_TELEMETRY_1_TO_4' if first == 0 else 'ESC_TELEMETRY_5_TO_8'
        self.messages[name] = SimpleNamespace(rpm=rpm, _mono=time.monotonic() - age)


def test_a_block_that_stopped_arriving_is_one_row_not_many():
    b = _Board()
    s = g0.RpmSampler(b)
    b.hear([4000, 0, 0, 0])
    got = [r for _ in range(10) for r in s.rows()]
    assert len(got) == 1 and got[0][1] == (4000, 0, 0, 0, None, None, None, None)


def test_the_previous_outputs_spin_is_not_credited_to_the_next():
    b = _Board()
    b.hear([4000, 0, 0, 0])                 # telemetry dies while output 1 turns
    time.sleep(0.01)
    rows = g0.RpmSampler(b).rows()          # output 2's record starts
    assert g0.answered(rows) == {}


def test_a_held_zero_is_not_a_measured_stop():
    b = _Board()
    s = g0.RpmSampler(b)
    b.hear([0, 0, 0, 0])
    rows = s.rows()
    b.hear([4000, 0, 0, 0])
    rows += s.rows()
    t_end = time.monotonic() - s.t0         # last command; telemetry is now silent
    time.sleep(0.01)
    for _ in range(5):
        rows += s.rows()
    assert g0.settle_s(rows, t_end, 1) is None
    assert not g0.heard_after(rows, t_end, 1)
    assert 'UNKNOWN' in g0.verdict(1, g0.answered(rows), None, heard_stop=False)


def test_the_two_halves_are_fresh_on_their_own():
    b = _Board()
    s = g0.RpmSampler(b)
    b.hear([1, 2, 3, 4])
    b.hear([5, 6, 7, 0], first=4)
    assert len(s.rows()) == 2
    b.hear([5, 6, 8, 0], first=4)
    assert [r for _, r in s.rows()] == [(None, None, None, None, 5, 6, 8, 0)]


def test_signed_speed_keeps_its_sign_and_its_arrival():
    b = _Board()
    s = g0.RpmSampler(b)
    b.status = {0: ([900, -900, 0, 0], s.t0 + 0.2), 4: ([1, 1, 1, 0], s.t0 - 9.0)}
    [(t, rpm)] = s.signed_rows()            # the half from before the start is not evidence
    assert abs(t - 0.2) < 1e-6 and rpm[:4] == (900, -900, 0, 0) and rpm[4:] == (None,) * 4
    assert s.signed_rows() == []            # and the same half is not read twice


def test_a_block_heard_at_the_very_start_is_kept():
    """Its age was taken from a second, later reading of the clock, so it came out
    a microsecond before the start and was dropped, on a slow machine."""
    b = _Board()
    s = g0.RpmSampler(b)
    b.hear([4000, 0, 0, 0])
    b.messages['ESC_TELEMETRY_1_TO_4']._mono = s.t0
    assert [t for t, _ in s.rows()] == [0.0]


def test_a_block_with_no_arrival_stamp_is_not_evidence():
    b = _Board()
    s = g0.RpmSampler(b)
    b.messages['ESC_TELEMETRY_1_TO_4'] = SimpleNamespace(rpm=[4000, 0, 0, 0])
    assert s.rows() == []
