"""mongla_control/hold_score.py: the live hold score and the review share one copy.

The trace is built the way the board writes it (control_trace.h, schema 2): a quiet
hold, as the flown set held it on 2026-12-18, and the same hold with the heave output
buzzing at 1.7 Hz through a thruster flicking through zero, as at DEPTH_VEL_P 2.0
(measured-bars §129).
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from mongla_control import hold_score as hs                       # noqa: E402
from mongla_control.actuation_model import DSHOT_NEUTRAL, DSHOT_REV_MIN, DSHOT_SPAN  # noqa: E402
from mongla_control.fc import srot_protocol as sp                 # noqa: E402

F = sp.CTRL_TRACE_FIELDS


def code(frac):
    if frac == 0:
        return 0
    mag = round(abs(frac) * DSHOT_SPAN)
    return DSHOT_NEUTRAL + mag if frac > 0 else DSHOT_REV_MIN + mag


def sample(t, buzz=False):
    d = [0.0] * 28
    lo, _ = F['demand']
    for k in range(4):
        d[lo + k] = code(0.10)
    d[lo + 4] = code(0.06 * math.sin(2 * math.pi * 1.7 * t) if buzz else 0.08)
    d[F['mask'][0]] = 0b11111
    d[F['depth'][0]] = 0.30 + 0.004 * math.sin(2 * math.pi * 0.1 * t)
    d[F['depth_output'][0]] = 0.05 + (0.066 * math.sin(2 * math.pi * 1.7 * t) if buzz
                                      else 0.01 * math.sin(2 * math.pi * 0.1 * t))
    d[F['attitude'][0]] = math.radians(0.5)
    return d


def fed(seconds, buzz=False, start=1000.0):
    h = hs.LiveHold()
    for i in range(int(seconds * 20)):
        t = start + i / 20
        h.add(t, sample(t, buzz))
    return h


def passes(s, k):
    return s[k] <= hs.BARS[k]


def test_a_quiet_hold_passes_every_live_bar():
    s = fed(25).score()
    assert all(passes(s, k) for k in hs.LIVE), {k: s[k] for k in hs.LIVE}


def test_the_buzzing_depth_loop_fails_buzz_and_reversals():
    s = fed(25, buzz=True).score()
    assert not passes(s, 'heave_buzz_1_3hz') and not passes(s, 'reversals_per_s')
    assert s['per_output'][5][1] > 3.0


def test_no_score_before_ten_seconds_of_trace():
    assert fed(8).score() is None


def test_the_window_keeps_only_the_last_twenty_seconds():
    h = fed(60)
    assert hs.WINDOW_S - 0.1 <= h.score()['span_s'] <= hs.WINDOW_S


def test_a_board_reboot_starts_a_new_window():
    h = fed(25)
    h.add(5.0, sample(5.0))                  # the board clock went back
    assert h.score() is None and h._q[-1][0] == 5.0


def test_a_repeat_sample_is_dropped_not_counted():
    h = fed(12)
    n = len(h._q)
    h.add(h._q[-1][0], sample(0))
    assert len(h._q) == n


def test_the_review_reads_the_same_bars_and_maths():
    import importlib.util
    tool = Path(__file__).resolve().parents[3] / 'tools' / 'pool' / 'srot_replay.py'
    spec = importlib.util.spec_from_file_location('srot_replay_bars', tool)
    rp = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(rp)
    assert rp.REVIEW_BARS is hs.BARS
    assert rp.band_share is hs.band_share and rp.reversals_per_s is hs.reversals_per_s
