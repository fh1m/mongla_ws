"""`/mongla/hold_score`: the manager scores the board's live CTRL_TRACE once a second.

Driven through the real `hold_score_tick` with the trace queued as the reader thread
queues it. Absent trace says so (never a zero score); a dive is not scored with the
deck before it; NAV_TIMING parts on the same msgid are not trace.
"""
import json
import math
import sys
import time
from collections import deque
from pathlib import Path
from types import SimpleNamespace as NS

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'mongla_control'))
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'mongla_control' / 'test'))

from mongla_control.fc import srot_protocol as sp      # noqa: E402
from mongla_control.hold_score import LiveHold         # noqa: E402
from test_hold_score import sample                     # noqa: E402

from mongla_manager.node_telemetry import TelemetryMixin  # noqa: E402


def _tick():
    return TelemetryMixin.hold_score_tick


class _Pub:
    def __init__(self):
        self.out = []

    def publish(self, m):
        self.out.append(json.loads(m.data))


def _node(armed=True):
    return NS(fc=NS(is_armed=lambda: armed), _trace_q=deque(), _live_hold=LiveHold(),
              _hold_armed=None, hold_score_publisher=_Pub(), _String=lambda data: NS(data=data))


def _trace(t, data=None, array_id=sp.CTRL_TRACE_ARRAY_ID):
    return NS(array_id=array_id, time_usec=int(t * 1e6), data=data or sample(t))


def test_no_trace_says_so_and_scores_nothing():
    n = _node()
    _tick()(n)
    out = n.hold_score_publisher.out[-1]
    assert out['trace'] is False and 'CTRL_TRACE 1' in out['why'] and 'values' not in out


def test_a_live_trace_is_scored_against_the_bars():
    n = _node()
    for i in range(300):
        n._trace_q.append(_trace(1000 + i / 20))
    _tick()(n)
    out = n.hold_score_publisher.out[-1]
    assert out['trace'] and out['armed'] and out['span_s'] >= 10
    assert out['values']['depth_sd_m'] <= out['bars']['depth_sd_m']
    assert set(out['per_output']) == {'1', '2', '3', '4', '5'}


def test_arming_restarts_the_window():
    n = _node(armed=False)
    for i in range(300):
        n._trace_q.append(_trace(1000 + i / 20))
    _tick()(n)
    n.fc.is_armed = lambda: True
    _tick()(n)
    out = n.hold_score_publisher.out[-1]
    assert 'values' not in out and out.get('why', '').startswith('collecting')


def test_nav_timing_on_the_same_msgid_is_not_trace():
    n = _node()
    for i in range(300):
        n._trace_q.append(_trace(1000 + i / 20, data=[1.0] * 58, array_id=sp.NAV_TIMING_ARRAY_ID))
    _tick()(n)
    assert n.hold_score_publisher.out[-1]['trace'] is False


def test_a_nan_measure_is_null_not_a_crash():
    n = _node()
    for i in range(300):
        d = sample(1000 + i / 20)
        d[sp.CTRL_TRACE_FIELDS['depth_output'][0]] = math.nan
        n._trace_q.append(_trace(1000 + i / 20, data=d))
    _tick()(n)
    assert n.hold_score_publisher.out[-1]['values']['heave_buzz_1_3hz'] is None
    assert time.monotonic() > 0
