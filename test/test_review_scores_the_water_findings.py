"""tools/pool/srot_replay.py --review: the 2026-12-18 findings are bars, and each can fail.

A synthetic board log (a real tlog, written and read back through pymavlink, the
live path's decoder) holds an armed span with a CTRL_TRACE stream. The same hold is
built twice: once quiet, as the flown set held it, and once with the heave output
buzzing at 1.7 Hz and a thruster flicking through zero, as it did at DEPTH_VEL_P 2.0
(measured-bars §129). The quiet one passes the new bars and the buzzing one fails
them; a dive that never arrives fails, and one that arrives passes.
"""
import importlib.util
import math
import os
import struct
from pathlib import Path

os.environ['MAVLINK20'] = '1'
from pymavlink.dialects.v20 import common as mavlink  # noqa: E402

TOOL = Path(__file__).resolve().parents[1] / 'tools' / 'pool' / 'srot_replay.py'
spec = importlib.util.spec_from_file_location('srot_replay_review', TOOL)
rp = importlib.util.module_from_spec(spec)
spec.loader.exec_module(rp)
sp = rp.sp

from mongla_control.actuation_model import DSHOT_NEUTRAL, DSHOT_REV_MIN  # noqa: E402

HZ = 20.0


def code(frac):
    """Signed fraction of full DUTY to a bidirectional DShot code; 0 is stopped."""
    if frac == 0:
        return 0
    mag = round(abs(frac) * rp.DSHOT_SPAN)
    return DSHOT_NEUTRAL + mag if frac > 0 else DSHOT_REV_MIN + mag


class _Sink:
    def __init__(self):
        self.buf = b''

    def write(self, b):
        self.buf += b


def write_log(path, dur_s, heave, flick, target, depth):
    """A tlog: heartbeats armed for dur_s with a 20 Hz CTRL_TRACE, then disarmed."""
    sink = _Sink()
    mav = mavlink.MAVLink(sink, srcSystem=1, srcComponent=1)
    out = bytearray()
    t0 = 1_700_000_000.0

    def put(t, msg):
        sink.buf = b''
        mav.send(msg)
        out.extend(struct.pack('>Q', int(t * 1e6)) + sink.buf)

    armed = mavlink.MAV_MODE_FLAG_SAFETY_ARMED
    n = int(dur_s * HZ)
    for i in range(n + 1):
        t = i / HZ
        if i % 20 == 0:
            put(t0 + t, mavlink.MAVLink_heartbeat_message(12, 0, armed, 0, 4, 3))
        data = [0.0] * 58
        lo, _ = sp.CTRL_TRACE_FIELDS['demand']
        for k in range(4):
            data[lo + k] = code(0.10 + 0.02 * math.sin(2 * math.pi * 0.2 * t))
        data[lo + 4] = code(flick(t))
        data[sp.CTRL_TRACE_FIELDS['mask'][0]] = 0b11111
        data[sp.CTRL_TRACE_FIELDS['schema'][0]] = sp.CTRL_TRACE_SCHEMA
        data[sp.CTRL_TRACE_FIELDS['depth'][0]] = depth(t)
        data[sp.CTRL_TRACE_FIELDS['depth_target'][0]] = target(t)
        data[sp.CTRL_TRACE_FIELDS['depth_output'][0]] = heave(t)
        put(t0 + t, mavlink.MAVLink_debug_float_array_message(
            int((t0 + t) * 1e6), b'CTRL_TRACE', sp.CTRL_TRACE_ARRAY_ID, data))
    put(t0 + dur_s + 0.05, mavlink.MAVLink_heartbeat_message(12, 0, 0, 0, 3, 3))
    path.write_bytes(bytes(out))


def review(path, capsys):
    rows = rp.load(str(path))
    failed = rp.report_review(rows, rp._span(rows))
    return failed, capsys.readouterr().out


def line(out, bar):
    return next(x for x in out.splitlines()
                if x.lstrip().startswith(('ok ', 'FAIL ')) and f' {bar} ' in x)


def held(t):
    return 0.20 + 0.003 * math.sin(2 * math.pi * 0.1 * t)


def test_a_quiet_hold_passes_the_buzz_and_reversal_bars(tmp_path, capsys):
    p = tmp_path / 'quiet.tlog'
    write_log(p, 40, heave=lambda t: 0.05 + 0.01 * math.sin(2 * math.pi * 0.1 * t),
              flick=lambda t: 0.08, target=lambda t: 0.20, depth=held)
    _, out = review(p, capsys)
    assert line(out, 'heave_buzz_1_3hz').lstrip().startswith('ok'), out
    assert line(out, 'reversals_per_s').lstrip().startswith('ok'), out
    assert 'dive to 0.20 m arrived' in out, out


def test_the_depth_loop_buzzing_through_the_thrusters_fails_both(tmp_path, capsys):
    p = tmp_path / 'buzz.tlog'
    write_log(p, 40, heave=lambda t: 0.05 + 0.066 * math.sin(2 * math.pi * 1.7 * t),
              flick=lambda t: 0.06 * math.sin(2 * math.pi * 1.7 * t), target=lambda t: 0.20,
              depth=held)
    failed, out = review(p, capsys)
    assert line(out, 'heave_buzz_1_3hz').lstrip().startswith('FAIL'), out
    assert line(out, 'reversals_per_s').lstrip().startswith('FAIL'), out
    assert failed >= 2


def test_a_dive_that_never_arrives_fails(tmp_path, capsys):
    p = tmp_path / 'stuck.tlog'
    write_log(p, 40, heave=lambda t: 0.05, flick=lambda t: 0.08,
              target=lambda t: 0.30, depth=lambda t: 0.20)
    failed, out = review(p, capsys)
    assert 'FAIL dive to 0.30 m never came within 5 cm' in out, out
    assert failed >= 1


def test_band_share_refuses_a_hold_too_short_to_judge():
    assert math.isnan(rp.band_share([0, 0.05, 0.1], [0, 1, 0], 1, 3))
    assert math.isnan(rp.band_share([i / 20 for i in range(100)], [0.1] * 100, 1, 3))
