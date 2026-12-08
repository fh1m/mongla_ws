"""The board's move phase, typed and fresh, or unknown (#615).

SROT streams MV_STATE, MV_TYPE and MV_PROG every 300 ms while a move runs and
then goes quiet. A phase older than that cadence allows is not the phase now,
so it reads as unknown ('' and NaN), never as the last phase heard. The
terminal COMMAND_ACK stays the only authority on completion.
"""
import math
import time
from types import SimpleNamespace

from mongla_control.fc import srot_protocol as sp
from mongla_control.fc.srot_fc import SrotFC


def _fc(**named):
    fc = SrotFC(SimpleNamespace(messages={}), log=None)
    now = time.monotonic()
    for name, (value, age) in named.items():
        fc._named_cache[name] = (float(value), now - age)
    return fc


def test_a_fresh_report_is_named():
    fc = _fc(MV_STATE=(sp.MV_CRUISE, 0.1), MV_TYPE=(sp.MOVE_FORWARD + 1, 0.1),
             MV_PROG=(0.42, 0.1))
    assert fc.move_report() == ('cruise', 'forward', 0.42)


def test_every_wire_type_reads_back_under_its_own_name():
    for p1 in sp.VALID_MOVE_TYPES:
        assert sp.MV_TYPE_NAMES[p1 + 1], p1
    assert sp.MV_TYPE_NAMES[sp.MOVE_ARC + 1] == 'arc'


def test_a_stale_report_is_unknown_not_the_last_phase():
    old = sp.MOVE_REPORT_MAX_AGE_S + 0.5
    phase, kind, prog = _fc(MV_STATE=(sp.MV_BRAKE, old), MV_TYPE=(1, old),
                            MV_PROG=(0.9, old)).move_report()
    assert (phase, kind) == ('', '') and math.isnan(prog)


def test_never_heard_is_unknown():
    phase, kind, prog = _fc().move_report()
    assert (phase, kind) == ('', '') and math.isnan(prog)


def test_an_unlisted_code_is_named_as_unknown_with_its_number():
    phase, kind, _ = _fc(MV_STATE=(42, 0.1), MV_TYPE=(77, 0.1)).move_report()
    assert phase == 'unknown 42' and kind == 'unknown 77'


def test_the_freshness_bound_covers_the_board_cadence():
    """Three 300 ms ticks may pass before a report is called stale."""
    from mongla_control.fc.srot_fc import NAMED_MAX_AGE_S
    assert 3 * 0.3 <= sp.MOVE_REPORT_MAX_AGE_S < NAMED_MAX_AGE_S
