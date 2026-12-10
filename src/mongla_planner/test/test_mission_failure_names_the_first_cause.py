"""A stage that fails, then fails to surface, reports BOTH, the first cause first.

Found in the water-day rehearsal against the fake board: wet_verbs and
out_and_back raised before their first move, their `finally: surface()` raised
too, and the log said only that the surface timed out.
"""
from mongla_planner.mission import failure_chain


def _stage():
    try:
        raise RuntimeError('set_depth 0.5 m refused: arm first')
    finally:
        raise RuntimeError('surface: still at -0.50 m after 60 s')


def test_the_first_cause_is_reported_before_the_surface():
    try:
        _stage()
    except RuntimeError as exc:
        text = failure_chain(exc)
    assert text.index('arm first') < text.index('surface: still'), text


def test_a_single_error_is_itself():
    assert failure_chain(ValueError('x')) == 'ValueError: x'


def test_a_cycle_ends():
    a, b = ValueError('a'), ValueError('b')
    a.__context__, b.__context__ = b, a
    assert failure_chain(a).count('ValueError') == 2
