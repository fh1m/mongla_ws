"""bringup_check grades the ICM-42605 the way the build uses it.

A build with SROT_ICM_CONTROL flies on the ICM: it sends ICM_CTRL (its control
attitude is fresh) and ICM_REF (fresh and not coasting on holdover), and
`arming.cpp` refuses to arm with "ICM attitude unavailable" when it is stale. A
build with SROT_ICM42605 alone sends the sensor's diagnostics and flies on the
BNO08x. A build without either sends no ICM name at all.
"""
from mongla_manager.bringup_board import _icm_verdict
from mongla_manager.bringup_grade import FAIL, PASS, WARN


def test_a_build_without_the_icm_says_so_and_does_not_gate():
    level, title, why = _icm_verdict({})
    assert level == WARN and 'BNO08x' in why


def test_control_on_a_fresh_icm_passes():
    level, title, why = _icm_verdict({'ICM_OK': 1.0, 'ICM_CTRL': 1.0, 'ICM_REF': 1.0})
    assert level == PASS and 'control' in why


def test_control_on_a_stale_icm_fails_in_the_boards_words():
    for named in ({'ICM_OK': 1.0, 'ICM_CTRL': 0.0, 'ICM_REF': 0.0},
                  {'ICM_OK': 0.0, 'ICM_CTRL': 1.0, 'ICM_REF': 1.0},
                  {'ICM_OK': 1.0, 'ICM_CTRL': 1.0, 'ICM_REF': 0.0}):
        level, title, why = _icm_verdict(named)
        assert level == FAIL, named
        assert 'ICM attitude unavailable' in why or 'holdover' in why


def test_diagnostics_only_follows_freshness():
    assert _icm_verdict({'ICM_OK': 1.0})[0] == PASS
    assert _icm_verdict({'ICM_OK': 0.0})[0] == WARN


def test_a_nan_is_not_a_one():
    assert _icm_verdict({'ICM_OK': float('nan'), 'ICM_CTRL': 1.0, 'ICM_REF': 1.0})[0] == FAIL
