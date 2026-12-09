"""bringup_check reads the thruster link the way the board's own arm gate does.

Rev 19-20 arm only when the Pico reports link protocol 3 (`arming.cpp`: "Pico
firmware update needed"), so a board that will refuse to arm says so here first,
with the number. ESC_WARN is a mask of outputs whose ESC flags a warning.
"""
from mongla_manager.bringup_board import _esc_warning_verdict, _pico_verdict
from mongla_manager.bringup_grade import FAIL, PASS, WARN
from mongla_control.fc import srot_protocol as sp


def test_a_current_pico_passes_with_its_identity():
    level, title, why = _pico_verdict({'PIC_SCHEMA': 1.0, 'PIC_PROTO': float(sp.PICO_PROTOCOL_REV),
                                       'PIC_TARGET': 2.0, 'PIC_BACKND': 1.0})
    assert level == PASS and f'protocol {sp.PICO_PROTOCOL_REV}' in why


def test_an_old_pico_fails_with_the_boards_own_words():
    level, title, why = _pico_verdict({'PIC_SCHEMA': 1.0, 'PIC_PROTO': 2.0})
    assert level == FAIL and 'Pico firmware update needed' in why and '2' in why


def test_no_identity_is_not_a_pass():
    for named in ({}, {'PIC_SCHEMA': 0.0}):
        level, title, why = _pico_verdict(named)
        assert level == FAIL and 'no Pico identity' in why


def test_esc_warnings_name_the_outputs():
    assert _esc_warning_verdict(0.0)[0] == PASS
    level, title, why = _esc_warning_verdict(float(0b0010010))
    assert level == WARN and 'M2' in why and 'M5' in why and 'M1' not in why


def test_an_unknown_esc_state_is_absent_not_zero():
    level, title, why = _esc_warning_verdict(None)
    assert level == WARN and 'not seen' in title
    assert _esc_warning_verdict(float('nan'))[0] == WARN
