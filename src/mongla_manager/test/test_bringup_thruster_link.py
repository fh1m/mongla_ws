"""bringup_check reads the thruster link the way the board's own arm gate does.

Rev 19-20 arm only when the Pico reports link protocol 3 (`arming.cpp`: "Pico
firmware update needed"), so a board that will refuse to arm says so here first,
with the number. ESC_WARN is a mask of outputs whose ESC flags a warning.
"""
from mongla_manager.bringup_board import (
    _esc_reply_verdict, _esc_warning_verdict, _pico_verdict)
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


def _replies(**over):
    """Kutum, 2026-12-14: seven controllers answering on a 2 kHz poll."""
    named = {'FRAME_ACT': 4.0, 'KILL': 0.0, 'ESC_PRES': 127.0}
    for n in range(1, 9):
        fitted = n <= 7
        named.update({f'ESC_ERPM{n}': 1992.0 if fitted else 0.0, f'ESC_EDT{n}': 4.0 if fitted else 0.0,
                      f'ESC_CRC{n}': 0.0, f'ESC_NONE{n}': 0.0 if fitted else 1996.0})
    named.update(over)
    return named


def test_seven_answering_controllers_pass_and_the_empty_eighth_is_not_a_fault():
    level, title, why = _esc_reply_verdict(_replies())
    assert level == PASS and 'M7' in why


def test_a_silent_controller_fails_although_esc_pres_still_claims_it():
    """As measured with M1 dead: ESC_PRES 127, and arm answered "expected ESC absent"."""
    level, title, why = _esc_reply_verdict(_replies(ESC_ERPM1=0.0, ESC_EDT1=0.0, ESC_NONE1=1997.0))
    assert level == FAIL and 'M1' in title and 'M2' not in title and 'will not arm' in why


def test_a_controller_losing_replies_is_named():
    """The first sign of the same fault: 109 of 2000 missed while the hull was tilted."""
    level, title, why = _esc_reply_verdict(_replies(ESC_ERPM1=1887.0, ESC_NONE1=109.0))
    assert level == WARN and 'M1 109 of 2000' in why


def test_a_cut_kill_switch_and_missing_counts_are_not_graded_as_dead_or_healthy():
    dead = {f'ESC_{k}{n}': v for n in range(1, 8) for k, v in (('ERPM', 0.0), ('EDT', 0.0), ('NONE', 1996.0))}
    assert _esc_reply_verdict(_replies(KILL=1.0, **dead))[0] == WARN
    assert _esc_reply_verdict({'FRAME_ACT': 4.0})[0] == WARN
    assert _esc_reply_verdict({})[0] == WARN
