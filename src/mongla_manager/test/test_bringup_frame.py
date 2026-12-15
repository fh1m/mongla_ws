"""bringup_check names the thrust allocation the board flies (water gate 0.7).

FRAME_CLASS 0 is Hengla's legacy eight-thruster Dubomini matrix, the only one
a release build flies. FRAME_ACT, the allocation actually in force, is sent in
the first three boot banners only, so a check that connects later cannot see it:
a nonzero FRAME_CLASS is a request, not a confirmed frame.
"""
from mongla_manager.bringup_board import _frame_verdict
from mongla_manager.bringup_grade import FAIL, PASS, WARN


def test_class_zero_is_the_legacy_matrix_and_warns():
    level, title, why = _frame_verdict(0.0, None)
    assert level == WARN and 'eight-thruster' in why and 'FRAME_CLASS 4' in why


def test_a_nonzero_request_without_frame_act_is_unconfirmed():
    level, title, why = _frame_verdict(1.0, None)
    assert level == WARN and 'not confirmed' in why


def test_a_confirmed_frame_is_named():
    level, title, why = _frame_verdict(1.0, 1.0)
    assert 'mongla5' in why


def test_an_unreadable_parameter_is_unknown_not_legacy():
    level, title, why = _frame_verdict(None, None)
    assert level == WARN and 'unknown' in title


def test_the_hull_class_is_mongla_and_says_what_is_unchecked():
    """Frame 4, the owner's numbering with the axial pusher at the stern, is the
    one the vehicle flies (owner, 2026-12-10), and flew in water on 2026-12-14/15.
    Sway direction was never recorded, so the line still says so."""
    level, title, why = _frame_verdict(4.0, 4.0)
    assert level == PASS and '(mongla)' in why and 'sway' in why and 'not yet recorded' in why
    level, title, why = _frame_verdict(4.0, None)
    assert level == WARN and '(mongla)' in why and 'not confirmed' in why


def test_another_confirmed_class_says_it_is_not_the_hull():
    for cls in (1.0, 2.0, 3.0):
        assert 'FRAME_CLASS 4' in _frame_verdict(cls, cls)[2]


def test_frame_three_is_named_as_the_earlier_channel_order():
    """Same seven thrusters, the hull turned end for end and other channels:
    flying it would mix every axis for the wrong outputs."""
    why = _frame_verdict(3.0, 3.0)[2]
    assert 'mongla7' in why and 'channel order' in why


def test_only_the_hull_that_flew_passes():
    """Frame 4, confirmed active, is the allocation the hull flew in water; every
    other class, and frame 4 unconfirmed, stays a warning."""
    for p, a in ((0.0, None), (1.0, None), (1.0, 1.0), (2.0, 2.0), (3.0, None),
                 (3.0, 3.0), (4.0, None), (None, None)):
        assert _frame_verdict(p, a)[0] != PASS
    assert _frame_verdict(4.0, 4.0)[0] == PASS
    assert FAIL                                            # imported for the levels


def test_the_class_numbers_are_the_firmware_enum():
    """FRAME_NAMES restates frames.h; this keeps the two in step."""
    import os
    import re
    from pathlib import Path

    import pytest

    from mongla_manager.bringup_board import FRAME_NAMES
    roots = [os.environ.get('SROT_FW_DIR', '')] + [
        str(p / 'Mongla_others' / 'srot-control-board')
        for p in Path(__file__).resolve().parents]
    hdr = next((Path(r) / 'src' / 'control' / 'frames.h' for r in roots
                if r and (Path(r) / 'src' / 'control' / 'frames.h').is_file()), None)
    if hdr is None:
        pytest.skip('SROT firmware not checked out beside this workspace')
    enum = {int(v): n for n, v in re.findall(r'CLASS_([A-Z0-9_]+)\s*=\s*(\d+)',
                                             hdr.read_text())}
    assert set(enum) == set(FRAME_NAMES), (enum, FRAME_NAMES)
    assert enum[0] == 'LEGACY_VECTORED8'
    assert FRAME_NAMES[1].upper() == enum[1]
    assert FRAME_NAMES[2].upper() == enum[2]
    assert FRAME_NAMES[3].upper() == enum[3]
    assert FRAME_NAMES[4].upper() == enum[4]
