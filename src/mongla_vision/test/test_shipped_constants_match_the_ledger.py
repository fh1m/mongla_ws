"""A shipped constant and the measurement behind it, compared mechanically.

The defect this closes, and it is the expensive one. `measured-bars.md`
holds 104 entries and is the reason anything here is believable. Nothing read
it. Tests checked that the SITE quoted the ledger correctly and that docs did
not go stale — but no test compared a **number in the code** against the
**number the ledger recorded for it**.

So `approach.py` shipped `BAND_LO = 0.25, BAND_HI = 0.45` citing section 23,
while section 23 measured a different quantity entirely (sqrt-area in pixels,
not fraction of frame height) and never stated those numbers. A citation
pointing at a real section, wrapped around an invented value, passed every
check we had for weeks. Re-measured, the peak sat at 0.45-0.60 for `gate` and
0.80-1.20 for `repair`: the shipped band matched **no class**, and for one of
them it would have commanded BACK OFF from the best view the detector gets.

The rule this makes executable is the repo's own: *one truth, two copies is
the bug -- make one read the other, or have a test compare them.* A constant
and its ledger entry are two copies. This is the comparison.

How to add one. Put the constant in `LEDGER_BOUND` with the exact digits the
ledger states. The test then fails if either side moves without the other --
in BOTH directions, which is the point: a constant retuned without re-measuring
is as much a defect as a ledger that drifts from the code.

It is opt-in and that is deliberate. Retro-fitting 104 entries would be
busywork and most constants are not ledger-bound. A number earns a row here
when getting it wrong costs a run.
"""
from __future__ import annotations

import importlib
import pathlib
import re

import pytest

_LEDGER = (pathlib.Path(__file__).resolve().parents[3]
           / '.claude' / 'context' / 'measured-bars.md')

# module path -> attribute -> (expected value, a string the ledger must contain
# near it, and why the number is what it is).
LEDGER_BOUND = {
    'mongla_localization.localization_publish': {
        'ODOM_MAX_AGE_S': (0.5, '105.76 ms',
                            's; five periods of the localiser\'s 10 Hz timer, '
                            'whose worst gap under the vision graph was 105.76 ms'),
    },
    'mongla_vision.tracking.follower': {
        'MIN_PATCH_STD': (2.0, '86.7',
                          'grey levels; at this bar a refusal is right 86.7 % '
                          'of the time for a 19.4 % refusal rate'),
    },
    'mongla_vision.tracking.lock_state': {
        'DISAGREE_PX': (64.0, None,
                        'px between the two carried rungs before authority is '
                        'cut; generous on purpose so ordinary parallax does '
                        'not trip it'),
    },
    'mongla_vision.flow.flow_constants': {
        'FLOW_SCALE_SIGMA_FRAC': (0.036, '1.09 cm on 30 cm — 3.6 %',
                                  'worst of three taped slides; the scale '
                                  'term of the published flow sigma (#23)'),
        'FLOW_UNCALIBRATED_SCALE_SIGMA_FRAC': (0.0308, '3.08 % axis asymmetry',
                                               'the uncalibrated state, measured '
                                               'on the downward camera; added '
                                               'only under allow_uncalibrated (#80)'),
        'FLOW_TD_MEASURED_S': (-0.0134, 'td = -13.4 ms',
                               'camera<->gyro offset the online estimator '
                               'starts from, in the flight camera mode'),
        '_GYRO_GAIN_X_DEFAULT': (-1.102, 'fitted, -1.102 / -1.024',
                                 'de-rotation roll gain fitted on the rig (107)'),
        '_GYRO_GAIN_Y_DEFAULT': (-1.024, 'fitted, -1.102 / -1.024',
                                 'de-rotation pitch gain fitted on the rig (107)'),
        'FLOW_ROT_RESIDUAL_CALIBRATED': (0.10, '575.7 → 57.1 mm/s',
                                         'rotation left after a calibrated '
                                         'de-rotation gain (#23)'),
    },
    'mongla_vision.flow.scale_check': {
        'DISAGREE_FRAC': (0.20, None,
                          'the grating and barometric heights may differ by '
                          'this much before it is a fault'),
    },
    # §69: two owner decisions and one derived wait, each with its reason.
    'mongla_runtime.launch_respawn': {
        'MAX_RESTARTS': (3, '**3** restarts',
                         'owner decision: rides out a transient, stops '
                         'hiding a real fault'),
        'DELAY_S': (2.0, '**2 s**', 'owner decision: a device settles'),
    },
    'mongla_vision.cameras.reopen': {
        'LOST_AFTER_S': (3.0, '**3 s**',
                         'a reappeared device waits this long before it is '
                         'opened; a replugged Fantech opened first try'),
    },
    'mongla_manager.srot_connect': {
        'BARO_JITTER_MBAR': (15.0, '**max 11.68 mbar**',
                             'mbar peak-to-peak over the 6 s host window; a healthy '
                             'Bar30 at OSR 256 reached 11.68'),
    },
    'mongla_planner.dsl_position': {
        'UNCALIBRATED_BEARING_SIGMA_DEG': (1.264, '**+1.264°**',
                                           'principal-point aiming bias a fix '
                                           'carries before CameraInfo (B-108)'),
    },
}


# attr -> the ledger section (its `## N.` number) that holds the measurement.
# The needle is looked for in that section only, heading included: found
# anywhere else in the file it proves nothing about this constant (issue #327).
SECTION = {
    'ODOM_MAX_AGE_S': 91, 'MIN_PATCH_STD': 58, 'FLOW_SCALE_SIGMA_FRAC': 13,
    'FLOW_UNCALIBRATED_SCALE_SIGMA_FRAC': 17, 'FLOW_TD_MEASURED_S': 108,
    '_GYRO_GAIN_X_DEFAULT': 107, '_GYRO_GAIN_Y_DEFAULT': 107,
    'FLOW_ROT_RESIDUAL_CALIBRATED': 12, 'MAX_RESTARTS': 69, 'DELAY_S': 69,
    'LOST_AFTER_S': 69, 'UNCALIBRATED_BEARING_SIGMA_DEG': 17,
    'BARO_JITTER_MBAR': 117,
}


def _section(text: str, number: int) -> str:
    """Section `## <number>.` of the ledger, heading through to the next `## `."""
    found = re.search(rf'(?ms)^## {number}\. .*?(?=^## |\Z)', text)
    assert found, f'measured-bars.md has no section ## {number}.'
    return found.group(0)


def _ledger_text():
    if not _LEDGER.is_file():
        pytest.skip(f'ledger not found at {_LEDGER}')
    return _LEDGER.read_text(encoding='utf-8')


@pytest.mark.parametrize('mod,attr', [(m, a) for m, d in LEDGER_BOUND.items()
                                      for a in d])
def test_the_shipped_value_is_the_one_in_the_register(mod, attr):
    """Both directions. A constant retuned without re-measuring is as much a
    defect as a ledger that drifted from the code -- this cannot tell which
    side moved, and says so rather than guessing."""
    want, _needle, why = LEDGER_BOUND[mod][attr]
    got = getattr(importlib.import_module(mod), attr)
    assert got == want, (
        f'{mod}.{attr} is {got!r}, the register says {want!r}.\n'
        f'  what the number means: {why}\n'
        f'  ONE OF THE TWO MOVED. If the code is right, re-measure and update '
        f'measured-bars.md AND this row together. If the code drifted, put it '
        f'back. Do not update this row alone -- that is the check.')


@pytest.mark.parametrize('mod,attr', [(m, a) for m, d in LEDGER_BOUND.items()
                                      for a in d
                                      if LEDGER_BOUND[m][a][1] is not None])
def test_the_ledger_still_states_the_number(mod, attr):
    """A value can match a row here and still have no measurement behind it
    -- which is exactly how the approach band survived. Check the LEDGER
    itself still contains the digits, so deleting the entry breaks the build
    rather than quietly orphaning the constant."""
    _want, needle, _why = LEDGER_BOUND[mod][attr]
    assert attr in SECTION, f'{mod}.{attr} cites the ledger but names no section'
    text = _section(_ledger_text(), SECTION[attr])
    assert needle in text, (
        f'{mod}.{attr} claims a measurement but "{needle}" is no longer in '
        f'measured-bars.md section {SECTION[attr]}. Either the entry was deleted or renumbered, or '
        f'the constant is now unsupported -- and an unsupported constant in '
        f'the detection path is the defect this file exists for.')


def test_every_bound_module_actually_imports():
    """A row pointing at a module that moved is a check that silently stops
    checking."""
    for mod in LEDGER_BOUND:
        importlib.import_module(mod)


def test_the_register_is_not_empty_and_names_its_reasons():
    """A guard that has been emptied is worse than no guard: it still shows
    green. Every row must carry a reason, so nobody adds a bare number."""
    assert LEDGER_BOUND, 'the register was emptied'
    for mod, entries in LEDGER_BOUND.items():
        for attr, (_v, _n, why) in entries.items():
            assert why and len(why) > 20, f'{mod}.{attr} has no stated reason'


def test_a_needle_found_only_in_another_section_does_not_count():
    """Issue #327: the needle was searched in the whole file, so moving the
    measurement left the check green wherever the wording recurred."""
    text = '## 1. One\nthe number 42 ms\n## 2. Two\nnothing here\n'
    assert '42 ms' in _section(text, 1)
    assert '42 ms' not in _section(text, 2)
