"""Pin the CARRIED WORK LEDGER's machine-checkable claims against the tree.

WHY. The ledger in `.claude/plans/` is what decides what each round works on.
On 2026-09-07 an audit found **five of its seven "open engineering" items were
already DONE** and still listed as open — `system-harmony.md` was recorded as
"never written" when it had been written a round earlier and is 177 lines long;
the uplink's `coasted` bit and frozen `target_num` map were both shipped; the
return leg had been measured on the vehicle with a null baseline. The round that
read it picked "the next item" and walked straight into finished work.

A stale ledger is worse than no ledger: it is confidently wrong about the one
thing it exists to answer.

So the claims that CAN be checked against the tree are checked here. This cannot
verify "we ran the experiment" — but it can verify every claim of the form "file
X does not exist yet", "symbol Y is referenced nowhere", or "branches differ",
which is where the rot actually happened.

These tests fail when the LEDGER is stale, not when the code is broken. The
fix is to update the ledger.
"""
import re
import subprocess
from pathlib import Path

import pytest

_WS = Path(__file__).resolve().parents[3]
_PLANS = _WS.parent.parent / '.claude' / 'plans'


_MARKER = '### Open engineering, not blocked'


def _ledger() -> str:
    """The plan file that actually CONTAINS the ledger — not the newest one.

    B27. This used to take "the most recently modified plan file". Writing any
    new plan beside the workspace therefore re-pointed the guard at a file with no
    ledger section, every assertion `pytest.skip`ped, and the suite went from
    `3 xfailed, 0 skipped` to `1 xfailed, 5 skipped` with nothing failing and
    nothing warning. The guard silently stopped guarding — and a new plan is
    written precisely when the ledger has gone stale, which is the one condition
    these tests exist to catch. B21's shape one level up: **a check that can
    vanish is worse than one that fails.**

    Selecting by CONTENT is what makes it mtime-proof. When several plans carry a
    ledger the newest of THOSE wins, which is the original intent restricted to
    files that can actually answer the question.
    """
    if not _PLANS.is_dir():
        pytest.skip('no .claude/plans beside this workspace (fresh clone)')
    ledgers = [p for p in _PLANS.glob('*.md')
               if _MARKER in p.read_text(errors='ignore')]
    if not ledgers:
        # FAIL, never skip. If the ledger was renamed, reformatted or deleted,
        # that is a finding about the thing being guarded, not a reason to go
        # quiet -- which is the whole defect this docstring describes.
        raise AssertionError(
            f'no plan file in {_PLANS} contains {_MARKER!r}, so the carried-work '
            f'ledger cannot be checked against the tree. Either the ledger moved '
            f'(point _PLANS/_MARKER at it) or the format changed (update _MARKER). '
            f'Do NOT convert this back into a skip: the guard going quiet is B27.')
    ledgers.sort(key=lambda p: p.stat().st_mtime, reverse=True)
    return ledgers[0].read_text(errors='ignore')


def _section() -> str:
    t = _ledger()
    i = t.find(_MARKER)
    # _ledger() only returns text containing the marker, so this cannot be -1.
    assert i >= 0, 'ledger selection returned a file without the marker'
    j = t.find('### Upstream', i)
    return t[i:j if j > 0 else len(t)]


# --------------------------------------------------------------------------- #
#  Claims of the form "this artifact does not exist yet"
# --------------------------------------------------------------------------- #
def test_ledger_does_not_call_system_harmony_unwritten():
    """It was listed as "never written" while being 177 lines on disk."""
    sec = _section()
    if 'system-harmony' not in sec:
        pytest.skip('ledger no longer mentions system-harmony.md')
    exists = (_WS / '.claude' / 'context' / 'system-harmony.md').is_file()
    claims_unwritten = bool(re.search(
        r'system-harmony[^|\n]*\|[^|\n]*\b(never written|not written|OPEN)\b',
        sec, re.I))
    assert not (exists and claims_unwritten), (
        'system-harmony.md EXISTS but the ledger still calls it unwritten/open')


def test_ledger_does_not_claim_DEPTH_OUT_ARM_LIMIT_still_needs_deleting():
    """r27 item 8 asked for its deletion; it is already gone from src/."""
    sec = _section()
    hits = subprocess.run(['grep', '-rl', 'DEPTH_OUT_ARM_LIMIT', str(_WS / 'src')],
                          capture_output=True, text=True).stdout.split()
    if hits:
        return                      # still present -> the ledger may fairly list it
    assert 'DEPTH_OUT_ARM_LIMIT' not in sec or 'DONE' in sec, (
        'DEPTH_OUT_ARM_LIMIT is already absent from src/ but the ledger still '
        'lists deleting it as outstanding')


# --------------------------------------------------------------------------- #
#  Claims about branch state
# --------------------------------------------------------------------------- #
def test_the_motion_guard_blocker_is_recorded_as_gone():
    """The `main` merge entry named a blocker -- srot missing main's DVL runaway
    guards. Those files are identical now, so the entry must not still cite it
    as the reason the merge is pending."""
    diff = subprocess.run(
        ['git', '-C', str(_WS), 'diff', '--stat', 'main', 'srot', '--',
         'src/arati_control/arati_control/motion_forward.py',
         'src/arati_control/arati_control/motion_lateral.py'],
        capture_output=True, text=True)
    if diff.returncode != 0:
        pytest.skip('git diff unavailable (shallow clone or missing branch)')
    if diff.stdout.strip():
        return                      # they still differ -> the old wording is fair
    sec = _section()
    row = next((ln for ln in sec.splitlines() if 'merge' in ln.lower()), '')
    if not row:
        pytest.skip('ledger no longer tracks the main merge')
    assert 'GONE' in row or 'EMPTY' in row, (
        'the motion files are identical between main and srot, but the ledger '
        f'still presents that difference as the blocker: {row.strip()}')


# --------------------------------------------------------------------------- #
#  The audit itself must stay visible
# --------------------------------------------------------------------------- #
def test_the_section_records_that_it_was_audited():
    """Without the audit note the next reader has no reason to distrust it --
    which is exactly the state that cost a round."""
    sec = _section()
    assert 'AUDITED' in sec, (
        'the ledger section lost its audit note; a reader cannot tell whether '
        'these states were verified against the tree or merely carried forward')
