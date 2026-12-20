"""The 2nd-board thruster kill switch, and why `KILL = 0` is not "clear".

The switch is a rotary knob on the SECOND board: outside its two ON windows the
propulsion battery is physically disconnected and the hull cannot move at all.
Its state crosses to the control board over ESP-NOW, and on link loss the
firmware reports kill=false ON PURPOSE:

    kill = f ? s_kill : false;   // link lost -> don't assert kill (display-only)
                                 //   (fw src/drivers/espnow_link.cpp:49)

That is correct for a display and wrong for anything that gates, because it is
NOT display-only -- it is packed into NAMED_VALUE_FLOAT "KILL" and read by us.
So `KILL = 0` means "power is live" OR "nobody is telling us", and the two must
not collapse.

BATTERY_STATUS instance 1 is the disambiguator, free: the board SUPPRESSES it
rather than zeroing it when the ESP-NOW link is stale, so its presence IS the
link liveness.

OBSERVED LIVE before this fix: a session logged `thruster --` (no instance 1,
so no link) and `KILL clear` in the same status row.
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from mongla_control.fc import srot_protocol as sp          # noqa: E402
from mongla_control.fc.srot_fc import SrotFC               # noqa: E402
import sys as _sys_ct
import pathlib as _pl_ct
_sys_ct.path.insert(0, str(_pl_ct.Path(__file__).resolve().parents[3] / 'tools'))
from code_text import code_of  # noqa: E402  (issue #22)


class _FC(SrotFC):
    """Drives the REAL `telemetry()`. Only its six inputs are stubbed.

    An earlier version of this file reimplemented the tri-state logic in the
    test helper. It passed, and it would have kept passing through any change to
    `telemetry()` -- the "compare what SHIPS, not a parallel implementation"
    trap, which this project has now hit three times (`_srot_drive` grepped for
    a string its own rename preserved; a tracker A/B that measured the bare
    library instead of our wrapper). The production method is called here.
    """

    def __init__(self, *, kill, link_up, fault=None, st=None, inh=None):
        self._kill = kill
        self._link = link_up
        self._fault = fault
        self._st = st
        self._inh = inh

    # -- the six inputs telemetry() actually reads ------------------------- #
    def _vehicle_hb(self):
        return None

    def _cache(self, key):
        return None

    def _baro_healthy(self):
        return False

    def sys_status_leak(self):
        return None

    def get_batteries(self, max_age_s: float = 5.0):
        # Instance 1 present == the ESP-NOW link is alive. The board SUPPRESSES
        # it when stale, which is the whole mechanism under test.
        return {sp.BATTERY_ID_THRUSTER: {'voltage': 15.4, 'current': None}} \
            if self._link else {}

    def _named_value(self, name):
        if name == 'KILL_FAULT':
            return self._fault
        if name == sp.KILL_ST_NAME:
            return self._st
        if name == sp.KILL_INH_NAME:
            return self._inh
        if name != 'KILL':
            return None
        return None if self._kill is None else (1.0 if self._kill else 0.0)


def _kill_of(*, kill, link_up):
    return _FC(kill=kill, link_up=link_up).telemetry().kill_switch


# --------------------------------------------------------------------------- #
#  The three states
# --------------------------------------------------------------------------- #
def test_NO_LINK_is_UNKNOWN_not_CLEAR():
    """The defect, in one line. The board reports kill=false on link loss, so
    without the BATTERY_STATUS cross-check this reads as a live, safe vehicle."""
    assert _kill_of(kill=False, link_up=False) is None
    assert _kill_of(kill=True, link_up=False) is None, \
        'even a stale TRUE must not be asserted -- the board zeroed it already'


def test_LINK_UP_reports_the_real_state():
    assert _kill_of(kill=False, link_up=True) is False
    assert _kill_of(kill=True, link_up=True) is True


def test_link_up_but_KILL_never_seen_is_UNKNOWN():
    """A single-slot NAMED_VALUE_FLOAT that has not arrived is absence, not zero."""
    assert _kill_of(kill=None, link_up=True) is None


def test_the_default_Telemetry_is_UNKNOWN_not_CLEAR():
    """A Telemetry nobody filled in must not claim the hull is powered."""
    from mongla_control.fc.base import Telemetry
    assert Telemetry().kill_switch is None


# --------------------------------------------------------------------------- #
#  The arm gate
# --------------------------------------------------------------------------- #
class _ArmFC(SrotFC):
    def __init__(self, kill, allow_unknown=False):
        self._kill = kill
        self._log = None
        self.allow_unknown_kill_switch = allow_unknown

    def telemetry(self):
        from mongla_control.fc.base import Telemetry
        t = Telemetry()
        t.kill_switch = self._kill
        t.kill_fault = getattr(self, '_fault', None)
        return t


def test_arm_REFUSES_when_power_is_KNOWN_cut():
    ok, why = _ArmFC(True).check_thruster_power()
    assert ok is False
    assert 'CUT' in why and '2nd-board' in why


def test_arm_REFUSES_on_UNKNOWN_by_default():
    """Issue #71, owner decision 2026-11-09. No second-board link means the host
    cannot see the diver's kill, so an untethered vehicle must not arm on it."""
    ok, why = _ArmFC(None).check_thruster_power()
    assert ok is False
    assert 'UNKNOWN' in why and 'allow_unknown_kill_switch' in why


def test_the_bench_override_allows_UNKNOWN():
    ok, why = _ArmFC(None, allow_unknown=True).check_thruster_power()
    assert ok is True and 'OVERRIDDEN' in why


def test_the_override_never_allows_KNOWN_cut():
    assert _ArmFC(True, allow_unknown=True).check_thruster_power()[0] is False


def test_arm_ALLOWS_when_power_is_live():
    assert _ArmFC(False).check_thruster_power()[0] is True


def test_a_RAISING_probe_is_UNKNOWN_and_refuses():
    class _Boom(SrotFC):
        def __init__(self):
            pass

        def telemetry(self):
            raise RuntimeError('link down')

    ok, why = _Boom().check_thruster_power()
    assert ok is False and 'unreadable' in why


def test_the_gate_is_WIRED_INTO_arm():
    """A gate nothing calls is not a gate -- the defect `check_for_reboot()` had."""
    src = code_of(SrotFC.arm)
    assert 'check_thruster_power' in src


# --------------------------------------------------------------------------- #
#  Why it is killed (#615): KILL_FAULT, rev 15 (docs/SECOND_BOARD_FAULTS.md)
# --------------------------------------------------------------------------- #
def _fault_of(fault, *, kill=True, link_up=True):
    return _FC(kill=kill, link_up=link_up, fault=fault).telemetry().kill_fault


def test_kill_fault_is_one_zero_or_unknown():
    assert _fault_of(1.0) is True
    assert _fault_of(0.0) is False
    assert _fault_of(float('nan')) is None, 'NaN is the board saying the link is invalid'
    assert _fault_of(None) is None, 'older firmware never sends it'


def test_no_link_means_no_reason_either():
    assert _fault_of(1.0, link_up=False) is None


def test_the_arm_refusal_names_an_encoder_fault():
    fc = _ArmFC(True)
    fc._fault = True
    ok, why = fc.check_thruster_power()
    assert ok is False and 'encoder fault' in why


def test_the_arm_refusal_without_a_fault_says_so():
    fc = _ArmFC(True)
    fc._fault = False
    ok, why = fc.check_thruster_power()
    assert ok is False and 'not an encoder fault' in why


# --------------------------------------------------------------------------- #
#  The board's own state (srot #219): KILL_ST outlives the power board's link
# --------------------------------------------------------------------------- #
def _tel(**kw):
    return _FC(**kw).telemetry()


def test_underwater_the_ESC_witness_reads_live_not_unseen():
    """2026-12-18: ESP-NOW died 15 cm down, KILL and BATTERY_STATUS 1 went silent, and
    every dive read 'kill state unseen' while the board flew on the ESC witness."""
    t = _tel(kill=None, link_up=False, st=float(sp.KILL_ST_WITNESSED), inh=0.0)
    assert t.kill_switch is False and t.kill_source == 'ESC witness'
    assert t.kill_inhibit is False


def test_KILL_ST_outranks_the_inference_both_ways():
    assert _tel(kill=False, link_up=True, st=float(sp.KILL_ST_CUT)).kill_switch is True
    assert _tel(kill=False, link_up=True, st=float(sp.KILL_ST_UNKNOWN)).kill_switch is None
    t = _tel(kill=False, link_up=True, st=float(sp.KILL_ST_CLEAR))
    assert t.kill_switch is False and t.kill_source == 'power board'


def test_a_board_without_KILL_ST_keeps_the_old_reading():
    t = _tel(kill=False, link_up=True)
    assert t.kill_switch is False and t.kill_source == 'power board'
    assert _tel(kill=None, link_up=False).kill_source is None


def test_a_value_outside_the_four_states_is_ignored():
    for bad in (float('nan'), 4.0, 0.5, -1.0):
        assert _tel(kill=None, link_up=False, st=bad).kill_switch is None, bad


def test_the_inhibit_is_reported():
    assert _tel(kill=None, link_up=False, st=2.0, inh=1.0).kill_inhibit is True
    assert _tel(kill=None, link_up=False).kill_inhibit is None
