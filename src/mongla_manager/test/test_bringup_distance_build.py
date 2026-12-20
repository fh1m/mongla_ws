"""bringup_check names a board flashed without the measured-distance profile."""

from mongla_manager.bringup_board import FAIL, PASS, WARN, _distance_build_verdict


def test_a_build_without_vm_stat_is_named():
    level, title, why = _distance_build_verdict({'GAIN': 1.0})
    assert level == WARN and 'SROT_FUSED_DISTANCE' in why


def test_a_build_with_vm_stat_passes():
    level, _, why = _distance_build_verdict({'VM_STAT': 65.0})
    assert level == PASS and '65' in why
    assert level != FAIL
