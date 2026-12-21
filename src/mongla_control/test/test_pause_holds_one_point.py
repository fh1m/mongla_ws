"""A pause says whether one flow-held point lasted all of it (srot #225).

The board's timed hold can lose the point on flow, keep depth and heading
and still end on time; a re-taken point is a new origin. The result must say
which, from PH_V / PH_STAT, and `require_xy` must fail anything less.
"""
import types

from mongla_control.fc import srot_protocol as sp
from mongla_control.fc.srot_uplink import SrotUplink
from mongla_control.mongla import xy_held


def _r(anchor=1, reacq=0, state='holding', loss='none', sigma=0.01, capture=0.0, kind='hold_move'):
    return {'anchor': anchor, 'reacquisitions': reacq, 'state': state, 'loss': loss,
            'sigma_m': sigma, 'capture_board_s': capture, 'age_s': 0.0, 'kind': kind}


def _span(n, step=0.1, camera=0.12, t0=0.0, **kw):
    """n reports every `step` s; each carries the newest camera capture, which
    arrives every `camera` s (the board's clock, here offset 1000 s)."""
    return [(t0 + i * step, _r(capture=1000.0 + camera * int((t0 + i * step) / camera), **kw))
            for i in range(n)]


def test_one_anchor_throughout_is_held():
    held, why = xy_held(_span(51), 5.0)
    assert held, why


def test_a_retaken_point_is_not_held():
    reports = _span(25) + [(2.5 + i * 0.1, _r(anchor=2, reacq=1, loss='uncertainty'))
                           for i in range(26)]
    held, why = xy_held(reports, 5.0)
    assert not held and 'uncertainty' in why


def test_no_flow_inside_the_pause_is_not_held():
    reports = _span(51)
    reports[20] = (2.0, _r(state='no_flow'))
    assert not xy_held(reports, 5.0)[0]


def test_a_silent_stretch_is_not_held():
    reports = _span(20) + [(4.0 + i * 0.1, _r()) for i in range(11)]
    assert not xy_held(reports, 5.0)[0]


def test_reports_that_stop_early_are_not_held():
    assert not xy_held(_span(20), 5.0)[0]


def test_no_reports_is_depth_and_heading_only():
    held, why = xy_held([], 5.0)
    assert not held and 'depth and heading' in why


class _Uplink(SrotUplink):
    def __init__(self, named):
        self._named = named

    def _named_value(self, name, max_age_s=None):
        return self._named.get(name)


def _ph(anchor, reacq, sigma, capture_us=1_000_000):
    return types.SimpleNamespace(name=sp.HOLD_REPORT_NAME.encode(), x=anchor, y=reacq,
                                 z=sigma, time_usec=capture_us)


def test_ph_v_and_ph_stat_decode_by_name():
    # kind 2 (hold move) + 4 * state 1 (holding) + 16 * loss 4 (uncertainty)
    up = _Uplink({sp.HOLD_STATUS_NAME: 2 + 4 * 1 + 16 * 4})
    up.note_board_velocity(_ph(3, 2, 0.021))
    hr = up.hold_report()
    assert (hr['anchor'], hr['reacquisitions']) == (3, 2)
    assert (hr['kind'], hr['state'], hr['loss']) == ('hold_move', 'holding', 'uncertainty')
    assert abs(hr['sigma_m'] - 0.021) < 1e-9 and hr['capture_board_s'] == 1.0
    assert len(up.hold_reports_since(0.0)) == 1


def test_an_absent_status_is_unknown_not_holding():
    up = _Uplink({})
    up.note_board_velocity(_ph(1, 0, 0.01))
    hr = up.hold_report()
    assert hr['state'] == 'unknown'
    assert not xy_held([(0.0, hr)], 0.0)[0]


def test_a_negative_or_nan_report_is_dropped():
    up = _Uplink({})
    up.note_board_velocity(_ph(float('nan'), 0, 0.01))
    up.note_board_velocity(_ph(1, -1, 0.01))
    assert up.hold_report() is None


def test_the_board_velocity_still_decodes_beside_it():
    up = _Uplink({})
    up.note_board_velocity(_ph(1, 0, 0.01))
    up.note_board_velocity(types.SimpleNamespace(name=b'VM_V', x=0.1, y=0.0, z=0.02,
                                                 time_usec=2_000_000))
    assert up.board_velocity()['vx'] == 0.1 and up.hold_report()['anchor'] == 1



def test_a_frozen_camera_capture_is_not_held():
    """#811: report ticks with the same capture are not camera corrections."""
    frozen = [(i * 0.1, _r(capture=1000.0)) for i in range(31)]
    held, why = xy_held(frozen, 3.0)
    assert not held and 'camera captures' in why


def test_the_pilot_s_hold_or_an_unknown_kind_is_not_the_pause():
    assert not xy_held(_span(31, kind='pos_hold'), 3.0)[0]
    assert not xy_held(_span(31, kind='unknown'), 3.0)[0]


def test_a_slower_camera_than_the_reports_still_holds():
    held, why = xy_held(_span(31, camera=1 / 7.5), 3.0)
    assert held, why


def test_a_camera_stall_inside_the_pause_is_not_held():
    reports = _span(31)
    for i in range(10, 16):                       # 0.6 s with the same capture
        reports[i] = (reports[i][0], dict(reports[i][1], capture_board_s=reports[9][1]['capture_board_s']))
    held, why = xy_held(reports, 3.0)
    assert not held and 'none for' in why


def test_a_capture_time_going_back_is_not_held():
    reports = _span(31)
    reports[20] = (reports[20][0], dict(reports[20][1], capture_board_s=999.0))
    assert not xy_held(reports, 3.0)[0]
