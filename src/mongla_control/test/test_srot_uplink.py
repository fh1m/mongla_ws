"""The vision uplink's wire contract: the class map and the timeout ladder.

Both were declared and unasserted. The class map because our two senders
disagreed about what `target_num` means, and the ladder because it is a
cross-repo contract written in prose in `VISION_API.md` and checked nowhere --
one edit breaks "authority reaches zero before loss is declared", which is what
makes a dropout a glide rather than a lurch.
"""
import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from mongla_control.fc import srot_protocol as sp     # noqa: E402
from mongla_control.fc.srot_fc import SrotFC          # noqa: E402


class _Mav:
    def __init__(self):
        self.sent = []

    def __getattr__(self, name):
        if name.startswith('_'):
            raise AttributeError(name)

        def _send(*a, **k):
            self.sent.append((name, a, k))
        return _send


class _Master:
    def __init__(self):
        self.mav = _Mav()
        self.messages = {}


class _Bearing:
    def __init__(self, ax=0.1, ay=0.05, sx=0.2, sy=0.1):
        self.angle_x, self.angle_y = ax, ay
        self.size_x, self.size_y = sx, sy


def _send(**kw):
    fc = SrotFC(_Master(), log=None)
    fc.send_landing_target(_Bearing(), **kw)
    sent = [a for n, a, _ in fc.master.mav.sent if n == 'landing_target_send']
    return sent[-1] if sent else None


# --------------------------------------------------------------------------- #
#  The class map
# --------------------------------------------------------------------------- #
def test_zero_is_reserved_for_unspecified():
    """An unconfigured sender must read as "unassigned", not as whichever class
    happens to be numbered first."""
    assert sp.UPLINK_CLASS_UNSPECIFIED == 0
    assert 0 not in sp.UPLINK_CLASSES.values()


def test_the_map_is_injective():
    """Two classes sharing a number is the same defect as inserting one: the
    board cannot tell them apart and nothing errors."""
    nums = list(sp.UPLINK_CLASSES.values())
    assert len(nums) == len(set(nums))


def test_ids_are_contiguous_from_one_so_an_append_is_obvious():
    assert sorted(sp.UPLINK_CLASSES.values()) == list(
        range(1, sp.UPLINK_CLASS_MAX + 1))


def test_lookup_is_case_insensitive():
    """Detector labels and mission strings have drifted in case before."""
    assert sp.uplink_class_num('GATE') == sp.uplink_class_num('gate')
    assert sp.uplink_class_num('  Red_Pipe ') == sp.UPLINK_CLASSES['red_pipe']


def test_an_unmapped_class_sends_UNSPECIFIED_rather_than_raising():
    """The bearing is still correct and still useful. Refusing to uplink a
    target because nobody has assigned it a number yet would be a worse failure
    than an unlabelled one."""
    assert sp.uplink_class_num('a_class_nobody_registered') == 0
    assert sp.uplink_class_num('') == 0
    assert sp.uplink_class_num(None) == 0


def test_the_classes_a_2026_mission_actually_names_are_present():
    """These are the strings the competition chunks pass to `detected()`. A
    missing one silently degrades to 0 -- correct, but unlabelled."""
    for name in ('gate', 'red_pipe', 'bin', 'torpedo', 'hole', 'flare'):
        assert sp.uplink_class_num(name) > 0, name


# --------------------------------------------------------------------------- #
#  The timeout ladder
# --------------------------------------------------------------------------- #
def test_the_ladder_is_strictly_increasing():
    """THE contract. Each rung must expire strictly before the next so
    authority reaches zero BEFORE loss is declared -- that ordering is what
    makes a detection dropout a glide instead of a lurch. Asserted as the
    ordering rather than as four constants, so a deliberate retune stays legal
    and an edit that inverts two rungs does not."""
    ladder = sp.UPLINK_LADDER
    assert len(ladder) == 4
    for a, b in zip(ladder, ladder[1:]):
        assert a < b, f'{a} must expire before {b}'


def test_the_shipped_values_are_the_ones_the_spec_names():
    assert sp.UPLINK_LADDER == (0.10, 0.40, 0.80, 1.00)


def test_coast_ends_before_loss_is_declared():
    """Stated separately because it is the rung pair that matters: steering on
    a prediction after the target is declared lost is steering at nothing."""
    assert sp.UPLINK_COAST_S < sp.UPLINK_DECLARE_LOST_S


# --------------------------------------------------------------------------- #
#  What actually goes on the wire
# --------------------------------------------------------------------------- #
def test_the_coasted_flag_and_gap_age_reach_the_message():
    """They ride x/y, which the spec leaves undefined and we were sending as
    literal 0.0. Without them the board can only age from ITS OWN receipt time,
    so a coasted target is double-decayed -- roughly 2x too fast."""
    args = _send(coasted=True, gap_age_s=0.35)
    assert args[8] == pytest.approx(1.0)     # x = coasted
    assert args[9] == pytest.approx(0.35)    # y = seconds since a real detection


def test_a_live_target_says_so():
    args = _send(coasted=False, gap_age_s=0.0)
    assert args[8] == pytest.approx(0.0)


def test_a_non_finite_gap_age_becomes_zero_not_NaN():
    """A NaN here reaches a 500 Hz control loop."""
    args = _send(coasted=True, gap_age_s=float('nan'))
    assert math.isfinite(args[9])


def test_a_negative_gap_age_is_clamped():
    """Time since a past event cannot be negative; a clock wobble must not
    become a target that is fresher than fresh."""
    assert _send(gap_age_s=-2.0)[9] == pytest.approx(0.0)


def test_the_class_number_reaches_the_message():
    assert _send(target_num=sp.uplink_class_num('torpedo'))[1] == \
        sp.UPLINK_CLASSES['torpedo']


def test_a_non_finite_bearing_is_dropped_entirely():
    """Unchanged behaviour, re-asserted because the new fields sit next to it."""
    fc = SrotFC(_Master(), log=None)
    b = _Bearing()
    b.angle_x = float('nan')
    fc.send_landing_target(b)
    assert not [n for n, _, _ in fc.master.mav.sent if n == 'landing_target_send']


# --------------------------------------------------------------------------- #
#  The capture instant on the BOARD's clock, so it can de-rotate by its gyro
# --------------------------------------------------------------------------- #
def test_board_capture_time_rides_time_usec_and_z_says_which_clock():
    args = _send(board_capture_s=1234.5678)
    assert args[0] == 1234567800               # microseconds since board boot
    assert args[10] == pytest.approx(sp.UPLINK_TIME_BOARD)


def test_without_a_board_time_the_old_bytes_are_unchanged():
    """A receiver must never read a host wall stamp as board time."""
    for bad in (None, float('nan'), 0.0, -3.0):
        args = _send(board_capture_s=bad)
        assert args[10] == 0.0
        assert args[0] > 1_600_000_000 * 10**6   # host wall clock, microseconds


# --------------------------------------------------------------------------- #
#  Velocity to the board (VISION_SPEED_ESTIMATE, 103)
# --------------------------------------------------------------------------- #
def _speed(*a):
    fc = SrotFC(_Master(), log=None)
    ok = fc.send_speed_estimate(*a)
    sent = [x for n, x, _ in fc.master.mav.sent if n == 'vision_speed_estimate_send']
    return ok, (sent[-1] if sent else None)


def test_speed_estimate_carries_body_velocity_board_time_and_variances():
    ok, args = _speed(0.31, -0.07, 0.0004, 0.0009, 812.25)
    assert ok
    usec, vx, vy, vz, cov = args[0], args[1], args[2], args[3], args[4]
    assert usec == 812250000
    assert (vx, vy, vz) == (pytest.approx(0.31), pytest.approx(-0.07), 0.0)
    assert cov[0] == pytest.approx(0.0004) and cov[4] == pytest.approx(0.0009)
    assert cov[8] == sp.SPEED_Z_UNOBSERVED_VAR   # z unobserved, never a confident 0


def test_velocity_packet_preserves_frd_sign_and_board_capture_clock():
    from io import BytesIO

    dialect = pytest.importorskip('pymavlink.dialects.v20.ardupilotmega')
    wire = BytesIO()
    master = _Master()
    master.mav = dialect.MAVLink(wire, srcSystem=sp.SOURCE_SYSID, srcComponent=sp.SOURCE_COMPID)
    fc = SrotFC(master, log=None)

    assert fc.send_speed_estimate(0.31, -0.07, 0.0004, 0.0009, 812.25)

    payload = wire.getvalue()
    assert payload[0] == 0xfd
    msg, = dialect.MAVLink(None).parse_buffer(payload)
    assert msg.get_msgId() == 103
    assert (msg.get_srcSystem(), msg.get_srcComponent()) == (sp.SOURCE_SYSID, sp.SOURCE_COMPID)
    assert msg.usec == 812250000
    assert (msg.x, msg.y, msg.z) == pytest.approx((0.31, -0.07, 0.0))
    assert msg.covariance[0] == pytest.approx(0.0004)
    assert msg.covariance[4] == pytest.approx(0.0009)
    assert msg.covariance[8] == pytest.approx(sp.SPEED_Z_UNOBSERVED_VAR)


def test_no_board_time_or_bad_numbers_sends_nothing():
    for a in [(0.3, 0.0, 1e-4, 1e-4, None),
              (0.3, 0.0, 1e-4, 1e-4, float('nan')),
              (float('nan'), 0.0, 1e-4, 1e-4, 10.0),
              (0.3, 0.0, 0.0, 1e-4, 10.0),          # zero variance = no data
              (0.3, 0.0, -1.0, 1e-4, 10.0)]:
        ok, args = _speed(*a)
        assert not ok and args is None, a


# --------------------------------------------------------------------------- #
#  Position to the board (VISION_POSITION_ESTIMATE, 102)
# --------------------------------------------------------------------------- #
def _pos(*a):
    fc = SrotFC(_Master(), log=None)
    ok = fc.send_position_estimate(*a)
    sent = [x for n, x, _ in fc.master.mav.sent if n == 'vision_position_estimate_send']
    return ok, (sent[-1] if sent else None)


def _cov6():
    c = [[0.0] * 6 for _ in range(6)]
    for i, v in enumerate((0.04, 0.05, 0.0004, 0.001, 0.002, 0.003)):
        c[i][i] = v
    c[0][1] = c[1][0] = 0.01
    return c


def test_position_estimate_packs_the_upper_triangle_in_the_named_slots():
    ok, args = _pos(1.5, -2.0, 0.9, 0.7, _cov6(), 812.25, 3)
    assert ok
    usec, x, y, z, roll, pitch, yaw, cov, reset = args
    assert usec == 812250000 and (x, y, z) == (1.5, -2.0, 0.9)
    assert (roll, pitch) == (0.0, 0.0), 'the board owns attitude'
    assert yaw == pytest.approx(0.7)
    assert len(cov) == 21
    I = sp.POS_COV_IDX
    assert cov[I['xx']] == 0.04 and cov[I['yy']] == 0.05 and cov[I['xy']] == 0.01
    assert cov[I['zz']] == 0.0004 and cov[I['rr']] == 0.001
    assert cov[I['pp']] == 0.002 and cov[I['yawyaw']] == 0.003
    assert reset == 3


def test_position_estimate_refuses_what_it_cannot_stand_behind():
    bad_cov = _cov6(); bad_cov[0][0] = 0.0
    for a in ((1, 2, 0.5, 0.1, _cov6(), None, 0),
              (float('nan'), 2, 0.5, 0.1, _cov6(), 5.0, 0),
              (1, 2, 0.5, 0.1, bad_cov, 5.0, 0),
              (1, 2, 0.5, 0.1, [[0.0]], 5.0, 0)):
        ok, args = _pos(*a)
        assert not ok and args is None


def test_flow_leaves_as_the_camera_component_and_the_next_frame_does_not():
    """The fused-distance board accepts message 103 only from the camera
    component (srot-control-board#132), so the bytes are what is checked."""
    from io import BytesIO

    dialect = pytest.importorskip('pymavlink.dialects.v20.ardupilotmega')
    wire = BytesIO()
    master = _Master()
    master.mav = dialect.MAVLink(wire, srcSystem=sp.SOURCE_SYSID, srcComponent=sp.SOURCE_COMPID)
    fc = SrotFC(master, log=None)

    assert fc.send_flow_velocity(0.12, -0.03, 4e-6, 9e-6, 812.25)
    assert fc.send_speed_estimate(0.31, -0.07, 0.0004, 0.0009, 812.30)

    flow, ours = dialect.MAVLink(None).parse_buffer(wire.getvalue())
    assert flow.get_msgId() == ours.get_msgId() == 103
    assert flow.get_srcComponent() == sp.FLOW_SOURCE_COMPID == 100
    assert ours.get_srcComponent() == sp.SOURCE_COMPID
    assert flow.usec == 812250000
    assert (flow.x, flow.y) == pytest.approx((0.12, -0.03))
    assert flow.covariance[0] == pytest.approx(4e-6)
    assert flow.covariance[4] == pytest.approx(9e-6)
    assert not fc.send_flow_velocity(0.1, 0.0, 0.0, 1e-6, 812.4)      # no variance
    assert not fc.send_flow_velocity(0.1, 0.0, 1e-6, 1e-6, None)      # no stamp


def test_only_a_board_that_says_flow_cap_ingests_flow():
    from types import SimpleNamespace
    fc = SrotFC(_Master(), log=None)
    assert not fc.ingests_flow()
    fc.note_named_value(SimpleNamespace(name=b'FLOW_CAP\x00\x00', value=0.0))
    assert not fc.ingests_flow()
    fc.note_named_value(SimpleNamespace(name=b'FLOW_CAP\x00\x00', value=1.0))
    assert fc.ingests_flow() and not fc.ingests_velocity()


def test_flow_packet_goes_out_as_the_camera_and_the_next_packet_is_ours_again():
    """The board takes flow only from component 100. Read back off the encoded
    bytes, so a swapped axis, a wrong unit or a component left switched shows."""
    from io import BytesIO

    dialect = pytest.importorskip('pymavlink.dialects.v20.ardupilotmega')
    wire = BytesIO()
    master = _Master()
    master.mav = dialect.MAVLink(wire, srcSystem=sp.SOURCE_SYSID, srcComponent=sp.SOURCE_COMPID)
    fc = SrotFC(master, log=None)
    fc.note_flow_ingest()

    assert fc.send_flow_velocity(0.31, -0.07, 0.0004, 0.0009, 812.25)
    master.mav.heartbeat_send(18, 8, 0, 0, 0)

    flow, beat = dialect.MAVLink(None).parse_buffer(wire.getvalue())
    assert flow.get_msgId() == 103
    assert (flow.get_srcSystem(), flow.get_srcComponent()) == (sp.SOURCE_SYSID, sp.FLOW_SOURCE_COMPID)
    assert flow.usec == 812250000
    assert (flow.x, flow.y, flow.z) == pytest.approx((0.31, -0.07, 0.0))
    assert (flow.covariance[0], flow.covariance[4]) == pytest.approx((0.0004, 0.0009))
    assert beat.get_srcComponent() == sp.SOURCE_COMPID


# --------------------------------------------------------------------------- #
#  #602: what the board did with our velocity, apart from what we sent
# --------------------------------------------------------------------------- #
class _Int:
    """A NAMED_VALUE_INT as the reader thread hands it over."""

    def __init__(self, name, value):
        self.name, self.value = name, value

    def get_type(self):
        return 'NAMED_VALUE_INT'


def _board(monkeypatch):
    clock = [100.0]
    monkeypatch.setattr('mongla_control.fc.srot_uplink.time.monotonic', lambda: clock[0])
    monkeypatch.setattr('mongla_control.fc.srot_fc.time.monotonic', lambda: clock[0])
    fc = SrotFC.__new__(SrotFC)
    fc._named_cache = {}
    return fc, clock


def _report(fc, clock, ok, rej, dt=0.2):
    clock[0] += dt
    fc.note_named_value(_Int(sp.VEL_ACCEPTED_NAME, ok))
    fc.note_named_value(_Int(sp.VEL_REJECTED_NAME, rej))


def test_a_board_that_never_counted_says_nothing(monkeypatch):
    fc, _ = _board(monkeypatch)
    assert fc.board_velocity_verdict() == ''


def test_accepted_samples_rising_read_accepting(monkeypatch):
    fc, clock = _board(monkeypatch)
    for i in range(5):
        _report(fc, clock, 10 + i, 2)
    assert fc.board_velocity_verdict() == 'accepting'


def test_only_rejects_rising_read_REJECTING_with_the_count(monkeypatch):
    fc, clock = _board(monkeypatch)
    for i in range(5):
        _report(fc, clock, 10, 3 + i)
    assert fc.board_velocity_verdict() == 'REJECTING (7 rejected since boot)'


def test_counts_that_stop_moving_are_not_a_working_uplink(monkeypatch):
    fc, clock = _board(monkeypatch)
    _report(fc, clock, 10, 2)
    _report(fc, clock, 11, 2)
    for _ in range(8):
        _report(fc, clock, 11, 2)
    assert fc.board_velocity_verdict() == 'not counting'


def test_a_silent_board_goes_back_to_nothing_not_a_stale_accepting(monkeypatch):
    fc, clock = _board(monkeypatch)
    for i in range(5):
        _report(fc, clock, 10 + i, 2)
    clock[0] += sp.VEL_COUNT_MAX_AGE_S + 0.1
    assert fc.board_velocity_verdict() == ''


def test_a_float_of_the_same_name_is_not_a_count(monkeypatch):
    fc, clock = _board(monkeypatch)

    class _F(_Int):
        def get_type(self):
            return 'NAMED_VALUE_FLOAT'
    for i in range(5):
        clock[0] += 0.2
        fc.note_named_value(_F(sp.VEL_ACCEPTED_NAME, 10 + i))
    assert fc.board_velocity_verdict() == ''


def test_lever_arm_removal_is_omega_cross_r_on_every_axis():
    """Independent of the code: numpy's cross product, all three rates and a
    full 3-D arm, so a swapped row or sign shows."""
    import numpy as np

    from mongla_control.fc.srot_uplink import remove_lever_arm
    arm = (0.21, -0.07, 0.12)
    w = (0.3, -0.4, 0.5)
    cam = np.array([0.15, -0.05, 0.0]) + np.cross(w, arm)
    vx, vy, why = remove_lever_arm(cam[0], cam[1], {'roll_rate': w[0], 'pitch_rate': w[1],
                                                    'yaw_rate': w[2], 'age_s': 0.0}, arm)
    assert why == ''
    assert abs(vx - 0.15) < 1e-12 and abs(vy + 0.05) < 1e-12


def test_lever_arm_refuses_rather_than_guess():
    from mongla_control.fc.srot_uplink import remove_lever_arm
    good = {'roll_rate': 0.0, 'pitch_rate': 0.0, 'yaw_rate': 0.5, 'age_s': 0.0}
    assert remove_lever_arm(0.1, 0.2, None, None) == (0.1, 0.2, 'arm not measured')
    for rates in (None, {}, {**good, 'age_s': 0.2}, {**good, 'age_s': None},
                  {**good, 'yaw_rate': float('nan')}):
        vx, vy, why = remove_lever_arm(0.1, 0.2, rates, (0.25, 0.0, 0.0))
        assert vx is None and vy is None and why


# --------------------------------------------------------------------------- #
#  The board's model velocity (VM_V, VM_STAT; firmware rev 21)
# --------------------------------------------------------------------------- #

class _Vect:
    def __init__(self, name='VM_V', t=5_000_000, x=0.3, y=-0.1, z=0.02):
        self.name, self.time_usec, self.x, self.y, self.z = name, t, x, y, z


class _Named:
    def __init__(self, name, value):
        self.name, self.value = name, value

    def get_type(self):
        return 'NAMED_VALUE_FLOAT'


def test_vm_v_is_decoded_with_its_board_time_and_status():
    fc = SrotFC(_Master(), log=None)
    assert fc.board_velocity() is None                   # nothing streamed: None, not zeros
    fc.note_board_velocity(_Vect())
    bv = fc.board_velocity()
    assert bv['board_s'] == pytest.approx(5.0) and bv['vx'] == pytest.approx(0.3)
    assert bv['vy'] == pytest.approx(-0.1) and bv['sigma'] == pytest.approx(0.02)
    assert bv['carried'] is False and bv['source_x'] == 'unknown'   # no VM_STAT yet
    # source_x rpm (2), source_y coast (4), flags carried + rpm input.
    code = 2 + 8 * 4 + 64 * (sp.VM_FLAG_CARRIED | sp.VM_FLAG_RPM_INPUT)
    fc.note_named_value(_Named('VM_STAT', float(code)))
    bv = fc.board_velocity()
    assert (bv['source_x'], bv['source_y']) == ('rpm', 'coast')
    assert bv['carried'] and bv['rpm_input'] and not bv['reversed']
    # The largest code the board can send decodes without wrapping.
    fc.note_named_value(_Named('VM_STAT', float(4 + 8 * 4 + 64 * 255)))
    bv = fc.board_velocity()
    assert (bv['source_x'], bv['source_y'], bv['reversed']) == ('coast', 'coast', True)


def test_vm_v_refuses_what_is_not_a_measurement():
    fc = SrotFC(_Master(), log=None)
    fc.note_board_velocity(_Vect(name='OTHER'))
    fc.note_board_velocity(_Vect(x=math.nan))
    fc.note_board_velocity(_Vect(z=0.0))
    fc.note_board_velocity(_Vect(t=0))
    assert fc.board_velocity() is None
    fc.note_board_velocity(_Vect())
    got = fc._board_velocity
    fc._board_velocity = got[:4] + (got[4] - 2.0 * sp.BOARD_VELOCITY_MAX_AGE_S,)
    assert fc.board_velocity() is None                   # a stopped stream reads None


def test_vm_c_joins_only_its_own_vm_v():
    """The model's current (srot #232) is this velocity's only on equal board time."""
    fc = SrotFC(_Master(), log=None)
    fc.note_board_velocity(_Vect())
    assert fc.board_velocity()['current'] is None          # no VM_C: None, not zero
    fc.note_board_velocity(_Vect(name='VM_C', x=0.1, y=-0.02, z=0.01))
    bv = fc.board_velocity()
    assert bv['current'] == pytest.approx((0.1, -0.02)) and bv['current_sigma'] == pytest.approx(0.01)
    fc.note_board_velocity(_Vect(t=5_100_000))              # the next VM_V, its VM_C not yet in
    assert fc.board_velocity()['current'] is None
    for bad in (_Vect(name='VM_C', t=5_100_000, x=math.nan), _Vect(name='VM_C', t=5_100_000, z=0.0),
                _Vect(name='VM_C', t=0)):
        fc.note_board_velocity(bad)
    assert fc.board_velocity()['current'] is None


class _Int:
    def __init__(self, name, value):
        self.name, self.value = name, value

    def get_type(self):
        return 'NAMED_VALUE_INT'


def test_accepted_but_not_delivered_is_not_accepting(monkeypatch):
    """srot #230: VEL_DLV says whether control took what the receiver accepted.
    The bench board, 2026-12-21: 150 fresh accepted, 150 delivered. Reports
    arrive at 5 Hz; the clock is driven so 'lately' means what it does live."""
    import mongla_control.fc.srot_uplink as up
    clock = [1000.0]
    monkeypatch.setattr(up.time, 'monotonic', lambda: clock[0])
    fc = SrotFC(_Master(), log=None)

    def report(ok, dlv, rpl=0):
        clock[0] += 0.2
        for name, v in (('VEL_OK', ok), ('VEL_REJ', 0), ('VEL_DLV', dlv), ('VEL_RPL', rpl)):
            fc.note_named_value(_Int(name, v))
    for n in range(1, 8):
        report(10 * n, 10 * n)
    assert fc.board_velocity_verdict() == 'accepting'
    for n in range(8, 16):                       # 1.6 s of accepting, none delivered
        report(10 * n, 70)
    v = fc.board_velocity_verdict()
    assert v.startswith('NOT DELIVERING') and 'accepting' not in v, v
    for n in range(16, 22):
        report(10 * n, 10 * n - 5, rpl=n)
    assert fc.board_velocity_verdict() == 'accepting, some replaced before control took them'


def test_a_board_without_delivery_counts_reads_as_before():
    fc = SrotFC(_Master(), log=None)
    for n in (10, 20):
        fc.note_named_value(_Int('VEL_OK', n)); fc.note_named_value(_Int('VEL_REJ', 0))
    assert fc.board_velocity_verdict() == 'accepting'


class _Rec:
    def __init__(self, data, name='VEL_REC'):
        self.name, self.data = name, data


def test_vel_rec_decodes_exactly_and_names_the_rejections(monkeypatch):
    """srot #234: the bench board's record after one of each cause."""
    import mongla_control.fc.srot_uplink as up
    clock = [500.0]
    monkeypatch.setattr(up.time, 'monotonic', lambda: clock[0])
    fc = SrotFC(_Master(), log=None)
    assert fc.board_velocity_record() is None
    cap = (1 << 40) + 12345
    fc.note_velocity_record(_Rec([1, 4, 4, 0, 2, 4, 2, 2, 6, 59.6, cap >> 24, cap & 0xFFFFFF]))
    r = fc.board_velocity_record()
    assert (r['accepted'], r['delivered'], r['replaced']) == (4, 4, 0)
    assert r['rejected_by'] == {'wrong source': 2, 'not newer': 4, 'future': 2,
                                'expired': 2, 'invalid': 6}
    assert r['capture_board_s'] == pytest.approx(cap * 1e-6, abs=1e-6)
    assert r['receive_age_ms'] == pytest.approx(59.6)
    fc.note_velocity_record(_Rec([2] + [0] * 11))           # a format we do not know
    assert fc.board_velocity_record()['accepted'] == 4
    fc.note_velocity_record(_Rec([1, 0, 0, 0, 0, 0, 0, 0, 0, math.nan, 0, 0]))
    assert fc.board_velocity_record()['receive_age_ms'] is None   # never 0
    # The REJECTING verdict says why.
    fc.note_velocity_record(_Rec([1, 0, 0, 0, 0, 0, 3, 9, 0, math.nan, 0, 0]))
    for n in (1, 2, 3, 4, 5, 6):
        clock[0] += 0.2
        fc.note_named_value(_Int('VEL_OK', 0)); fc.note_named_value(_Int('VEL_REJ', 2 * n))
    v = fc.board_velocity_verdict()
    assert v.startswith('REJECTING') and 'future 3, expired 9' in v and 'invalid' not in v, v
    clock[0] += 10.0
    assert fc.board_velocity_record() is None                  # a stopped record reads None


def test_overlapping_samples_are_inflated_to_the_information_they_hold():
    from mongla_control.fc.srot_uplink import overlap_variance
    from mongla_control.fc import srot_protocol as sp
    floor = sp.VEL_SAMPLE_VAR_FLOOR
    # Below the board's floor: floored first, then four overlapping samples a window.
    assert overlap_variance(1e-8, 0.12, 0.03) == pytest.approx(floor * 4.0)
    # Above it: the sample's own variance, inflated.
    assert overlap_variance(4e-4, 0.12, 0.04) == pytest.approx(4e-4 * 3.0)
    # Non-overlapping, after a gap, or with no previous sample: never deflated.
    assert overlap_variance(4e-4, 0.12, 0.12) == pytest.approx(4e-4)
    assert overlap_variance(4e-4, 0.12, 0.5) == pytest.approx(4e-4)
    assert overlap_variance(4e-4, 0.12, 1e9) == pytest.approx(4e-4)
    # A bad variance is not repaired into a good one.
    assert overlap_variance(0.0, 0.12, 0.03) == 0.0
    assert overlap_variance(-1.0, 0.12, 0.03) == -1.0
    assert math.isnan(overlap_variance(float('nan'), 0.12, 0.03))
    # Information per second is the same at any rate: n samples of var*n.
    for spacing in (0.03, 0.04, 0.06, 0.12):
        per_second = (1 / spacing) / overlap_variance(4e-4, 0.12, spacing)
        assert per_second == pytest.approx((1 / 0.12) / 4e-4)
