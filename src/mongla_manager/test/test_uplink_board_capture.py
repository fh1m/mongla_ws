"""The uplink's capture instant on the board clock: right when the clock map
is good, and absent -- never guessed -- when it is not."""
import time
from types import SimpleNamespace

from mongla_manager.auv_manager_node import AUVManagerNode


BOOT = time.time() - 1000.0              # the board booted 1000 s ago


class _Clock:
    def to_board(self, host_s):
        return host_s - BOOT


def _node(ok=True):
    n = AUVManagerNode.__new__(AUVManagerNode)
    n._imu_clock_ok = ok
    n._imu_clock = _Clock()
    return n


def test_live_box_maps_capture_not_send_time():
    t0 = time.time()
    got = _node()._board_capture_s(SimpleNamespace(age_s=0.040, coasted=False))
    assert got is not None
    assert abs(got - (t0 - 0.040 - BOOT)) < 0.01


def test_coasted_or_unmapped_is_none():
    s = SimpleNamespace(age_s=0.04, coasted=False)
    assert _node(ok=False)._board_capture_s(s) is None
    assert _node()._board_capture_s(SimpleNamespace(age_s=0.04, coasted=True)) is None
    assert _node()._board_capture_s(SimpleNamespace(age_s=float('nan'), coasted=False)) is None


# --------------------------------------------------------------------------- #
#  The odometry uplink handler. The board fake validates through the REAL
#  SrotUplink senders, so a refusal here is the production refusal.
# --------------------------------------------------------------------------- #
import math
import threading

from mongla_control.fc.srot_uplink import SrotUplink


class _FC(SrotUplink):
    def __init__(self):
        self.calls, self.pos = [], []
        self._tx_lock = threading.Lock()
        self.master = SimpleNamespace(mav=SimpleNamespace(
            vision_speed_estimate_send=lambda *a: self.calls.append(a),
            vision_position_estimate_send=lambda *a: self.pos.append(a)))

    def get_angular_rates(self):
        # A hull that is not turning: the lever arm (frames.yaml) corrects nothing.
        return {'roll_rate': 0.0, 'pitch_rate': 0.0, 'yaw_rate': 0.0, 'age_s': 0.0}


class _Param:
    def __init__(self, v): self.value = v


def _now(dt=0.0):
    return time.time() + dt


def _odom(stamp_s, vx=0.2, vy=-0.1, vx_var=1e-3, vy_var=2e-3,
          px=1.0, py=2.0, pz=0.8, frame='odom_ned', child='mongla', yaw=0.0, pcov=None):
    cov = [0.0] * 36
    cov[0], cov[7] = vx_var, vy_var
    if pcov is None:
        pcov = [0.0] * 36
        for i, v in enumerate((0.04, 0.05, 0.0004, 0.001, 0.001, 0.003)):
            pcov[i * 6 + i] = v
        pcov[1] = pcov[6] = 0.01
    return SimpleNamespace(
        header=SimpleNamespace(frame_id=frame, stamp=SimpleNamespace(
            sec=int(stamp_s), nanosec=int((stamp_s % 1) * 1e9))),
        child_frame_id=child,
        pose=SimpleNamespace(pose=SimpleNamespace(
            position=SimpleNamespace(x=px, y=py, z=pz),
            orientation=SimpleNamespace(w=math.cos(yaw / 2), x=0.0, y=0.0,
                                        z=math.sin(yaw / 2))),
            covariance=pcov),
        twist=SimpleNamespace(twist=SimpleNamespace(
            linear=SimpleNamespace(x=vx, y=vy)), covariance=cov))


def _rate_history(rates, q_of_t=None):
    """The manager's board-stamped (t, p, q, r) history around now. Rates the
    board sent long ago (age_s past the bound) are no history at all."""
    if not rates or rates.get('age_s', 0.0) > 0.1:
        return []
    now = time.time()
    return [(now - 5.0 + k * 0.01, rates['roll_rate'],
             q_of_t(now - 5.0 + k * 0.01) if q_of_t else rates['pitch_rate'],
             rates['yaw_rate']) for k in range(600)]


def _unode(enabled=True, ok=True, position=False):
    n = _node(ok)
    n.fc = _FC()
    n._rate_history = _rate_history(n.fc.get_angular_rates())
    n._vel_uplink_n = 0
    params = {'velocity_uplink': enabled, 'position_uplink': position}
    n.get_parameter = lambda name: _Param(params[name])
    n.warned = []
    n.get_logger = lambda: SimpleNamespace(info=lambda m: None, warn=lambda m: None,
                                           warning=n.warned.append)
    n.vel_uplink_publisher, n.vel_uplink_status_publisher = _Pub(), _Pub()
    return n


class _Pub:
    def __init__(self):
        self.msgs = []

    def publish(self, m):
        self.msgs.append(m)


def _resets(n):
    return [c[-1] for c in n.fc.pos]


def test_velocity_uplink_maps_the_odom_stamp_to_board_time():
    n = _unode()
    t = _now(-0.05)
    n._on_odom_uplink(_odom(t))
    (usec, vx, vy, _vz, _cov, _reset), = n.fc.calls
    assert (vx, vy) == (0.2, -0.1)
    assert abs(usec * 1e-6 - (t - BOOT)) < 1e-3


def test_velocity_uplink_off_or_unmapped_sends_nothing():
    for n in (_unode(enabled=False), _unode(ok=False)):
        n._on_odom_uplink(_odom(_now(-0.05)))
        assert n.fc.calls == []


def test_direct_flow_board_receives_only_stamped_camera_component():
    from io import BytesIO

    from mongla_control.fc._srot_base import mavutil

    n = _unode()
    n.fc.note_flow_ingest()
    n._flow_uplink_n = 0
    wire = BytesIO()
    n.fc.master.mav = mavutil.mavlink.MAVLink(wire, srcSystem=255, srcComponent=191)
    n._on_odom_uplink(_odom(_now(-0.06)))
    assert wire.getvalue() == b''
    n._on_flow_uplink(_odom(_now(-0.3), frame='mongla'))
    n._on_flow_uplink(_odom(_now(0.001), frame='mongla'))
    n._on_flow_uplink(_odom(_now(-0.05), frame='dwn_cam'))
    assert 'flow frame' in n.vel_uplink_status_publisher.msgs[-1].data
    assert wire.getvalue() == b''
    t = _now(-0.05)
    measurement = _odom(t, frame='mongla')
    n._on_flow_uplink(measurement)
    length = len(wire.getvalue())
    assert length > 0
    n._on_flow_uplink(measurement)
    assert len(wire.getvalue()) == length
    message = mavutil.mavlink.MAVLink(None).parse_char(wire.getvalue())
    assert message.get_type() == 'VISION_SPEED_ESTIMATE'
    assert (message.get_srcSystem(), message.get_srcComponent()) == (255, 100)
    assert abs(message.usec * 1e-6 - (t - BOOT)) < 1e-3
    assert math.isclose(message.x, 0.2, abs_tol=1e-6)
    assert math.isclose(message.y, -0.1, abs_tol=1e-6)
    assert n.fc.master.mav.srcComponent == 191


def _flow_node(arm, rates):
    from io import BytesIO

    from mongla_control.fc._srot_base import mavutil

    n = _unode()
    n.fc.note_flow_ingest()
    n._flow_uplink_n = 0
    n._flow_arm_cache = arm
    n.fc.get_angular_rates = lambda: rates
    n._rate_history = _rate_history(rates)
    wire = BytesIO()
    n.fc.master.mav = mavutil.mavlink.MAVLink(wire, srcSystem=255, srcComponent=191)
    return n, wire


def test_a_turn_in_place_reaches_the_board_as_no_motion_once_the_arm_is_taped():
    """Lens 0.25 m ahead of the IMU, yawing at 0.5 rad/s, hull not translating:
    the camera sees 0.125 m/s sideways, and the board must be told 0."""
    from mongla_control.fc._srot_base import mavutil
    n, wire = _flow_node((0.25, 0.0, 0.0),
                         {'roll_rate': 0.0, 'pitch_rate': 0.0, 'yaw_rate': 0.5, 'age_s': 0.02})
    n._on_flow_uplink(_odom(_now(-0.05), vx=0.0, vy=0.125, frame='mongla'))
    message = mavutil.mavlink.MAVLink(None).parse_char(wire.getvalue())
    assert math.isclose(message.x, 0.0, abs_tol=1e-6)
    assert math.isclose(message.y, 0.0, abs_tol=1e-6)
    echo = n.vel_uplink_publisher.msgs[-1].twist.twist.linear
    assert (echo.x, echo.y) == (0.0, 0.0)            # the echo is what was sent


def test_a_taped_arm_with_no_fresh_rates_sends_nothing_and_says_why():
    for rates in (None, {'roll_rate': 0.0, 'pitch_rate': 0.0, 'yaw_rate': 0.5, 'age_s': 0.5}):
        n, wire = _flow_node((0.25, 0.0, 0.0), rates)
        n._on_flow_uplink(_odom(_now(-0.05), frame='mongla'))
        assert wire.getvalue() == b''
        assert 'lever arm' in n.vel_uplink_status_publisher.msgs[-1].data


def test_an_untaped_arm_sends_raw_and_says_turns_read_sideways():
    n, wire = _flow_node(None, None)
    n._on_flow_uplink(_odom(_now(-0.05), frame='mongla'))
    assert wire.getvalue() != b''
    assert 'arm not measured' in n.vel_uplink_status_publisher.msgs[-1].data


def test_position_uplink_sends_pose_yaw_and_board_time():
    n = _unode(enabled=False, position=True)
    t = _now(-0.05)
    n._on_odom_uplink(_odom(t, yaw=math.radians(30)))
    (usec, x, y, z, roll, pitch, yaw, tri, reset), = n.fc.pos
    assert (x, y, z) == (1.0, 2.0, 0.8)
    assert abs(math.degrees(yaw) - 30.0) < 1e-6
    assert abs(usec * 1e-6 - (t - BOOT)) < 1e-3 and reset == 0
    assert tri[0] == 0.04 and tri[1] == 0.01 and tri[20] == 0.003
    assert n.fc.calls == [], 'velocity is independent of the position switch'


def test_a_frame_change_or_a_jump_bumps_the_reset_counter_and_motion_does_not():
    n = _unode(enabled=False, position=True)
    t = _now(-0.3)
    n._on_odom_uplink(_odom(t, px=1.0))
    n._on_odom_uplink(_odom(t + 0.05, px=1.05))                     # motion
    n._on_odom_uplink(_odom(t + 0.10, px=1.05, frame='pool'))       # anchor
    n._on_odom_uplink(_odom(t + 0.15, px=3.0, frame='pool'))        # prop fix
    assert _resets(n) == [0, 0, 1, 2]


def test_position_uplink_off_or_unmapped_sends_nothing():
    for n in (_unode(enabled=False, position=False), _unode(ok=False, position=True)):
        n._on_odom_uplink(_odom(_now(-0.05)))
        assert n.fc.pos == []


# --------------------------------------------------------------------------- #
#  Admission (#561): nothing reaches the board that a consumer could not trust
# --------------------------------------------------------------------------- #
import pytest  # noqa: E402


@pytest.mark.parametrize('what,msg', [
    ('10 s old', lambda: _odom(_now(-10.0))),
    ('10 s in the future', lambda: _odom(_now(10.0))),
    ('REP-103 map parent', lambda: _odom(_now(-0.05), frame='map')),
    ('REP-103 base_link child', lambda: _odom(_now(-0.05), child='base_link')),
    ('unstamped', lambda: _odom(0.0)),
])
def test_odometry_the_board_cannot_trust_is_not_sent(what, msg):
    n = _unode(enabled=True, position=True)
    n._on_odom_uplink(msg())
    assert n.fc.calls == [] and n.fc.pos == [], what
    assert len(n.warned) == 1, 'refused and said why, once'


def test_a_duplicate_or_older_stamp_is_not_sent_again():
    n = _unode(enabled=True, position=True)
    t = _now(-0.2)
    n._on_odom_uplink(_odom(t))
    n._on_odom_uplink(_odom(t))            # the same instant again
    n._on_odom_uplink(_odom(t - 0.05))     # an older one, delivered late
    n._on_odom_uplink(_odom(t + 0.05))
    assert len(n.fc.calls) == len(n.fc.pos) == 2


@pytest.mark.parametrize('slot,value', [(1, float('nan')), (21, float('nan')),
                                         (28, float('inf')), (28, -0.001),
                                         (0, 0.0), (35, -1.0)])
def test_a_covariance_the_wire_cannot_carry_is_refused(slot, value):
    n = _unode(enabled=False, position=True)
    pcov = list(_odom(0).pose.covariance)
    pcov[slot] = value
    if slot == 1:
        pcov[6] = value
    n._on_odom_uplink(_odom(_now(-0.05), pcov=pcov))
    assert n.fc.pos == []


def test_roll_and_pitch_may_be_unobserved_zero():
    n = _unode(enabled=False, position=True)
    pcov = list(_odom(0).pose.covariance)
    pcov[21] = pcov[28] = 0.0
    n._on_odom_uplink(_odom(_now(-0.05), pcov=pcov))
    assert len(n.fc.pos) == 1


def test_a_refused_pose_between_two_good_ones_does_not_hide_a_jump():
    n = _unode(enabled=False, position=True)
    t = _now(-0.3)
    n._on_odom_uplink(_odom(t, px=0.0))
    n._on_odom_uplink(_odom(t + 0.05, px=float('nan')))
    n._on_odom_uplink(_odom(t + 0.10, px=5.0))
    assert [c[1] for c in n.fc.pos] == [0.0, 5.0]
    assert _resets(n) == [0, 1], 'a 5 m jump is a reset'


def test_a_refused_pose_between_two_good_ones_invents_no_reset():
    n = _unode(enabled=False, position=True)
    t = _now(-0.3)
    bad = list(_odom(0).pose.covariance)
    bad[0] = 0.0
    n._on_odom_uplink(_odom(t, px=0.0))
    n._on_odom_uplink(_odom(t + 0.05, px=5.0, pcov=bad))
    n._on_odom_uplink(_odom(t + 0.10, px=0.0))
    assert [c[1] for c in n.fc.pos] == [0.0, 0.0]
    assert _resets(n) == [0, 0]


# --------------------------------------------------------------------------- #
#  What the operator sees (#602): the velocity SENT, and why when it is not
# --------------------------------------------------------------------------- #
from mongla_manager import auv_manager_node as _amn   # noqa: E402


SENT_UNHEARD = 'sending; this board does not say it ingests velocity (no DIST_CAP)'


def _status(n):
    return [m.data for m in n.vel_uplink_status_publisher.msgs]


def test_a_sent_velocity_is_echoed_as_sent_with_its_instant():
    n = _unode()
    t = _now(-0.05)
    n._on_odom_uplink(_odom(t))
    (echo,) = n.vel_uplink_publisher.msgs
    lin = echo.twist.twist.linear
    assert (lin.x, lin.y) == (0.2, -0.1) and echo.header.frame_id == 'mongla'
    assert abs(echo.header.stamp.sec + echo.header.stamp.nanosec * 1e-9 - t) < 1e-6
    assert echo.twist.covariance[0] == 1e-3 and echo.twist.covariance[7] == 2e-3
    assert _status(n) == [SENT_UNHEARD]


def test_nothing_sent_is_never_echoed_and_says_why():
    cases = [(_unode(enabled=False), _odom(_now(-0.05)), 'off'),
             (_unode(ok=False), _odom(_now(-0.05)), 'no board clock fit yet'),
             (_unode(), _odom(_now(-10.0)), 'not sent: '),
             (_unode(), _odom(_now(-0.05), vx_var=0.0), 'refused by the sender')]
    for n, msg, why in cases:
        n._on_odom_uplink(msg)
        assert n.vel_uplink_publisher.msgs == [], why
        assert _status(n) and _status(n)[-1].startswith(why), (why, _status(n))


def test_the_status_is_published_on_change_not_per_sample():
    n = _unode()
    t = _now(-0.2)
    for k in range(5):
        n._on_odom_uplink(_odom(t + 0.01 * k))
    assert _status(n) == [SENT_UNHEARD] and len(n.vel_uplink_publisher.msgs) == 5


def test_sending_says_whether_the_board_ingests_it():
    """'sending' alone read as 'the board has a velocity' on a stock board,
    which drops the message. The board says it ingests with DIST_CAP."""
    n = _unode()
    t = _now(-0.3)
    n._on_odom_uplink(_odom(t))
    assert _status(n) == [SENT_UNHEARD]
    n.fc.note_velocity_ingest()
    n._on_odom_uplink(_odom(t + 0.05))
    assert _status(n)[-1] == 'sending; the board ingests it, no sample counted yet'
    n.fc._velocity_ingest_mono -= 10.0          # the announcement stopped
    n._on_odom_uplink(_odom(t + 0.10))
    assert _status(n)[-1] == SENT_UNHEARD


def test_sending_says_what_the_board_did_with_it():
    """#602: host 'sent' apart from board 'accepted'. The board's VEL_OK / VEL_REJ
    counts decide the words, and a rejecting board is never read as a working uplink."""
    n = _unode()
    t = _now(-0.3)
    n.fc.note_velocity_ingest()
    n.fc.board_velocity_verdict = lambda: 'REJECTING (7 rejected since boot)'
    n._on_odom_uplink(_odom(t))
    assert _status(n)[-1] == 'sending; the board is REJECTING (7 rejected since boot)'
    n.fc.board_velocity_verdict = lambda: 'accepting'
    n._on_odom_uplink(_odom(t + 0.05))
    assert _status(n)[-1] == 'sending; the board is accepting'


def test_the_velocity_uplink_is_on_unless_turned_off():
    """The downward camera is the vehicle's velocity sensor: its estimate
    goes to the board by default, in the node and in the launch file."""
    import pathlib
    root = pathlib.Path(__file__).resolve().parents[1]
    setup = (root / 'mongla_manager' / 'node_setup.py').read_text()
    assert "declare_parameter('velocity_uplink', True)" in setup
    launch = (root / 'launch' / 'bringup.launch.py').read_text()
    assert "DeclareLaunchArgument('velocity_uplink', default_value='true'" in launch


def test_a_silent_odometry_stream_goes_stale_not_green():
    """No callback fires when odometry stops, so the watchdog must say so."""
    n = _unode()
    n._on_odom_uplink(_odom(_now(-0.05)))
    n._vel_uplink_sent_mono -= 10.0                       # ten seconds of silence
    _amn.AUVManagerNode._vel_uplink_watchdog(n)
    assert _status(n)[-1] == 'no odometry'
    _amn.AUVManagerNode._vel_uplink_watchdog(n)
    assert _status(n).count('no odometry') == 1


# --------------------------------------------------------------------------- #
#  The camera's own flow, for a board that estimates for itself (FLOW_CAP)
# --------------------------------------------------------------------------- #
from mongla_control.fc import srot_protocol as _sp   # noqa: E402


class _FlowFC(SrotUplink):
    """Records each velocity frame with the component it left as."""

    def __init__(self, hears_flow_cap):
        self.calls, self.pos = [], []
        self._tx_lock = threading.Lock()
        mav = SimpleNamespace(srcComponent=_sp.SOURCE_COMPID)
        mav.vision_speed_estimate_send = lambda *a: self.calls.append((mav.srcComponent, a))
        mav.vision_position_estimate_send = lambda *a: self.pos.append(a)
        self.master = SimpleNamespace(mav=mav)
        if hears_flow_cap:
            self.note_flow_ingest()

    def get_angular_rates(self):
        return _FC.get_angular_rates(self)


def _fnode(hears_flow_cap=True, enabled=True, ok=True):
    n = _unode(enabled=enabled, ok=ok)
    n.fc = _FlowFC(hears_flow_cap)
    n._flow_uplink_n = 0
    return n


def _flow(stamp_s, vx=0.12, vy=-0.03, var=4e-6):
    cov = [0.0] * 36
    cov[0] = cov[7] = var
    return SimpleNamespace(
        header=SimpleNamespace(frame_id='mongla', stamp=SimpleNamespace(
            sec=int(stamp_s), nanosec=int((stamp_s % 1) * 1e9))),
        twist=SimpleNamespace(twist=SimpleNamespace(
            linear=SimpleNamespace(x=vx, y=vy)), covariance=cov))


def test_flow_goes_out_as_the_camera_with_its_own_variance_and_capture_time():
    n = _fnode()
    t = _now(-0.05)
    n._on_flow_uplink(_flow(t))
    ((comp, (usec, vx, vy, vz, cov, reset)),) = n.fc.calls
    assert comp == _sp.FLOW_SOURCE_COMPID == 100
    # Its own variance, raised to the board's floor (the first sample has no
    # neighbour to overlap, so it is not inflated): measured-bars §134.
    assert (vx, vy) == (0.12, -0.03) and cov[0] == cov[4] == _sp.VEL_SAMPLE_VAR_FLOOR
    assert abs(usec * 1e-6 - (t - BOOT)) < 1e-3
    # No later frame may leave as the camera.
    assert n.fc.master.mav.srcComponent == _sp.SOURCE_COMPID
    assert _status(n)[-1].startswith('sending camera flow')


def test_a_board_that_does_not_ask_for_flow_gets_none():
    n = _fnode(hears_flow_cap=False)
    n._on_flow_uplink(_flow(_now(-0.05)))
    assert n.fc.calls == []
    # And the filter's velocity still goes, as itself.
    n._on_odom_uplink(_odom(_now(-0.05)))
    ((comp, _args),) = n.fc.calls
    assert comp == _sp.SOURCE_COMPID


def test_a_board_that_takes_flow_is_not_sent_the_filters_velocity():
    n = _fnode()
    n._on_odom_uplink(_odom(_now(-0.05)))
    assert n.fc.calls == []


def test_a_flow_sample_the_board_would_not_use_is_not_sent():
    for dt in (-(_sp.FLOW_MAX_AGE_S + 0.2), _sp.FLOW_MAX_AHEAD_S + 0.2):
        n = _fnode()
        n._on_flow_uplink(_flow(_now(dt)))
        assert n.fc.calls == [], dt
        assert _status(n)[-1].startswith('not sent: flow sample'), _status(n)


def test_flow_is_not_sent_with_the_uplink_off_or_no_clock_or_a_bad_variance():
    for n, msg in ((_fnode(enabled=False), _flow(_now(-0.05))),
                   (_fnode(ok=False), _flow(_now(-0.05))),
                   (_fnode(), _flow(_now(-0.05), var=0.0)),
                   (_fnode(), _flow(_now(-0.05), vx=float('nan')))):
        n._on_flow_uplink(msg)
        assert n.fc.calls == []


def test_the_lever_arm_is_removed_with_the_rate_at_capture_not_the_newest():
    """Pitch rate ramping 0.6 rad/s per second on the CAD arm (119 mm down): the
    newest rate is 30 ms ahead of the frame, 18 mm/s of pitch rate x arm apart
    from it at 0.3 rad/s. The frame's own instant is the one removed."""
    from mongla_control.fc._srot_base import mavutil
    now = time.time()
    n, wire = _flow_node((0.010, 0.001, 0.119),
                         {'roll_rate': 0.0, 'pitch_rate': 0.0, 'yaw_rate': 0.0, 'age_s': 0.0})
    n._rate_history = _rate_history({'roll_rate': 0.0, 'pitch_rate': 0.0, 'yaw_rate': 0.0,
                                     'age_s': 0.0}, q_of_t=lambda t: 0.6 * (t - (now - 5.0)))
    n._rate_history = [h for h in n._rate_history if h[0] <= now]
    t = now - 0.03
    q_capture = 0.6 * (t - (now - 5.0))
    n._on_flow_uplink(_odom(t, vx=0.2, vy=0.0, frame='mongla'))
    message = mavutil.mavlink.MAVLink(None).parse_char(wire.getvalue())
    assert math.isclose(message.x, 0.2 - q_capture * 0.119, abs_tol=5e-4)


def test_a_rejecting_board_does_not_read_as_sending_camera_flow():
    """#810: with the camera branch's own status the board's verdict was
    dropped; accepting and REJECTING read the same, and the metric preflight
    let both through."""
    from mongla_planner import preflight as pf
    seen = {}
    for verdict in ('accepting', 'REJECTING (7 rejected since boot)', ''):
        n = _fnode()
        n.fc.board_velocity_verdict = lambda v=verdict: v
        n._on_flow_uplink(_flow(_now(-0.05)))
        seen[verdict] = _status(n)[-1]
    assert seen['accepting'].endswith('the board is accepting')
    assert 'REJECTING' in seen['REJECTING (7 rejected since boot)']
    assert 'has not counted' in seen['']
    good = [(100.0 + 0.133 * i, 100.06 + 0.133 * i) for i in range(22)]
    assert pf.control_flow_decision(seen['accepting'], good, 100.0, 103.0)[0]
    assert not pf.control_flow_decision(seen['REJECTING (7 rejected since boot)'], good, 100.0, 103.0)[0]
    assert not pf.control_flow_decision(seen[''], good, 100.0, 103.0)[0]


def test_a_board_reboot_clears_the_counter_history():
    from mongla_control.fc.srot_uplink import SrotUplink

    class _U(SrotUplink):
        def __init__(self):
            pass
    u = _U()
    u.note_velocity_count(_sp.VEL_ACCEPTED_NAME, 100)
    u.note_velocity_count(_sp.VEL_ACCEPTED_NAME, 150)
    assert u.board_velocity_verdict() == 'accepting'
    u.note_velocity_count(_sp.VEL_ACCEPTED_NAME, 3)          # rebooted
    assert u.board_velocity_verdict() == 'not counting'
    u.note_velocity_count(_sp.VEL_ACCEPTED_NAME, 9)
    assert u.board_velocity_verdict() == 'accepting'


def test_rejects_beside_acceptance_are_named():
    from mongla_control.fc.srot_uplink import SrotUplink

    class _U(SrotUplink):
        def __init__(self):
            pass
    u = _U()
    for a, r in ((10, 1), (20, 2)):
        u.note_velocity_count(_sp.VEL_ACCEPTED_NAME, a)
        u.note_velocity_count(_sp.VEL_REJECTED_NAME, r)
    assert u.board_velocity_verdict() == 'accepting, with rejects'
