"""The uplink's capture instant on the board clock: right when the clock map
is good, and absent -- never guessed -- when it is not."""
import time
from types import SimpleNamespace

import pytest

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


def _unode(enabled=True, ok=True, position=False):
    n = _node(ok)
    n.fc = _FC()
    n._vel_uplink_n = 0
    n._localization_state = lambda: SimpleNamespace(
        header=_odom(_now(-0.08)).header, aiding='aided', flow_age_s=0.05, flow_fused=1)
    params = {'velocity_uplink': enabled, 'position_uplink': position}
    n.get_parameter = lambda name: _Param(params[name])
    n.warned = []
    n.get_logger = lambda: SimpleNamespace(info=lambda m: None, warn=lambda m: None,
                                           warning=n.warned.append)
    return n


def _resets(n):
    return [c[-1] for c in n.fc.pos]


def test_velocity_uplink_maps_the_odom_stamp_to_board_time():
    n = _unode()
    t = _now(-0.05)
    n._on_odom_uplink(_odom(t))
    (usec, vx, vy, _vz, _cov, _reset), = n.fc.calls
    assert (vx, vy) == (0.2, -0.1)
    assert abs(usec * 1e-6 - (t - BOOT)) < 1e-3


@pytest.mark.parametrize(('aiding', 'flow_age_s', 'flow_fused'), [
    ('unaided', 0.0, 1), ('aided (flow uncalibrated)', 0.0, 1),
    ('aided', 0.6, 1), ('aided', float('nan'), 1), ('aided', 0.0, 0),
])
def test_fresh_pose_without_recent_calibrated_flow_is_not_velocity_evidence(
        aiding, flow_age_s, flow_fused):
    n = _unode(position=True)
    msg = _odom(_now(-0.05))
    n._localization_state = lambda: SimpleNamespace(
        header=msg.header, aiding=aiding, flow_age_s=flow_age_s, flow_fused=flow_fused)
    n._on_odom_uplink(msg)
    assert n.fc.calls == [] and len(n.fc.pos) == 1


def test_velocity_uplink_off_or_unmapped_sends_nothing():
    for n in (_unode(enabled=False), _unode(ok=False)):
        n._on_odom_uplink(_odom(_now(-0.05)))
        assert n.fc.calls == []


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
