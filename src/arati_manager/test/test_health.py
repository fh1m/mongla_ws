"""The health surface, and the four times "absence" was read as "fine".

Every test here is one of those, or the machinery that keeps them from
recurring. None of it is about plumbing.
"""
import os
os.environ['MAVLINK20'] = '1'   # before pymavlink, or ESC/v2 frames decode as UNKNOWN (fc/_srot_base.py)
import sys
import time
import threading
from pathlib import Path
from types import SimpleNamespace


sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from arati_manager.health import (                     # noqa: E402
    Health, HealthBoard, State, degraded, failed, ok, unknown)
from arati_manager import health_reporters as R        # noqa: E402


# --------------------------------------------------------------------------- #
#  UNKNOWN is not OK -- the whole point
# --------------------------------------------------------------------------- #
def test_a_subsystem_that_never_reported_is_UNKNOWN_not_OK():
    assert Health('x').state is State.UNKNOWN
    assert Health('x').ok is False


def test_UNKNOWN_is_WORSE_than_DEGRADED():
    """A degraded subsystem is telling us something. An unknown one is not
    being watched at all, and the vehicle has repeatedly acted as though
    silence were good news."""
    assert State.UNKNOWN > State.DEGRADED
    b = HealthBoard()
    b.register('a', lambda: degraded('a', 'noisy'))
    b.register('b', lambda: unknown('b'))
    b.poll()
    assert b.worst() is State.UNKNOWN


def test_a_STALE_ok_is_demoted_to_UNKNOWN():
    """Good news does not keep. A reporter that stops being called must not
    leave an OK standing -- that is exactly how a dead subsystem passes."""
    b = HealthBoard(stale_s=0.05)
    b.register('a', lambda: ok('a', 'fine'))
    b.poll()
    assert b.worst() is State.OK
    time.sleep(0.08)
    assert b.worst() is State.UNKNOWN
    assert 'stale' in b.report()[0]


def test_a_RAISING_reporter_is_UNKNOWN_not_SKIPPED():
    """Skipping would leave the previous OK standing, so a subsystem whose
    health check is itself broken would keep reporting the last good news."""
    b = HealthBoard()
    calls = {'n': 0}

    def flaky():
        calls['n'] += 1
        if calls['n'] == 1:
            return ok('flaky', 'fine')
        raise RuntimeError('sensor died')

    b.register('flaky', flaky)
    assert b.poll()['flaky'].state is State.OK
    assert b.poll()['flaky'].state is State.UNKNOWN
    assert 'RuntimeError' in b.get('flaky').evidence


def test_a_reporter_returning_a_BOOL_is_UNKNOWN():
    """There are no booleans in this vocabulary. `True` would otherwise be
    truthy and slide through as good news."""
    b = HealthBoard()
    b.register('x', lambda: True)
    assert b.poll()['x'].state is State.UNKNOWN


def test_the_report_puts_the_WORST_first():
    b = HealthBoard()
    b.register('a', lambda: ok('a', 'fine'))
    b.register('z', lambda: failed('z', 'broken'))
    b.poll()
    assert b.report()[0].startswith('z: FAILED')


# --------------------------------------------------------------------------- #
#  The dialects, including the ones that read backwards
# --------------------------------------------------------------------------- #
def test_BARO_HEALTH_is_a_FAULT_CODE_not_a_score():
    """3 is the WORST value, not the best. It was once read as a health score
    and taken for 'mostly fine'; it means the barometer never initialised."""
    assert R.barometer(lambda _n: 0).state is State.OK
    assert R.barometer(lambda _n: 3).state is State.FAILED
    assert 'NOT INITIALISED' in R.barometer(lambda _n: 3).evidence
    assert R.barometer(lambda _n: None).state is State.UNKNOWN


def test_only_YAW_REF_2_means_the_heading_is_ABSOLUTE():
    assert R.heading_reference(lambda _n: 2).state is State.OK
    for v in (0, 1, 3, 4, 5):
        assert R.heading_reference(lambda _n: v).state is not State.OK, v


def test_a_DISABLED_leak_sensor_is_a_FAILURE_not_a_dry_hull():
    """LEAK_EN=0 reads DRY either way, so the hull looks safe precisely when
    nothing is watching. Measured on this board: LEAK_EN = 0."""
    assert R.leak_sensor(False, False).state is State.FAILED
    assert 'NOTHING IS WATCHING' in R.leak_sensor(False, False).evidence
    assert R.leak_sensor(True, False).state is State.OK
    assert R.leak_sensor(True, True).state is State.FAILED
    assert R.leak_sensor(None, None).state is State.UNKNOWN


def test_A_TALKING_BOARD_WITH_NO_ESCS_IS_NOT_EIGHT_HAPPY_THRUSTERS():
    """The regression this reporter exists to prevent, in one line.

    MEASURED: 958 CRC-valid ESC_STATUS frames across two recorded sessions
    with NOTHING plugged in -- both index blocks, every rpm exactly 0. So the
    board fills all eight slots regardless, and any gate built on "frames are
    arriving" or "len(rpm) == 8" reports OK for a vehicle with no thrusters.

    The previous version of this test asserted exactly that false OK
    (`thrusters([0] * 8, esc_msgs=40) is OK`) and passed. It was testing the
    bug. The reporter now grades the driver's presence verdict instead, and a
    count of ESC messages is not an input to it at all.
    """
    assert R.thrusters((None, 'not announced')).state is State.UNKNOWN
    assert R.thrusters((False, 'thruster 3 LOST')).state is State.FAILED
    assert R.thrusters((True, 'all 8 thrusters reporting')).state is State.OK
    assert R.thrusters(None).state is State.UNKNOWN, 'no backend method = UNKNOWN'


def test_a_kill_switch_NOBODY_CAN_SEE_is_not_CLEAR():
    """UNKNOWN is not OK, and here it is not FAILED either.

    The switch lives on the 2nd board and reaches us over ESP-NOW; the firmware
    reports kill=false on link loss on purpose, so `KILL = 0` on the wire means
    "live" OR "nobody is telling us". A bench vehicle with no second board is a
    legitimate configuration, not a fault -- but it is emphatically not OK,
    because nothing is watching the switch that can stop the hull dead.
    """
    assert R.thruster_power(None).state is State.UNKNOWN
    assert R.thruster_power(True).state is State.FAILED
    assert R.thruster_power(False).state is State.OK


def test_UNKNOWN_thrusters_never_decays_into_OK():
    """UNKNOWN is the CORRECT answer on this hull today, not a defect to fix.

    The tempting repair -- count ESC messages and call it OK -- is the one the
    measurement above forbids. Pinned so nobody re-derives it.
    """
    assert R.thrusters((None, 'anything at all')).state is not State.OK


def test_a_lower_LADDER_RUNG_is_DEGRADED_not_FAILED():
    """Buying time on the follower is the ladder working. Authority at zero is
    the loss, and only that is a failure."""
    assert R.target_lock(1.0, 'detection').state is State.OK
    assert R.target_lock(0.4, 'follow').state is State.DEGRADED
    assert R.target_lock(0.0, 'lost').state is State.FAILED
    assert R.target_lock(None).state is State.UNKNOWN


def test_NO_POSE_is_not_SQUARE():
    assert R.target_pose(None).state is State.UNKNOWN


def test_the_pose_is_judged_on_the_WORSE_FLIP_BRANCH():
    """A 3 deg estimate with a 20 deg interval is not a 3 deg answer."""
    m = SimpleNamespace(ok=True, reason='', off_axis_deg=3.0,
                        yaw_spread_deg=20.0, pitch_spread_deg=0.0, range_m=1.5)
    assert R.target_pose(m, max_tilt_deg=8.0).state is State.DEGRADED
    m.yaw_spread_deg = 1.0
    assert R.target_pose(m, max_tilt_deg=8.0).state is State.OK


def test_a_dead_board_link_is_FAILED_and_a_broken_check_is_UNKNOWN():
    assert R.board_link(SimpleNamespace(link_alive=lambda: True)).state is State.OK
    assert R.board_link(SimpleNamespace(link_alive=lambda: False)).state is State.FAILED

    def boom():
        raise IOError('port gone')
    assert R.board_link(SimpleNamespace(link_alive=boom)).state is State.UNKNOWN


# --------------------------------------------------------------------------- #
#  The wiring: something must actually POLL it
# --------------------------------------------------------------------------- #
def _manager_stub(fc=None, det_hz=None):
    """The manager's health methods on a bare object.

    The methods under test are the SHIPPING ones, taken off the class, so they
    cannot drift from what runs -- the same reason `test_detector_recovery`
    stopped testing the handler in isolation.
    """
    from arati_manager.auv_manager_node import AUVManagerNode as N
    m = SimpleNamespace()
    m.fc = fc or SimpleNamespace()
    # This used to set `m.vision`, and production never has such an attribute.
    # The stub manufactured it, so the D16 detector tests below were green against
    # a lookup the real node could not perform: `_detection_rate_hz` read
    # `getattr(self, 'vision', None)`, always missed, and the `detector` reporter
    # could only ever say UNKNOWN on a live vehicle. Mirror the real structure --
    # VisionStates live in the `_vision_states` pool, keyed by camera.
    m._vision_states = ({'forward': SimpleNamespace(diagnostics=lambda: {'det_hz': det_hz})}
                        if det_hz is not None else {})
    m._vision_lock = threading.Lock()
    m._health = HealthBoard()
    m._health_last = None
    lines = []
    m.get_logger = lambda: SimpleNamespace(
        info=lambda s: lines.append(('info', s)),
        warn=lambda s: lines.append(('warn', s)),
        error=lambda s: lines.append(('error', s)))
    m.lines = lines
    m._register_health = N._register_health.__get__(m)
    m._live_vision_state = N._live_vision_state.__get__(m)
    m._detection_rate_hz = N._detection_rate_hz.__get__(m)
    m._health_tick = N._health_tick.__get__(m)
    return m


def test_a_backend_MISSING_a_method_is_UNKNOWN_not_a_crash():
    """The manager runs against two backends and a sim. A health board that
    takes down the node it is watching is worse than no board."""
    m = _manager_stub(fc=SimpleNamespace())      # no link_alive, no ESCs
    m._register_health()
    states = {k: v.state for k, v in m._health.poll().items()}
    assert set(states) >= {'board_link', 'barometer', 'thrusters', 'detector'}
    # Kutum's rows read this computer and the offsets a file, not the backend, so they may be OK.
    host = {'sensor_offsets', 'kutum.disk', 'kutum.pi_temperature', 'kutum.pi_power', 'kutum.hailo'}
    assert all(s is not State.OK for k, s in states.items() if k not in host)


def test_the_tick_speaks_only_when_the_STATE_CHANGES():
    """A board that logs every second is a board nobody reads."""
    m = _manager_stub(fc=SimpleNamespace(link_alive=lambda: True))
    m._register_health()
    m._health_tick()
    n1 = len(m.lines)
    m._health_tick(); m._health_tick()
    assert len(m.lines) == n1, 'logged an unchanged state'


def test_a_DEAD_DETECTOR_reaches_the_board():
    """The D16 signal. A detector that aborts keeps every topic and every
    process; only the RATE changes, and nothing was watching it."""
    m = _manager_stub(fc=SimpleNamespace(link_alive=lambda: True), det_hz=0.0)
    m._register_health()
    # NO explicit poll: the TICK must do it. Calling poll() here first is what
    # let an injected "the tick never polls" defect pass -- the test was doing
    # the work it was meant to be checking.
    m._health_tick()
    assert m._health.get('detector').state is State.FAILED
    assert any('detector' in s for _k, s in m.lines), m.lines


def test_a_HEALTHY_detector_does_not_trip_it():
    m = _manager_stub(fc=SimpleNamespace(link_alive=lambda: True), det_hz=42.0)
    m._register_health()
    m._health.poll()
    assert m._health.get('detector').state is State.OK


def test_an_unwatched_detector_is_unknown_and_does_not_claim_its_topic_is_gone():
    """Before a vision verb runs nothing here counts detections; the health
    board said "no detections topic" while both detectors published (seen in
    Batighor on the bench, 2026-11-12)."""
    h = R.detector(None)
    assert h.state is State.UNKNOWN
    assert 'topic' not in h.evidence and 'observation rate' in h.evidence


def test_the_gyro_is_actually_REQUESTED_from_the_board():
    """Flow de-rotation needs raw gyro, and SCALED_IMU2 was missing from the
    srot rate table entirely -- so it ran at the board's 10 Hz default while
    the camera ran at 30+, sharing one omega across three frames. Rotational
    flow does not depend on range, so a wrong omega is subtracted at full
    strength before the translation is ever scaled."""
    from pymavlink import mavutil
    from arati_manager.node_support import SROT_MESSAGE_RATES
    mid = mavutil.mavlink.MAVLINK_MSG_ID_SCALED_IMU2
    assert mid in SROT_MESSAGE_RATES, 'the estimator has no gyro'
    assert SROT_MESSAGE_RATES[mid] >= 50, 'gyro below the camera rate'


# --------------------------------------------------------------------------- #
#  B01 -- the reporters that were DEFINED and never REGISTERED
#
#  Nine reporters existed; six were registered. The three that were not
#  included `leak_sensor` -- the one written for a flooding hull, which returns
#  FAILED for the exact `LEAK_EN = 0` state this board was measured in. It had
#  never executed. These pin the wiring, not the reporters' own logic (which
#  was always correct and is covered above).
# --------------------------------------------------------------------------- #
def _registered_names():
    """Reporter names `_register_health` actually wires, without booting ROS.

    Reads the source rather than constructing the node: the node needs rclpy,
    a link and a HAL. The registration list is a literal, so the source IS the
    fact under test.
    """
    import ast
    src = (Path(__file__).resolve().parents[1]
           / 'arati_manager' / 'node_health.py').read_text()
    names = set()
    for node in ast.walk(ast.parse(src)):
        if (isinstance(node, ast.Call)
                and getattr(node.func, 'attr', None) == 'register'
                and node.args and isinstance(node.args[0], ast.Constant)):
            names.add(node.args[0].value)
    return names


def test_the_leak_reporter_is_registered():
    """B01. It grades a flooding hull and it was never wired in."""
    assert 'leak' in _registered_names(), (
        'leak_sensor is defined in health_reporters.py but not registered -- '
        'it can never run, and it is the reporter for a flooding hull')


def test_every_defined_reporter_is_registered_or_explained():
    """A reporter that exists but is not wired is dead code that LOOKS live.

    `target_lock` is the one deliberate exception: it needs the ladder's decayed
    authority, which nothing currently exposes, and inventing it from the /lock
    confidence would publish a made-up number in a health line.
    """
    import inspect
    from arati_manager import health_reporters as _R
    # Health CONSTRUCTORS (ok/failed/degraded/unknown) live in health.py and are
    # re-exported here; they are not reporters. Reporters are the module's own.
    constructors = {'ok', 'failed', 'degraded', 'unknown'}
    defined = {n for n, f in inspect.getmembers(_R, inspect.isfunction)
               if not n.startswith('_')
               and n not in constructors
               and getattr(f, '__module__', '') == _R.__name__}
    registered = _registered_names()
    # name-in-source mapping: reporters are registered under short keys
    aliases = {'heading_reference': 'heading_ref', 'leak_sensor': 'leak'}
    missing = {d for d in defined
               if aliases.get(d, d) not in registered} - {'target_lock'}
    assert not missing, f'defined but never registered (and unexplained): {sorted(missing)}'


def test_leak_sensor_separates_NOT_WATCHING_from_DRY():
    """The distinction the whole finding is about.

    `LEAK_EN = 0` reads dry either way, so "no leak" and "nobody is looking"
    must not collapse into the same verdict.
    """
    assert R.leak_sensor(False, None).state is State.FAILED   # nothing watching
    assert R.leak_sensor(True, False).state is State.OK        # watching, dry
    assert R.leak_sensor(True, True).state is State.FAILED     # watching, wet
    assert R.leak_sensor(None, None).state is State.UNKNOWN    # no reading
    # and the not-watching case must SAY so, not just fail
    assert 'NOTHING IS WATCHING' in R.leak_sensor(False, None).evidence


def test_pilot_gain_reports_HALF_AUTHORITY_rather_than_healthy():
    """The state this board was measured in. Gain boots at 0.5 and the
    `JS_GAIN_DEFAULT` parameter cannot reach the live value -- the firmware
    latches it before a companion finishes connecting. At 0.5 the vehicle arms,
    moves and reports healthy while every MANUAL_CONTROL demand, which is how
    both vision verbs actuate, is halved. The firmware's own source records a
    lost pool session for exactly that."""
    assert R.pilot_gain(1.0).state is State.OK
    assert R.pilot_gain(0.5).state is State.DEGRADED
    assert R.pilot_gain(None).state is State.UNKNOWN, \
        'absent GAIN must not read as full authority'
    ev = R.pilot_gain(0.5).evidence
    assert '50%' in ev and 'MANUAL_CONTROL' in ev, \
        'the evidence must name the consequence, not just the number'


def test_the_gain_bar_is_read_from_the_wire_constants():
    """One truth: the autonomy bar lives beside the firmware's own literals in
    `srot_protocol`, and is imported rather than retyped here."""
    from arati_control.fc.srot_protocol import GAIN_FOR_AUTONOMY

    assert R.GAIN_FULL_AUTHORITY == GAIN_FOR_AUTONOMY


def test_a_gain_just_under_the_bar_is_not_called_full():
    """0.99 is a rounding artefact of a 0.5..1.0 ladder, 0.9 is a real
    reduction. The bar must not be so generous it stops reporting."""
    assert R.pilot_gain(0.90).state is State.DEGRADED
    assert R.pilot_gain(0.995).state is State.OK


# ── /diagnostics: the whole board, in the message every viewer draws (#41) ───
def _diag_node(board):
    from types import SimpleNamespace
    from unittest.mock import MagicMock
    import arati_manager.auv_manager_node as M
    n = SimpleNamespace(_health=board, _diagnostics_pub=MagicMock())
    n.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(
        to_msg=lambda: __import__('builtin_interfaces.msg', fromlist=['Time']).Time()))
    M.AUVManagerNode._publish_diagnostics(n)
    return n._diagnostics_pub.publish.call_args[0][0]


def test_every_subsystem_is_on_diagnostics_with_its_evidence():
    from arati_manager import health as H
    board = H.HealthBoard()
    board.register('barometer', lambda: H.ok('barometer', 'BARO_HEALTH 0'))
    board.register('leak', lambda: H.failed('leak', 'LEAK_EN is 0'))
    board.register('allocator', lambda: H.degraded('allocator', 'saturating'))
    board.register('thrusters', lambda: (_ for _ in ()).throw(RuntimeError('x')))
    board.poll()
    arr = _diag_node(board)
    got = {s.name: (s.level[0] if isinstance(s.level, bytes) else int(s.level),
                    s.message) for s in arr.status}
    assert got['arati: barometer'] == (0, 'BARO_HEALTH 0')
    assert got['arati: allocator'][0] == 1
    assert got['arati: leak'] == (2, 'LEAK_EN is 0')
    assert got['arati: thrusters'][0] == 3, 'not reporting is STALE, never OK'
    assert len(arr.status) == 4


def test_a_subsystem_gone_quiet_is_stale_on_diagnostics():
    from arati_manager import health as H
    board = H.HealthBoard(stale_s=0.0)
    board._last['barometer'] = H.Health('barometer', H.State.OK, 'fine',
                                        time.monotonic() - 5.0)
    arr = _diag_node(board)
    level = arr.status[0].level
    assert (level[0] if isinstance(level, bytes) else int(level)) == 3


def test_a_run_recording_keeps_the_diagnostics():
    import re
    from pathlib import Path
    text = (Path(__file__).resolve().parents[3] / 'tools/pool/pool_record.sh').read_text()
    for name in ('ALLOW_DEBUG', 'ALLOW_FULL'):
        regex = re.search(rf"^{name}='(.+)'$", text, re.M).group(1)
        assert re.match(regex, '/diagnostics'), f'{name} drops /diagnostics'
        assert not re.match(regex, '/diagnostics_agg')


def test_imu_frame_says_why_the_imu_is_silent():
    """arati-a9h, Kutum bench 2026-11-23: the board inverted, neither accel
    frame within 10 deg of the attitude's gravity, so `/arati/imu` was never
    published and the filter said only "no IMU sample yet (is the manager
    running...?)" -- the manager was running. The row names the cause and both
    angles against the bar, and a proven frame reads OK."""
    import math
    from arati_control.fc.srot_telemetry import SrotTelemetry as _T
    fc = _T.__new__(_T)
    g = 9.80665
    rpy = (math.radians(-6.42), math.radians(-175.94), 0.0)
    for _ in range(30):
        assert fc._accel_in_vehicle_frame((1.08, -0.51, -9.66), rpy) is None
    h = R.imu_frame(fc.accel_frame_state())
    assert h.state is State.DEGRADED, h
    assert 'not proven' in h.evidence and '12.' in h.evidence and '10' in h.evidence, h.evidence
    assert R.imu_frame(None).state is State.UNKNOWN
    fc2 = _T.__new__(_T)
    for _ in range(30):
        fc2._accel_in_vehicle_frame((0.0, 0.0, g), (0.0, 0.0, 0.0))
    assert R.imu_frame(fc2.accel_frame_state()).state is State.OK



def test_the_gyro_row_condemns_only_a_turn_it_did_not_see():
    """arati-5yn, Kutum bench 2026-11-23: at rest SCALED_IMU2's gyro reads
    exactly (0, 0, 0) -- the firmware packs whole mrad/s, so noise under 1
    mrad/s rounds to 0 -- and it read motion when the owner turned the board.
    Exact zero at rest is therefore not death; the evidence is the attitude
    turning while the gyro reads zero. Never seen to move: unknown."""
    import math
    from arati_control.fc.srot_telemetry import SrotTelemetry as _T
    still = (0.0, 0.0, 1.0)
    fc = _T.__new__(_T)
    assert R.gyro(fc.gyro_state(now=0.0)).state is State.UNKNOWN
    for i in range(150):                             # 3 s still, zeros
        fc._note_gyro((0.0, 0.0, 0.0), still, now=i * 0.02)
    h = R.gyro(fc.gyro_state(now=3.0))
    assert h.state is State.UNKNOWN and 'turn' in h.evidence, h   # not yet proven
    fc._note_gyro((0.0, 0.0, 0.3), (0.0, 0.0, 1.01), now=3.02)   # a turn, seen
    for i in range(152, 300):                        # still again: 0 is fine now
        fc._note_gyro((0.0, 0.0, 0.0), (0.0, 0.0, 1.01), now=i * 0.02)
    h = R.gyro(fc.gyro_state(now=6.0))
    assert h.state is State.OK, h
    # The attitude turns 10 deg while the gyro reads nothing: dead.
    for i in range(300, 400):
        yaw = 1.01 + math.radians(10.0) * (i - 300) / 100
        fc._note_gyro((0.0, 0.0, 0.0), (0.0, 0.0, yaw), now=i * 0.02)
    h = R.gyro(fc.gyro_state(now=8.0))
    assert h.state is State.DEGRADED and '5yn' in h.evidence, h
    fc._note_gyro((0.0, 0.0, 0.2), (0.0, 0.0, 1.2), now=8.02)    # it moves again
    assert R.gyro(fc.gyro_state(now=8.02)).state is State.OK


def test_the_barometer_row_reads_what_the_gate_reads():
    """Kutum bench 2026-11-23, Bar30 unplugged: bringup_check printed
    '[FAIL] Bar30 unhealthy' from SYS_STATUS while the health board read only
    'BARO_HEALTH absent' -- the one fault that denies every move verb, easy to
    miss. Without BARO_HEALTH the row grades SYS_STATUS's bit as the gate does,
    and reads OK once the sensor is plugged in and healthy."""
    none = lambda name: None
    h = R.barometer(none, sys_healthy=False)
    assert h.state is State.FAILED and 'every move verb' in h.evidence, h
    assert R.barometer(none, sys_healthy=True).state is State.OK
    assert R.barometer(none, sys_healthy=None).state is State.UNKNOWN
    assert R.barometer(none).state is State.UNKNOWN


def test_thruster_power_names_the_ESC_witness_and_the_inhibit():
    """srot #219: underwater the board says who vouches for the power, and whether it
    has latched the outputs off. Both reach the operator's sentence."""
    h = R.thruster_power(False, 'ESC witness', False)
    assert h.state == R.ok('x', '').state and 'witnessed by the ESCs' in h.evidence
    h = R.thruster_power(None, None, True)
    assert h.state == R.failed('x', '').state and 'INHIBITED' in h.evidence
    assert R.thruster_power(None).state == R.unknown('x', '').state
    assert R.thruster_power(False).evidence == 'thruster power live'
