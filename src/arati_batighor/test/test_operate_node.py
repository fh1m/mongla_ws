"""Driving from a browser, end to end: what an operator's request does at /arati/move.

A fake manager records every goal that reaches it. Requests go through the
real service, the way foxglove_bridge relays a browser's call, so each test
reads the one thing that matters: which goals the vehicle was sent.
"""
import contextlib
import json
import os
import threading
import time

import pytest
import rclpy
from rclpy.action import ActionServer, CancelResponse
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String

import arati_batighor.crew as crew_rules
from arati_batighor.operate import LATCHED, OperateNode
from arati_interfaces.action import Move
from arati_interfaces.srv import Operate


class FakeManager(Node):
    """Holds a move goal for HOLD_S, as a running verb would; ends the rest at once."""

    HOLD_S = 5.0

    def __init__(self):
        super().__init__('fake_manager')
        self.goals = []
        self.cancelled = []
        ActionServer(self, Move, '/arati/move', self._run,
                     cancel_callback=lambda handle: CancelResponse.ACCEPT)

    def _run(self, handle):
        self.goals.append((handle.request.cmd, list(handle.request.set_fields)))
        if handle.request.cmd.startswith('move_') or handle.request.cmd == 'surface':
            t0 = time.monotonic()
            while time.monotonic() - t0 < self.HOLD_S:
                if handle.is_cancel_requested:
                    self.cancelled.append(handle.request.cmd)
                    handle.canceled()
                    return Move.Result(success=False, message='cancelled')
                time.sleep(0.02)
        handle.succeed()
        return Move.Result(success=True, message='ok')


class Rig(tuple):
    """(call, sent, manager, states, log), with the fake detectors as `.dets`."""

    def __new__(cls, items, dets):
        r = super().__new__(cls, items)
        r.dets = dets
        return r


class FakeDetector(Node):
    """A detector's settings and nothing else, under the real node's name."""

    def __init__(self, camera):
        super().__init__(f'arati_detector_{camera}')
        for name, value in (('conf', 0.35), ('nms_floor', 0.05), ('nms_iou', 0.0),
                            ('active_model', 'gate_sharks'), ('classes', ''),
                            ('paused', camera != 'forward'),
                            ('models', 'gate=gate_sharks,bins_v2')):
            self.declare_parameter(name, value)


DISCOVERY_S = 20.0


def _graph(node):
    """What discovery did see, so a setup failure says which half was missing."""
    import os
    return (f"domain {os.environ.get('ROS_DOMAIN_ID')}; nodes "
            f"{sorted(node.get_node_names())}; services "
            f"{sorted(n for n, _ in node.get_service_names_and_types() if 'arati' in n)}")


class _Spinning:
    """An executor spun on a thread this test owns: shut down, then joined (#566).

    `ex.shutdown()` alone returns while the outer `ex.spin` thread may still be
    inside a wait; destroying the nodes under it is the overlap the native
    crash in #566 was caught in. Failing to stop is a failure, not a leak.
    """

    def __init__(self, ex, name):
        self.ex = ex
        self.thread = threading.Thread(target=ex.spin, daemon=True, name=name)
        self.thread.start()

    def stop(self):
        self.ex.shutdown(timeout_sec=5.0)
        self.thread.join(timeout=5.0)
        assert not self.thread.is_alive(), f'{self.thread.name} did not stop'


@contextlib.contextmanager
def _operate_rig(tmp_path, monkeypatch, *, discovery_s=None):
    """Everything the rig owns is released in `finally`, setup failures included."""
    discovery_s = DISCOVERY_S if discovery_s is None else discovery_s
    # Three beats' slack: at 0.6 one slow service call on a loaded jazzy
    # runner lost a beating operator and stopped the move (bead 35h).
    monkeypatch.setattr(crew_rules, 'LOST_S', 1.5)
    rclpy.init()
    owned, spinner = [], None
    try:
        node, mgr, me = OperateNode(log_path=tmp_path / 'operate.log'), FakeManager(), Node('browser')
        dets = {c: FakeDetector(c) for c in ('forward', 'downward')}
        owned = [node, mgr, me, *dets.values()]
        ex = MultiThreadedExecutor(num_threads=4)
        for n in owned:
            ex.add_node(n)
        spinner = _Spinning(ex, 'operate-rig-spin')
        cli = me.create_client(Operate, '/arati/batighor/operate')
        # Discovery only: a wait costs time when it is slow, and a loaded CI
        # runner took longer than 5 s to see the action server (#207, 2026-11-21).
        assert cli.wait_for_service(timeout_sec=discovery_s), _graph(me)
        states = []
        me.create_subscription(String, '/arati/batighor/operate_state',
                               lambda m: states.append(json.loads(m.data)), LATCHED)
        assert node.move.wait_for_server(timeout_sec=discovery_s), _graph(me)
        for c in dets:
            assert node._set[c].wait_for_service(timeout_sec=discovery_s), _graph(me)

        def call(who, op, **kw):
            req = Operate.Request(who=who, op=op, **kw)
            fut = cli.call_async(req)
            t0 = time.monotonic()
            while not fut.done() and time.monotonic() - t0 < 5.0:
                time.sleep(0.01)
            return fut.result()

        def sent(n=1, timeout=3.0):
            t0 = time.monotonic()
            while len(mgr.goals) < n and time.monotonic() - t0 < timeout:
                time.sleep(0.02)
            return [g[0] for g in mgr.goals]

        def arrived(first):
            # The first goal's arrival, on its own allowance: a test that then
            # watches a short window for a second goal (a stop that must not come)
            # had also to fit the first one in it, and on a loaded jazzy runner
            # the first took longer than the 2 s window (#272, 2026-11-24).
            return sent(1, timeout=discovery_s)[:1] == [first]

        sent.arrived = arrived
        yield Rig((call, sent, mgr, states, tmp_path / 'operate.log'), dets)
    finally:
        if spinner is not None:
            spinner.stop()
        for n in owned:
            n.destroy_node()
        rclpy.shutdown()


@pytest.fixture
def rig(tmp_path, monkeypatch, fresh_ros_domain):
    with _operate_rig(tmp_path, monkeypatch) as r:
        yield r


def test_nobody_drives_without_a_name_and_nothing_reaches_the_vehicle(rig):
    call, sent, _, _, _ = rig
    r = call('', 'command', cmd='move_forward', fields_json='{"duration": 1}')
    assert not r.ok and 'name' in r.message
    assert sent(1, timeout=0.5) == []


def test_two_operators_both_drive_with_nothing_claimed(rig):
    """The owner's acceptance (arati-eq0l): two browsers can both send verbs."""
    call, sent, mgr, states, _ = rig
    r = call('ana', 'command', cmd='set_depth', fields_json='{"target": -0.5}')
    assert r.ok, r.message
    r = call('raf', 'command', cmd='yaw_left', fields_json='{"target": 0}')
    assert r.ok, r.message
    assert sorted(sent(2)) == ['set_depth', 'yaw_left']
    assert all('target' in fields for _, fields in mgr.goals)      # as typed, the 0 with it
    assert _until(lambda: states and states[-1]['here'] == ['ana', 'raf'])


@pytest.mark.parametrize('op', ['request', 'give', 'release'])
def test_there_is_nothing_to_claim_or_give(rig, op):
    r = rig[0]('ana', op)
    assert not r.ok and 'unknown op' in r.message


def test_stop_reaches_the_vehicle_with_no_name(rig):
    call, sent, _, _, _ = rig
    assert call('', 'command', cmd='stop').ok
    assert sent() == ['stop']


def test_arm_without_both_ticks_is_refused_before_the_vehicle(rig):
    call, sent, _, _, _ = rig
    r = call('ana', 'command', cmd='arm', confirms=['propellers_clear'])
    assert not r.ok and 'kill_switch_manned' in r.message
    assert sent(1, timeout=0.5) == []


def test_a_silent_operators_running_verb_is_cancelled(rig):
    call, sent, mgr, states, _ = rig
    call('ana', 'command', cmd='move_forward', fields_json='{"duration": 3}')
    assert sent.arrived('move_forward')
    # No heartbeat: away after LOST_S, while the move still runs.
    assert _until(lambda: mgr.cancelled == ['move_forward'], timeout=4.5)
    assert sent(1) == ['move_forward']
    assert _until(lambda: states and states[-1]['here'] == [])


def test_a_silent_operator_never_stops_a_surface(rig):
    # A stop after surface takes the hull back out of SURFACE (every board
    # verb enters AUTO), so it would hold the vehicle at depth.
    call, sent, mgr, states, _ = rig
    call('bo', 'command', cmd='surface')
    assert sent.arrived('surface')
    assert sent(2, timeout=3.0) == ['surface'] and mgr.cancelled == []
    assert _until(lambda: states and states[-1]['here'] == [])


def test_a_beating_operators_verb_runs_on_when_another_goes_away(rig):
    call, sent, mgr, states, _ = rig
    call('raf', 'heartbeat')
    call('ana', 'command', cmd='move_forward', fields_json='{"duration": 1}')
    for _ in range(10):
        call('ana', 'heartbeat')
        time.sleep(0.2)
    # After the beats: waiting first would let ana go quiet past LOST_S.
    assert sent.arrived('move_forward')
    assert sent(2, timeout=0.2) == ['move_forward'] and mgr.cancelled == []
    assert states[-1]['here'] == ['ana']


def test_every_request_is_in_the_log_with_its_operator(rig):
    call, _, _, _, log = rig
    call('raf', 'command', cmd='move_fwd')
    lines = [json.loads(l) for l in log.read_text().splitlines()]
    refused = [l for l in lines if l.get('cmd') == 'move_fwd']
    assert refused and refused[0]['operator'] == 'raf' and not refused[0]['ok']
    assert any(l.get('event') == 'raf is here' for l in lines)


def test_a_running_mission_is_not_stopped_when_its_operator_goes_quiet(rig):
    """Owner, 2026-11-12: a dropped laptop must not end a run the vehicle is
    flying by itself. The mission's own keep-alive is what says one runs."""
    call, sent, mgr, _, _ = rig
    beat = mgr.create_publisher(String, '/arati/mission_alive', 10)
    stop_beating = threading.Event()

    def mission():
        while not stop_beating.wait(0.2):
            beat.publish(String(data='qualify'))
    beating = threading.Thread(target=mission, daemon=True)
    beating.start()
    try:
        call('ana', 'command', cmd='move_forward', fields_json='{"duration": 3}')
        assert sent.arrived('move_forward')
        assert sent(2, timeout=2.0) == ['move_forward'] and mgr.cancelled == []
    finally:
        stop_beating.set()
        beating.join(timeout=5.0)     # a publish in flight must end before teardown
        assert not beating.is_alive()


def _until(check, timeout=3.0):
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        if check():
            return True
        time.sleep(0.05)
    return False


def _param(node, name):
    return node.get_parameter(name).value


def test_any_named_operator_tunes_a_detector_when_no_mission_runs(rig):
    call, _, _, states, _ = rig
    det = rig.dets['forward']
    r = call('raf', 'tune', cmd='forward.conf', fields_json='0.6')
    assert r.ok, r.message
    assert _until(lambda: _param(det, 'conf') == 0.6)
    # and the state every browser reads says so, within the 1 s poll
    assert _until(lambda: states and states[-1].get('tuning', {})
                  .get('forward', {}).get('conf') == 0.6)


def test_the_state_carries_the_model_registry_the_panel_offers(rig):
    """active_model picks from `models`; the panel lists its keys, so the
    state must pass the registry on, read only."""
    _, _, _, states, _ = rig
    assert _until(lambda: states and states[-1].get('tuning', {})
                  .get('downward', {}).get('models') == 'gate=gate_sharks,bins_v2')


def test_tuning_is_closed_while_a_mission_runs(rig):
    call, _, mgr, _, _ = rig
    beat = mgr.create_publisher(String, '/arati/mission_alive', 10)
    for _ in range(5):
        beat.publish(String(data='qualify'))
        time.sleep(0.05)
    r = call('raf', 'tune', cmd='forward.conf', fields_json='0.6')
    assert not r.ok and 'qualify' in r.message
    time.sleep(0.3)
    assert _param(rig.dets['forward'], 'conf') == 0.35


def test_a_setting_outside_the_list_or_of_the_wrong_type_is_refused(rig):
    call, _, _, _, _ = rig
    for target, raw in (('forward.paused', 'true'), ('forward.conf', '"high"'),
                        ('side.conf', '0.5'), ('forward.classes', '3')):
        assert not call('raf', 'tune', cmd=target, fields_json=raw).ok, target
    assert _param(rig.dets['forward'], 'paused') is False


def test_an_operator_switches_the_camera_as_use_camera_does(rig):
    call, _, _, states, _ = rig
    fwd, dwn = rig.dets['forward'], rig.dets['downward']
    assert not call('', 'camera', cmd='downward').ok
    r = call('ana', 'camera', cmd='downward')
    assert r.ok, r.message
    assert _until(lambda: _param(fwd, 'paused') is True and _param(dwn, 'paused') is False)
    assert _until(lambda: states and states[-1].get('camera') == 'downward')


def test_a_calibration_op_reaches_the_calibration_node_by_the_tuning_rule(rig):
    """Any named operator, never during a mission, and only a known op; the
    op and its settings arrive at the calibration node unchanged."""
    call, _, mgr, _, log = rig
    assert 'no calibration' in call('raf', 'calibrate', cmd='solve').message
    got = []
    cal = Node('fake_calibration')

    def serve(req, res):
        got.append((req.who, req.op, json.loads(req.fields_json)))
        res.ok, res.message = True, 'solving'
        return res
    cal.create_service(Operate, '/arati/vision/calibration/op', serve)
    ex = MultiThreadedExecutor(num_threads=2)
    ex.add_node(cal)
    spinning = _Spinning(ex, 'calibration-spin')
    try:
        assert _until(lambda: call('raf', 'calibrate', cmd='configure',
                                   fields_json='{"medium": "water"}').ok)
        assert _until(lambda: got and got[-1] == ('raf', 'configure', {'medium': 'water'}))
        assert _until(lambda: 'calibration configure: solving' in log.read_text())
        assert not call('raf', 'calibrate', cmd='rm -rf').ok
        assert not call('', 'calibrate', cmd='solve').ok
        beat = mgr.create_publisher(String, '/arati/mission_alive', 10)
        for _ in range(5):
            beat.publish(String(data='qualify'))
            time.sleep(0.05)
        r = call('raf', 'calibrate', cmd='solve')
        assert not r.ok and 'qualify' in r.message
        assert [g[1] for g in got] == ['configure']
    finally:
        spinning.stop()
        cal.destroy_node()


def test_a_mission_runs_in_its_own_group_and_abort_is_ctrl_c(rig, monkeypatch):
    """`abort` must reach the runner the way Ctrl-C does, so its abort path
    cancels, stops and disarms; and starting one must not leave the node
    holding the mission's log open (one file per run, for the node's life)."""
    import signal
    import subprocess
    import arati_batighor.operate as operate_mod
    call, _, _, _, _ = rig
    started = {}
    real = subprocess.Popen

    def popen(cmd, **kw):
        started['cmd'], started['out'] = cmd, kw['stdout']
        started['proc'] = real(['sleep', '30'], **kw)    # stands in for the runner
        return started['proc']

    monkeypatch.setattr(operate_mod.subprocess, 'Popen', popen)
    r = call('ann', 'mission', mission='demo_square')
    assert r.ok, r.message
    assert started['cmd'] == ['ros2', 'run', 'arati_planner', 'mission', 'demo_square']
    assert started['out'].closed                  # the child holds its own copy
    proc = started['proc']
    assert os.getpgid(proc.pid) == proc.pid       # its own group, so killpg reaches it
    assert call('ann', 'abort').ok
    assert proc.wait(timeout=5) == -signal.SIGINT


def test_a_viewer_that_connects_late_still_sees_the_recent_log(tmp_path):
    """The Control Center's log card was empty on every fresh connection: only
    events after the connection showed, while operate.log on Kutum held days of
    them (70 lines on 2026-11-22). foxglove_bridge delivers one latched message
    per subscription, so the tail is one message. It must not append to the file."""
    from arati_batighor.operate import HISTORY_LINES, LOG_TAIL
    log = tmp_path / 'operate.log'
    lines = [json.dumps({'event': f'e{i}', 't': 1000 + i}) for i in range(HISTORY_LINES + 25)]
    log.write_text('\n'.join(lines) + '\n')
    rclpy.init()
    node, viewer = OperateNode(log_path=log), Node('late_viewer')
    got = []
    viewer.create_subscription(String, LOG_TAIL, lambda m: got.append(json.loads(m.data)), LATCHED)
    ex = rclpy.executors.SingleThreadedExecutor()
    ex.add_node(node)
    ex.add_node(viewer)
    t0 = time.monotonic()
    while not got and time.monotonic() - t0 < 10.0:
        ex.spin_once(timeout_sec=0.05)
    n_file = len(log.read_text().splitlines())
    node._log(event='new')
    t0 = time.monotonic()
    while len(got) < 2 and time.monotonic() - t0 < 5.0:
        ex.spin_once(timeout_sec=0.05)
    ex.shutdown()
    node.destroy_node()
    viewer.destroy_node()
    rclpy.shutdown()
    assert [json.loads(l)['event'] for l in got[0]] == [f'e{i}' for i in range(25, HISTORY_LINES + 25)]
    assert n_file == HISTORY_LINES + 25
    assert json.loads(got[-1][-1])['event'] == 'new' and len(got[-1]) == HISTORY_LINES


class FakeCamera(Node):
    """A camera's viewer stream and its rate, under a name nobody can guess."""

    def __init__(self, camera, rate):
        from sensor_msgs.msg import CompressedImage
        super().__init__(f'bench_cam_{camera}')
        self.declare_parameter('stream_rate_hz', rate)
        self.create_publisher(CompressedImage, f'/arati/vision/{camera}/stream/compressed', 1)


def test_a_lagging_browser_halves_the_viewers_video_and_nothing_else(rig):
    """link.py's policy through the real service: the node finds each camera by
    the node that publishes its stream (names differ per launch), scales that
    camera's own rate, and says so in the state and the log. Anyone may report
    (the bridge cannot tell browsers apart and a report drives nothing); a
    report that is not a lag changes nothing."""
    call, _, _, states, log = rig
    cams = {'forward': FakeCamera('forward', 30.0), 'downward': FakeCamera('downward', 20.0)}
    ex = rclpy.executors.SingleThreadedExecutor()
    for n in cams.values():
        ex.add_node(n)
    spinning = _Spinning(ex, 'camera-spin')
    try:
        assert not call('', 'link', fields_json='{"lag_s": "slow"}').ok
        assert _param(cams['forward'], 'stream_rate_hz') == 30.0
        assert _until(lambda: call('', 'link', fields_json='{"lag_s": 0.0}').ok, 5.0)
        r = call('', 'link', fields_json='{"lag_s": 1.4, "screen": "c3d4<x>"}')
        assert r.ok and '0.5' in r.message, r.message
        assert _until(lambda: _param(cams['forward'], 'stream_rate_hz') == 15.0
                      and _param(cams['downward'], 'stream_rate_hz') == 10.0, 8.0), (
            _param(cams['forward'], 'stream_rate_hz'), _param(cams['downward'], 'stream_rate_hz'))
        assert _until(lambda: states and states[-1].get('video') == 0.5)
        assert 'video' in log.read_text() and '1.4' in log.read_text()
        # The screen is named in the log and the state, cleaned to an id.
        assert 'screen c3d4x' in log.read_text(), log.read_text()
        assert _until(lambda: states and states[-1].get('video_by') == 'c3d4x')
        assert 'link' not in [json.loads(l).get('op') for l in log.read_text().splitlines()]
    finally:
        spinning.stop()
        for n in cams.values():
            n.destroy_node()


def test_a_rig_whose_discovery_fails_still_releases_everything(tmp_path, monkeypatch,
                                                               fresh_ros_domain):
    """#566: a discovery assert after the executor started bypassed the
    fixture's teardown. The failure is forced rather than arranged on the graph,
    because DDS keeps a destroyed server discoverable for a while."""
    from rclpy.action import ActionClient
    monkeypatch.setattr(ActionClient, 'wait_for_server', lambda self, timeout_sec=None: False)
    before = {t.name for t in threading.enumerate()}
    with pytest.raises(AssertionError):
        with _operate_rig(tmp_path, monkeypatch, discovery_s=0.5):
            pass
    assert not rclpy.ok(), 'the context outlived a failed setup'
    left = {t.name for t in threading.enumerate()} - before
    assert not {n for n in left if n.startswith(('operate-rig-spin', 'operate-mission-list'))}, left


def test_a_named_operator_records_from_a_browser_and_the_bag_is_closed(rig, tmp_path, monkeypatch):
    """The Recording tab end to end: a real `ros2 bag record`, stopped with SIGINT."""
    import shutil
    if not shutil.which('ros2'):
        pytest.skip('no ros2 on PATH')
    monkeypatch.setenv('ARATI_RUN_DIR', str(tmp_path / 'run'))
    monkeypatch.setenv('ARATI_DECK_MISSIONS', str(tmp_path / 'deck' / 'missions'))
    call, _, _, states, _ = rig
    assert not call('', 'record', cmd='start', fields_json='{}').ok      # a name is needed
    r = call('ana', 'record', cmd='start', fields_json='{"profile": "telemetry"}')
    assert r.ok, r.message
    assert _until(lambda: states and (states[-1].get('recording') or {}).get('now'), 5.0)
    assert not call('raf', 'record', cmd='start', fields_json='{}').ok    # one at a time
    assert _until(lambda: list((tmp_path / 'run').glob('rec-telemetry-*/*.mcap'))
                  or list((tmp_path / 'run').glob('rec-telemetry-*/*.db3')), 30.0)     # it has begun to write
    r = call('ana', 'record', cmd='stop')
    assert r.ok and 'stopped' in r.message, r.message
    bags = list((tmp_path / 'run').glob('rec-telemetry-*/metadata.yaml'))
    assert bags, sorted(p.name for p in (tmp_path / 'run').rglob('*'))   # closed: rosbag2 wrote its metadata
    r = call('ana', 'record', cmd='blackbox', fields_json='{"mission": "pool_route", "on": true}')
    assert r.ok and (tmp_path / 'deck' / 'blackbox').read_text().splitlines()[-1] == 'pool_route'


def test_a_prop_dragged_on_the_map_is_in_the_courses_file(tmp_path, monkeypatch):
    from types import SimpleNamespace
    from arati_localization.course_map import load_course
    monkeypatch.setenv('ARATI_COURSE_DIR', str(tmp_path))
    node = SimpleNamespace(course='')
    put = lambda who, cmd, fields: OperateNode._map(node, who, cmd, json.dumps(fields))  # noqa: E731
    assert not put('Fahim', 'place', {'prop': 'flare_red', 'x': 1, 'y': 2}).ok          # no course, no map
    OperateNode._on_course(node, String(data='{"course": "sauvc_olympic"}'))
    assert not put('', 'place', {'prop': 'flare_red', 'x': 1, 'y': 2}).ok
    assert put('Fahim', 'place', {'prop': 'flare_red', 'x': 16, 'y': -2.5}).ok
    p = load_course('sauvc_olympic').props['flare_red']
    assert (p.x_m, p.y_m, p.measured) == (16.0, -2.5, False)
    assert put('Fahim', 'path', {'points': [[0, 0], [11, 1]]}).ok
    assert load_course('sauvc_olympic').path == [(0.0, 0.0), (11.0, 1.0)]
