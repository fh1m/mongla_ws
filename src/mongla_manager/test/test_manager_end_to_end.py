"""The manager node, whole, under a MultiThreadedExecutor (issue #22).

Every other manager test calls a method on a stub. Nothing exercised the
part a real run depends on: the action server, the busy gate, cancel, the
abort flag reaching a running move, and the ACK relay from the board -- the
goal / cancel / execute interplay across threads. Here the real node talks
real MAVLink over loopback to `fake_srot_board`, and a real action client
drives it.
"""
from __future__ import annotations

import os
import socket
import sys
import threading
import time

import pytest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import fake_srot_board  # noqa: E402,F401  (MAVLink 2 before pymavlink loads)

rclpy = pytest.importorskip('rclpy')
pytest.importorskip('mongla_interfaces.action')

from action_msgs.msg import GoalStatus                    # noqa: E402
from mongla_interfaces.action import Move                 # noqa: E402

CMD_SROT_MOVE, MOVE_STOP = 31000, 6


def _free_udp_port():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(('127.0.0.1', 0))
    port = s.getsockname()[1]
    s.close()
    return port


@pytest.fixture(scope='module')
def rig():
    from rclpy.action import ActionClient
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    import mongla_manager.auv_manager_node as amn

    port = _free_udp_port()
    board = fake_srot_board.FakeSrotBoard(port).start()
    started = not rclpy.ok()
    if started:
        rclpy.init()
    orig = Node.__init__

    def patched(self, name, **kw):
        kw['parameter_overrides'] = list(kw.get('parameter_overrides', [])) + [
            Parameter('mav_device', value=f'udpin:127.0.0.1:{port}'),
            # The fake board has no second board, so the kill switch is
            # UNKNOWN: the bench case (issue #71).
            Parameter('allow_unknown_kill_switch', value=True)]
        orig(self, name, **kw)

    Node.__init__ = patched
    try:
        node = amn.AUVManagerNode()
    finally:
        Node.__init__ = orig
    ex = MultiThreadedExecutor()
    ex.add_node(node)
    client_node = rclpy.create_node('e2e_client')
    ex.add_node(client_node)
    spin = threading.Thread(target=ex.spin, daemon=True)
    spin.start()
    ac = ActionClient(client_node, Move, '/mongla/move')
    assert ac.wait_for_server(timeout_sec=10.0), 'action server never came up'
    yield ac, board, node
    ex.shutdown()
    node.destroy_node()
    client_node.destroy_node()
    board.close()
    if started:
        rclpy.shutdown()


def _send(ac, cmd, **fields):
    g = Move.Goal()
    g.cmd = cmd
    g.set_fields = list(fields)
    for k, v in fields.items():
        setattr(g, k, v)
    fut = ac.send_goal_async(g)
    t = time.monotonic()
    while not fut.done() and time.monotonic() - t < 5.0:
        time.sleep(0.01)
    assert fut.done(), f'{cmd}: no goal response'
    return fut.result()


def _wait(gh, limit=15.0):
    fut = gh.get_result_async()
    t = time.monotonic()
    while not fut.done() and time.monotonic() - t < limit:
        time.sleep(0.01)
    assert fut.done(), 'no result'
    return fut.result()


def _stops(board):
    return sum(1 for m in board.commands(CMD_SROT_MOVE) if int(m.param1) == MOVE_STOP)


@pytest.fixture()
def armed(rig):
    ac, board, _ = rig
    r = _wait(_send(ac, 'arm'))
    assert r.result.success and board.armed
    yield ac, board
    _wait(_send(ac, 'disarm'))


def test_a_move_runs_on_the_board_and_reports_its_ack(armed):
    ac, board = armed
    before = len(board.commands(CMD_SROT_MOVE))
    r = _wait(_send(ac, 'move_forward', duration=1.0, gain=30.0))
    assert r.status == GoalStatus.STATUS_SUCCEEDED and r.result.success
    assert len(board.commands(CMD_SROT_MOVE)) == before + 1


def test_the_busy_gate_refuses_a_second_motion_goal(armed):
    ac, board = armed
    first = _send(ac, 'move_forward', duration=3.0, gain=30.0)
    time.sleep(0.4)
    second = _send(ac, 'move_back', duration=1.0, gain=30.0)
    assert not second.accepted, 'two motion verbs ran at once'
    _wait(_send(ac, 'stop'))
    _wait(first)


def test_stop_bypasses_the_gate_and_brakes_the_running_move(armed):
    """Safety rule 2: `stop` always executes, and the move it interrupts ends
    as not-succeeded with MOVE_STOP on the wire."""
    ac, board = armed
    first = _send(ac, 'move_forward', duration=3.0, gain=30.0)
    time.sleep(0.4)
    stops = _stops(board)
    stop = _send(ac, 'stop')
    assert stop.accepted, 'stop was refused while a move ran'
    assert _wait(stop).result.success
    r = _wait(first)
    assert not r.result.success
    assert _stops(board) > stops


def test_a_cancel_brakes_the_board_and_ends_CANCELED(armed):
    ac, board = armed
    gh = _send(ac, 'move_forward', duration=3.0, gain=30.0)
    time.sleep(0.4)
    stops = _stops(board)
    t = time.monotonic()
    cf = gh.cancel_goal_async()
    while not cf.done():
        time.sleep(0.01)
    r = _wait(gh)
    assert r.status == GoalStatus.STATUS_CANCELED, (
        f'status {r.status}: a cancel must not read as a failed verb')
    assert not r.result.success
    assert _stops(board) > stops, 'the cancel never braked the board'
    assert time.monotonic() - t < 2.5


def test_a_verb_the_vehicle_does_not_have_puts_nothing_on_the_wire(armed):
    """A mission written for the old backend sends `lock_heading`. It must
    be refused at the node -- as a REJECTED goal, before it can claim the
    command gate -- with nothing reaching the board."""
    ac, board = armed
    n = len(board.received)
    gh = _send(ac, 'lock_heading', target=10.0)
    assert not gh.accepted
    cmds = [m for m in board.received[n:] if m.get_type() == 'COMMAND_LONG'
            and m.command == CMD_SROT_MOVE]
    assert cmds == []


def test_a_move_while_disarmed_is_refused_by_the_host(rig):
    ac, board, _ = rig
    assert not board.armed
    r = _wait(_send(ac, 'move_forward', duration=1.0, gain=30.0))
    assert not r.result.success and 'disarmed' in r.result.message.lower()


def test_the_link_is_measured_and_published(rig):
    """/mongla/board_link carries what the fake board sends: its message types,
    its named channels by name, and its own zero drop count."""
    from rclpy.executors import SingleThreadedExecutor
    from mongla_interfaces.msg import BoardLink
    got = []
    sub_node = rclpy.create_node('e2e_board_link')
    sub_node.create_subscription(BoardLink, '/mongla/board_link', got.append, 10)
    ex = SingleThreadedExecutor()
    ex.add_node(sub_node)
    t = time.monotonic()
    while time.monotonic() - t < 8.0 and not (got and got[-1].named):
        ex.spin_once(timeout_sec=0.1)
    ex.shutdown()
    sub_node.destroy_node()
    assert got, 'nothing on /mongla/board_link'
    m = got[-1]
    from mongla_manager.connection_config import SROT_BAUD
    assert 0.0 < m.bytes_per_s < m.capacity_bytes_per_s == SROT_BAUD / 10
    rates = {r.type: r.hz for r in m.rates}
    assert rates.get('ATTITUDE', 0.0) > 0.0 and rates.get('HEARTBEAT', 0.0) > 0.0
    named = {n.name: n.value for n in m.named}
    assert named.get('YAW_REF') == 2.0 and named.get('LEAK') == 0.0
    assert m.board_drop_pct == 0.0 and m.board_errors == 0.0


def test_what_the_vehicle_is_doing_is_published_as_it_happens(armed):
    """/mongla/doing (doing.py): a move pre-empted by `stop` reads as the move
    ending not-done and the stop done, newest first, with nothing left running."""
    import json
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from std_msgs.msg import String
    ac, board = armed
    got = []
    sub_node = rclpy.create_node('e2e_doing')
    sub_node.create_subscription(String, '/mongla/doing', lambda m: got.append(json.loads(m.data)),
                                 QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    ex = SingleThreadedExecutor()
    ex.add_node(sub_node)
    try:
        first = _send(ac, 'move_forward', duration=3.0, gain=30.0)
        t = time.monotonic()
        while not any((d['now'] or {}).get('verb') == 'move_forward' for d in got) \
                and time.monotonic() - t < 3.0:
            ex.spin_once(timeout_sec=0.05)
        running = [d for d in got if (d['now'] or {}).get('verb') == 'move_forward']
        assert running, f'the running move was never published: {got[-1:]}'
        assert running[-1]['now']['fields'] == {'duration': 3.0, 'gain': 30.0}
        _wait(_send(ac, 'stop'))
        _wait(first)
        t = time.monotonic()
        while time.monotonic() - t < 3.0 and not (
                got and got[-1]['running'] == 0 and len(got[-1]['recent']) >= 2
                and {r['verb'] for r in got[-1]['recent'][:2]} == {'stop', 'move_forward'}):
            ex.spin_once(timeout_sec=0.05)
        last = got[-1]
        assert last['running'] == 0 and last['now'] is None
        ends = {r['verb']: r['state'] for r in last['recent'][:2]}
        assert ends['stop'] == 'done' and ends['move_forward'] != 'done', ends
    finally:
        sub_node.destroy_node()


def test_an_idle_manager_says_so_from_the_start(rig):
    """A browser opening before any verb sees the manager idle, not silence
    (which the Mission instrument reads as no manager)."""
    import json
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from std_msgs.msg import String
    got = []
    sub_node = rclpy.create_node('e2e_doing_idle')
    sub_node.create_subscription(String, '/mongla/doing', lambda m: got.append(json.loads(m.data)),
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    ex = SingleThreadedExecutor()
    ex.add_node(sub_node)
    t = time.monotonic()
    while not got and time.monotonic() - t < 3.0:
        ex.spin_once(timeout_sec=0.05)
    sub_node.destroy_node()
    assert got and 'recent' in got[-1], 'nothing latched on /mongla/doing'


# ── drive: one compound leg, through the action server, on the fake Hengla ────
def test_drive_heave_in_depth_hold_moves_the_held_depth(armed):
    """DEPTH_HOLD's heave stick moves the target at MAX_CLIMB_MS (0.5 m/s full)."""
    ac, board = armed
    board.mode, board.depth_m = fake_srot_board.MODE_STABILIZE, -2.0
    r = _wait(_send(ac, 'drive', heave=1.0, gain=100.0, duration=1.0))
    assert r.result.success, r.result.message
    assert board.mode == fake_srot_board.MODE_DEPTH_HOLD
    assert 'depth target' in r.result.message
    assert -1.75 < board.depth_m < -1.35, board.depth_m      # ~0.5 m up in ~1 s
    held = board.depth_m
    time.sleep(0.5)
    assert board.depth_m == pytest.approx(held), 'the leg did not end neutral'


def test_drive_positive_yaw_rate_turns_right(armed):
    ac, board = armed
    board.mode, board.yaw = fake_srot_board.MODE_DEPTH_HOLD, 0.0
    r = _wait(_send(ac, 'drive', yaw_rate=0.5, gain=100.0, duration=0.5))
    assert r.result.success, r.result.message
    assert board.yaw > 0.1, board.yaw


def test_drive_refuses_pitch_on_a_board_that_does_not_say_it_reads_it(armed):
    ac, board = armed
    board.mode = fake_srot_board.MODE_DEPTH_HOLD
    board.named.pop('MC_EXT', None)
    board.lean_asked.clear()
    r = _wait(_send(ac, 'drive', surge=0.2, pitch=0.25, duration=0.5))
    assert not r.result.success and 'MC_EXT' in r.result.message
    assert all(lean == (0.0, 0.0) for lean in board.lean_asked), board.lean_asked


def test_drive_asks_a_board_that_reads_them_for_pitch_and_roll_then_ends_level(armed):
    ac, board = armed
    board.mode = fake_srot_board.MODE_DEPTH_HOLD
    board.named['MC_EXT'] = 3.0
    try:
        time.sleep(1.5)                     # an announcement has to arrive first
        board.lean_asked.clear()
        r = _wait(_send(ac, 'drive', pitch=0.25, roll=-0.5, gain=100.0, duration=0.5))
        assert r.result.success, r.result.message
        assert (0.25, -0.5) in board.lean_asked, board.lean_asked
        assert 'pitch +0.25' in r.result.message
        time.sleep(0.3)
        assert board.lean_asked[-1] == (0.0, 0.0), 'the leg did not end level'
    finally:
        board.named.pop('MC_EXT', None)


def test_drive_never_leaves_surface_and_sends_nothing(armed):
    """SURFACE as the host last heard it. A failsafe SURFACE inside the last
    heartbeat period is the board's to keep: the fake, like Hengla, would take a
    DEPTH_HOLD request then, and preserve_surface only sees what has arrived."""
    ac, board = armed
    board.mode = fake_srot_board.MODE_SURFACE
    board._heartbeat()
    time.sleep(0.3)                     # the host sees SURFACE before the goal
    before = board._stick
    r = _wait(_send(ac, 'drive', surge=0.5, duration=1.0))
    assert not r.result.success and 'SURFACE' in r.result.message
    assert board.mode == fake_srot_board.MODE_SURFACE
    assert board._stick is before, 'a MANUAL_CONTROL frame reached the board'
