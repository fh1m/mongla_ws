"""A departed pilot cannot acquire motion when its delayed action reply arrives."""
from types import SimpleNamespace as NS
import pytest
import mongla_batighor.helm as module
from mongla_batighor.helm import HelmNode
from mongla_batighor.recording import Recorder
from mongla_batighor.seat import Seat

class Future:
    def __init__(self):
        self.callbacks = []; self.value = None
    def add_done_callback(self, cb):
        self.callbacks.append(cb)
    def result(self):
        return self.value
    def resolve(self, value):
        self.value = value
        for cb in self.callbacks: cb(self)

class Handle:
    accepted = True
    def __init__(self, key=1):
        self.goal_id = NS(uuid=[key]*16); self.cancelled = 0; self.result = Future()
    def get_result_async(self): return self.result
    def cancel_goal_async(self):
        self.cancelled += 1
        return Future()

@pytest.fixture
def rig(monkeypatch):
    clock = NS(now=100.0)
    monkeypatch.setattr(module.time, 'monotonic', lambda: clock.now)
    node = object.__new__(HelmNode)
    node.seat = Seat(); node.seat.request('pilot', clock.now)
    node.hand_goals = {}; node._hand_handles = {}; node._pending_hand = {}; node._cancelled_hand = set()
    node.mission = None; node.logs = []; node.sent = []; node.replies = []
    node.recorder = Recorder()
    node._mission_running = lambda: ''
    node._log = lambda **kw: node.logs.append(kw)
    node._publish_state = lambda: None; node._flush_seat = lambda: None
    def send(goal):
        f = Future(); node.sent.append(goal.cmd); node.replies.append(f); return f
    node.move = NS(server_is_ready=lambda: True, send_goal_async=send)
    return node, clock

@pytest.mark.parametrize('accept_before_tick', [False, True])
def test_expiry_cancels_only_the_original_goal(rig, accept_before_tick):
    node, clock = rig
    clock.now = 102.99
    assert node._command('pilot', 'move_forward', '{"duration":30}', []).ok
    handle = Handle()
    if accept_before_tick: node.replies[0].resolve(handle)
    clock.now = 103.01; node._tick()
    if not accept_before_tick: node.replies[0].resolve(handle)
    for clock.now in (104,105,120): node._tick()
    assert handle.cancelled == 1
    assert node.sent == ['move_forward']  # no unowned global STOP

def test_late_acceptance_checks_time_without_timer(rig):
    node, clock = rig
    assert node._command('pilot','move_forward','{"duration":30}',[]).ok
    clock.now=104; handle=Handle(); node.replies[0].resolve(handle)
    assert handle.cancelled == 1

def test_same_name_new_lease_cannot_revive_old_pending_goal(rig):
    node, clock=rig
    assert node._command('pilot','move_forward','{"duration":30}',[]).ok
    clock.now=104; node._tick(); node.seat.request('pilot',clock.now)
    handle=Handle(); node.replies[0].resolve(handle)
    assert handle.cancelled == 1

def test_live_lease_and_watchers_surface_are_not_cancelled(rig):
    node, clock=rig
    node._command('pilot','move_forward','{"duration":1}',[])
    live=Handle(); node.replies[0].resolve(live)
    assert live.cancelled == 0
    node._command('watcher','surface','',[])
    surface=Handle(2); node.replies[1].resolve(surface)
    clock.now=104; node._tick()
    assert live.cancelled == 1 and surface.cancelled == 0

def test_mission_remains_independent_of_browser_lease(rig):
    node, clock=rig
    node._command('pilot','move_forward','{"duration":1}',[])
    node._mission_running=lambda: 'autonomous'
    clock.now=104; handle=Handle(); node.replies[0].resolve(handle)
    assert handle.cancelled == 0

def test_expired_pilot_cannot_dispatch_before_timer(rig):
    node, clock=rig; clock.now=104
    assert not node._command('pilot','move_forward','{"duration":30}',[]).ok
    assert node.sent == []

def test_anonymous_watcher_pad_cannot_borrow_a_live_pilots_lease(rig):
    node, _clock = rig
    node._teleop_said = 0.0
    node._on_teleop(NS(linear=NS(x=1.0), angular=NS(z=0.0)))
    assert node.sent == []
    assert 'no operator identity' in node.logs[-1]['event']
    assert node.logs[-1].get('operator', '') != 'pilot'
    assert not node._command('watcher', 'move_forward', '{"duration":1}', []).ok
    assert node.sent == []
    assert node._command('pilot', 'move_forward', '{"duration":1}', []).ok
    assert node.sent == ['move_forward']
