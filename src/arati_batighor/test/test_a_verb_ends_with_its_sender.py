"""A verb sent by hand ends when its sender goes away, also when the manager accepts it only after that."""
from types import SimpleNamespace as NS
import pytest
import arati_batighor.operate as module
from arati_batighor.crew import Crew
from arati_batighor.operate import OperateNode
from arati_batighor.recording import Recorder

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
    node = object.__new__(OperateNode)
    node.crew = Crew(); node.crew.heard('ana', clock.now)
    node.hand_goals = {}; node._hand_handles = {}; node._pending_hand = {}; node._cancelled_hand = set()
    node.mission = None; node.logs = []; node.sent = []; node.replies = []
    node.recorder = Recorder()
    node._mission_running = lambda: ''
    node._log = lambda **kw: node.logs.append(kw)
    node._publish_state = lambda: None; node._flush_crew = lambda: None
    def send(goal):
        f = Future(); node.sent.append(goal.cmd); node.replies.append(f); return f
    node.move = NS(server_is_ready=lambda: True, send_goal_async=send)
    return node, clock

@pytest.mark.parametrize('accept_before_tick', [False, True])
def test_going_away_cancels_only_the_verb_they_sent(rig, accept_before_tick):
    node, clock = rig
    clock.now = 102.99
    assert node._command('ana', 'move_forward', '{"duration":30}', []).ok
    handle = Handle()
    if accept_before_tick: node.replies[0].resolve(handle)
    clock.now = 103.01; node._tick()
    if not accept_before_tick: node.replies[0].resolve(handle)
    for clock.now in (104,105,120): node._tick()
    assert handle.cancelled == 1
    assert node.sent == ['move_forward']  # no STOP for everyone

def test_late_acceptance_checks_time_without_timer(rig):
    node, clock = rig
    assert node._command('ana','move_forward','{"duration":30}',[]).ok
    clock.now=104; handle=Handle(); node.replies[0].resolve(handle)
    assert handle.cancelled == 1

def test_coming_back_does_not_revive_a_verb_from_before(rig):
    node, clock=rig
    assert node._command('ana','move_forward','{"duration":30}',[]).ok
    clock.now=104; node._tick(); node.crew.heard('ana',clock.now)
    handle=Handle(); node.replies[0].resolve(handle)
    assert handle.cancelled == 1

def test_a_live_verb_and_anyones_surface_are_not_cancelled(rig):
    node, clock=rig
    node._command('ana','move_forward','{"duration":1}',[])
    live=Handle(); node.replies[0].resolve(live)
    assert live.cancelled == 0
    node._command('raf','surface','',[])
    surface=Handle(2); node.replies[1].resolve(surface)
    clock.now=104; node._tick()
    assert live.cancelled == 1 and surface.cancelled == 0

def test_a_mission_does_not_depend_on_any_browser(rig):
    node, clock=rig
    node._command('ana','move_forward','{"duration":1}',[])
    node._mission_running=lambda: 'autonomous'
    clock.now=104; handle=Handle(); node.replies[0].resolve(handle)
    assert handle.cancelled == 0

def test_another_operators_verb_is_left_alone(rig):
    node, clock = rig
    node.crew.heard('raf', clock.now)
    for k, who in enumerate(('ana', 'raf')):
        assert node._command(who, 'move_forward', '{"duration":30}', []).ok
    anas, rafs = Handle(1), Handle(2)
    node.replies[0].resolve(anas); node.replies[1].resolve(rafs)
    clock.now = 102.0; node.crew.heard('raf', clock.now)
    clock.now = 104.0; node._tick()
    assert anas.cancelled == 1 and rafs.cancelled == 0

def test_an_anonymous_pad_moves_nothing(rig):
    node, _clock = rig
    node._teleop_said = 0.0
    node._on_teleop(NS(linear=NS(x=1.0), angular=NS(z=0.0)))
    assert node.sent == []
    assert 'no operator identity' in node.logs[-1]['event'] and not node.logs[-1].get('operator')
