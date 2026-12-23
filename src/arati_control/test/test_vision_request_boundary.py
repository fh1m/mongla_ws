import math, threading
from types import SimpleNamespace as NS
from unittest.mock import patch
import pytest
from arati_control import Arati, fields_for
from arati_control.fc.srot_fc import SrotFC
from arati_control.errors import MovementError
from arati_interfaces.action import Move
class Clock:
    t=100.0
    def now(self): return self.t
    def sleep(self,dt): self.t+=dt
class Log:
    def __getattr__(self,n): return lambda *a,**k:None
class Wire:
    def __init__(self): self.frames=[]
    def manual_control_send(self,target,x,y,z,r,buttons):
        self.frames.append(dict(target=target,x=x,y=y,z=z,r=r,buttons=buttons))
class Board(SrotFC):
    def __init__(self): self.master=NS(mav=Wire(), messages={}); self._tx_lock=threading.Lock()
    def other_pilot(self): return ''
    def get_mode(self): return 'STABILIZE'
    def is_armed(self): return True
    def armed_state(self): return True
    def get_attitude(self): return dict(depth=-.5,yaw=0.0)
    def send_neutral(self): self.manual(0.,0.,0.,0.)
class Vision:
    def image_size(self): return 640,480
    def info_seen(self): return True
    def bbox_error(self,*a,**k):
        return NS(ex=-.25,ey=0.,w_frac=.2,h_frac=.2,age_s=.01,
                  track_id=-1,coasted=False,source='detector',score=.9)
    def list_classes(self): return ['target']


@pytest.mark.parametrize('field',['offset_lat','offset_yaw','offset_depth','duration','gain','kp_lat','fire_t'])
@pytest.mark.parametrize('bad',[math.nan, math.inf, -math.inf])
def test_nonfinite_goal_is_rejected_before_wire(field,bad):
    board=Board(); arati=Arati(board,Log(),vision_state_provider=lambda c:Vision())
    requested=dict(camera='forward',target_class='target',axes='lat',duration=.3,
                   gain=30.,brake_off=True,verify_off=True,keep_mode=True)
    requested[field]=bad
    goal=Move.Goal()
    for key,value in requested.items():setattr(goal,key,value)
    goal.set_fields=list(requested)
    with pytest.raises(ValueError,match='non-finite'):
        kwargs=fields_for('vision_align',goal)
        arati.vision_align(**kwargs)
    assert board.master.mav.frames == []

@pytest.mark.parametrize('bad',[math.nan, math.inf, -math.inf, 'nan'])
def test_direct_python_call_has_same_boundary(bad):
    board=Board(); arati=Arati(board,Log())
    with pytest.raises(MovementError,match='offset_lat'):
        arati.vision_align('forward','target','lat',offset_lat=bad)
    assert board.master.mav.frames == []

def test_finite_negative_offset_correction_keeps_its_sign():
    clock=Clock(); board=Board(); arati=Arati(board,Log(),vision_state_provider=lambda c:Vision())
    with patch('time.monotonic',clock.now),patch('time.sleep',clock.sleep):
        arati.vision_align('forward','target','lat',offset_lat=0.,duration=.3,
                            gain=30.,brake_off=True,verify_off=True,keep_mode=True)
    assert any(f['y'] < 0 for f in board.master.mav.frames)
    assert all(f['y'] <= 0 for f in board.master.mav.frames)
