"""A model announcement/reset cannot count as a new model's inference."""
import math
from collections import deque
from types import SimpleNamespace as N
from unittest.mock import MagicMock
import pytest
from arati_planner.dsl_detections import SeeMixin
from arati_planner.dsl_detector import DetectorMixin

class Mission(SeeMixin,DetectorMixin):
    _DETECTOR_FRESH_S=1.0
    camera='forward'
    def _subscribe_detections(self,camera): pass

def frame(t, *, generation=1,producer='one',model='gate',observed=True):
    return N(header=N(stamp=N(sec=math.floor(t),nanosec=round(t%1*1e9))),
             producer_id=producer,generation=generation,model_identity=model,
             observed=observed,detections=[])

@pytest.fixture
def rig(monkeypatch):
    now=[1000.0]; monkeypatch.setattr('time.time',lambda:now[0]);monkeypatch.setattr('time.monotonic',lambda:now[0]-900)
    monkeypatch.setattr('arati_planner.dsl_detector.rclpy.spin_once', lambda *a, **k: None)
    m=Mission();m.log=MagicMock();m.client=N(node=object())
    m._det_cache={};m._det_seen={};m._det_warm=set();m._yaw_hist=deque()
    return m,now

def test_reset_retires_model_without_inventing_observation(rig):
    m,t=rig;m._on_detections('forward',frame(t[0]))
    assert m.active_models(timeout=0)==(('gate',),1)
    t[0]+=.1;m._on_detections('forward',frame(t[0],generation=2,model='hole',observed=False))
    assert m.active_models(timeout=0) is None
    assert 'forward' not in m._det_cache and 'forward' not in m._det_warm
    t[0]+=.1;m._on_detections('forward',frame(t[0],generation=1))
    assert m.active_models(timeout=0) is None
    m._on_detections('forward',frame(t[0],generation=2,model='hole'))
    assert m.active_models(timeout=0)==(('hole',),2)

def test_restarted_process_can_confirm_new_model_but_old_process_cannot_return(rig):
    m,t=rig;m._on_detections('forward',frame(t[0],generation=40))
    t[0]+=.1;m._on_detections('forward',frame(t[0],producer='two',model='hole'))
    assert m.active_models(timeout=0)==(('hole',),1)
    t[0]+=.1;m._on_detections('forward',frame(t[0],generation=41))
    assert m.active_models(timeout=0)==(('hole',),1)

@pytest.mark.parametrize('age',[6,-1])
def test_invalid_capture_age_cannot_confirm_model(rig,age):
    m,t=rig;m._on_detections('forward',frame(t[0]-age))
    assert m.active_models(timeout=0) is None

def test_invalid_heading_is_preserved_and_not_interpolated_over(rig):
    m,t=rig
    for stamp,yaw in ((999.8,10),(999.9,float('nan')),(1000,20)):
        msg=frame(stamp);msg.yaw_deg=yaw;msg.held_yaw_deg=yaw;m._on_state_yaw(msg)
    assert list(m._yaw_hist)[1][1] is None
    m._det_capture={'forward':(999,950000000)}
    assert m._turned_since('forward')==0

def test_old_observation_expires_without_transport_refresh(rig):
    m,t=rig;m._on_detections('forward',frame(t[0]));t[0]+=1.1
    assert m.active_models(timeout=0) is None
