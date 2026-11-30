"""Terminal alignment evidence must include current range and capture freshness."""
import math
from types import SimpleNamespace as NS
from unittest.mock import patch
import pytest
from mongla_control.motion_vision import align_loop, ALIGNED, DRIFTED
from mongla_control.motion_vision.control import _forward_range_hold, _clamp
class Clock:
    def __init__(self): self.t=100.0
    def now(self): return self.t
    def sleep(self, dt): self.t+=dt
class Log:
    def __init__(self): self.lines=[]
    def __getattr__(self, name): return lambda msg,*a,**k:self.lines.append((name,str(msg)))
class FC:
    def __init__(self): self.frames=[]
    def manual(self,**kw): self.frames.append(kw)
class Writers:
    def __init__(self,clock): self.clock=clock; self.stop=None
    def neutral(self):
        if self.stop is None: self.stop=self.clock.now()
    def forward(self,p): pass
    def lateral(self,p): pass
def box(**kw):
    d=dict(ex=0.0,ey=0.0,w_frac=.2,h_frac=.2,age_s=.01,
           coasted=False,track_id=1,source='detector',score=.9)
    d.update(kw); return NS(**d)
class Vision:
    def __init__(self,fn): self.fn=fn
    def image_size(self): return 640,480
    def info_seen(self): return True
    def bbox_error(self,*a,**kw): return self.fn()
    def list_classes(self): return ['target']

def align_probe(name, sample_fn, **override):
    clock=Clock(); fc=FC(); w=Writers(clock); log=Log(); shots=[]
    opts=dict(fc=fc,vision_state=Vision(lambda:sample_fn(clock,w)),target_class='target',
        axes={'lat'},offsets={},err_px=40.0,duration=2.0,gain=30.0,
        brake=False,writers=w,log=log,abort_fn=lambda:False,mixer_aware=False,
        on_locked=lambda: shots.append(clock.now()-100.0))
    opts.update(override)
    with patch('time.monotonic',clock.now),patch('time.sleep',clock.sleep):
        out=align_loop(**opts)
    result=dict(probe=name,outcome=vars(out),shots_s=shots,
        peak_fwd=max([abs(x['fwd']) for x in fc.frames]or[0]),
        peak_lat=max([abs(x['lat']) for x in fc.frames]or[0]),
        log=[(level,msg) for level,msg in log.lines if 'low detector FPS' not in msg])
    return result


def test_blocked_approach_is_not_arrival_or_fire():
    r = align_probe('blocked', lambda c,w:box(), fwd_fill=.8,
        standoff_max_tilt_deg=35., obliquity_fn=lambda:50.)
    assert r['outcome']['code'] != ALIGNED and r['shots_s'] == []
    assert r['peak_fwd'] == 0

def test_post_stop_verification_includes_range():
    r = align_probe('range', lambda c,w:box(w_frac=.8 if w.stop is None else .2,
        h_frac=.8 if w.stop is None else .2), fwd_fill=.8, on_locked=None)
    assert r['outcome']['code'] == DRIFTED
    assert r['outcome']['fill'] == pytest.approx(.2)

def test_old_capture_does_not_refresh_pass_fire_grace():
    r = align_probe('frozen',lambda c,w:box(ex=.8, age_s=c.now()-100.),
        fire_pass=True,duration=1.8,lost_grace_s=1.)
    assert r['shots_s'] == []

def test_previous_lock_cannot_authorize_fire_on_expired_evidence():
    r=align_probe('expired', lambda c,w:box(age_s=.01 if c.now()-100.<.2 else .9),
        hold_s=2.,fire_t=1.,duration=1.5)
    assert r['shots_s'] == []

def test_current_standoff_still_completes_and_fires():
    r=align_probe('fresh',lambda c,w:box(w_frac=.8,h_frac=.8),fwd_fill=.8)
    assert r['outcome']['code'] == ALIGNED and len(r['shots_s']) == 1

@pytest.mark.parametrize('bad',[math.nan,math.inf,-math.inf])
def test_nonfinite_control_cannot_become_a_gain_limit(bad):
    with pytest.raises(ValueError):
        _clamp(bad,-30.,30.)
