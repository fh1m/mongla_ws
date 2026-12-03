"""Bench policy and complete loops, with explicit camera/board/clock boundaries."""
import ast
import io
import math
import sys
import threading
from pathlib import Path
from types import SimpleNamespace as NS
from urllib.parse import parse_qs, urlsplit
import pytest

@pytest.fixture
def bench():
    path = Path(__file__).resolve().parents[1] / 'tools' / 'bench' / 'srot_vision_bench.py'
    tree = ast.parse(path.read_text())
    names = {'state', 'MIX', 'PILOT_LEASE_S', 'FRAME_MAX_AGE_S'}
    tree.body = [n for n in tree.body if isinstance(n, (ast.FunctionDef, ast.ClassDef))
                 or isinstance(n, ast.Assign) and any(isinstance(t, ast.Name) and t.id in names for t in n.targets)]
    clock=NS(now=100.0)
    clock.monotonic=clock.perf_counter=lambda: clock.now
    def sleep(n):
        # A loop that never ends on the fake clock is a failure, not a hang
        # (issue #449: no lease expiry kept the worker driving forever).
        clock.now += max(n, .02)
        if clock.now > 160.0:
            raise AssertionError('command loop still running 60 s after start')
    clock.sleep=sleep
    env=dict(threading=threading, time=clock, math=math, sys=sys,
             BaseHTTPRequestHandler=object, parse_qs=parse_qs, urlsplit=urlsplit,
             _stop=threading.Event(), A=NS(hz=50,gain=25,dev='fixture',model='fixture',conf=.5,klass='person',device=0),
             K=[1],D=[],W=640,H=360,DEADBAND_DEG=2.5)
    exec(compile(tree,str(path),'exec'),env)
    env['_lease']=env['BenchLease']()
    env['BearingFilter']=lambda: NS(resets=0,update=lambda b,t:b)
    env['bearing_from_pixels']=lambda *a,**kw:NS(angle_x=.2)
    env['state']['observation']=(clock.now,object(),[NS(area=100,cx=400,cy=180,width=10,height=10)])
    env['clock']=clock
    return env

def ready(b):
    gen,_=b['_lease'].take(); b['_lease'].confirmed_disarmed(gen,True)

def post(b,path):
    h=b['Handler'](); h.path=path; h.wfile=io.BytesIO()
    h.send_response=lambda *a:None; h.send_header=lambda *a:None; h.end_headers=lambda:None
    h.do_POST(); return h.wfile.getvalue()

class Board:
    def __init__(self,b): self.b=b; self.calls=[]; self.outputs=[]
    def set_mode(self,mode): self.calls.append('mode'); return True,''
    def arm(self,timeout,abort): self.calls.append('arm'); return True,''
    def disarm(self,timeout):
        self.calls.append('disarm'); self.b['_stop'].set(); return True,''
    def manual(self,*args,**kw): self.outputs.append(tuple(args) if args else tuple(kw.values()))
    def telemetry(self): return NS(armed=True,mode='STABILIZE',depth_m=0,yaw_deg=0,rpm=())
    def get_param(self,*a,**kw): return 0

@pytest.mark.parametrize('boundary',['mode','arm'])
def test_http_disarm_during_blocking_command_is_preserved(bench,boundary):
    b=bench; ready(b); assert post(b,'/arm?pilot=one')==b'arming'
    fc=Board(b)
    if boundary=='mode':
        def mode(name): post(b,'/disarm'); return True,''
        fc.set_mode=mode
    else:
        def arm(timeout,abort):
            fc.calls.append('arm')
            post(b,'/disarm'); assert abort(); return True,''
        fc.arm=arm
    b['command_loop'](fc,NS(check=lambda:None))
    assert fc.calls[-1]=='disarm'
    assert all(all(x==0 for x in out) for out in fc.outputs)
    assert ('arm' in fc.calls) == (boundary == 'arm')

def test_camera_stall_cannot_starve_browser_expiry(bench):
    b=bench; ready(b); post(b,'/arm?pilot=one'); fc=Board(b)
    b['command_loop'](fc,NS(check=lambda:None))
    assert fc.calls==['mode','arm','disarm']
    assert b['clock'].now < 103.1
    assert any(out[1]>0 for out in fc.outputs)
    assert all(out[1]==0 for out in fc.outputs[-100:])

def test_other_viewer_cannot_extend_or_rearm_departed_lease(bench):
    b=bench; ready(b); post(b,'/arm?pilot=one')
    b['clock'].now=102.9; assert post(b,'/heartbeat?pilot=watcher')==b'watching'
    b['clock'].now=103.1; assert post(b,'/heartbeat?pilot=one')==b'watching'
    assert not b['_lease'].active()
    assert b'arm refused' in post(b,'/arm?pilot=one')

def test_repeated_arm_does_not_invalidate_same_live_command(bench):
    b=bench; ready(b); post(b,'/arm?pilot=one'); generation,_=b['_lease'].take()
    post(b,'/arm?pilot=one')
    assert b['_lease'].active(generation) and b['_lease'].take() is None

def test_stale_sender_cannot_send_after_new_lease(bench):
    b=bench; ready(b); post(b,'/arm?pilot=one'); old,_=b['_lease'].take()
    post(b,'/disarm'); gen,_=b['_lease'].take(); b['_lease'].confirmed_disarmed(gen,True)
    post(b,'/arm?pilot=two'); sent=[]
    b['_lease'].send(old,True,(0,1,0,0),lambda *a:sent.append(a))
    assert sent==[(0,0,0,0)]

def test_worker_disarms_before_link_close_on_detector_failure(bench):
    b=bench; events=[]
    b['PortGuard']=lambda dev:NS(acquire=lambda:events.append('guard'),release=lambda:events.append('release'))
    conn=NS(wait_heartbeat=lambda **kw:object(),close=lambda:events.append('close'))
    b['mavutil']=NS(mavlink_connection=lambda *a,**kw:conn)
    b['sp']=NS(SOURCE_SYSID=255,SOURCE_COMPID=191)
    fc=NS(disarm=lambda **kw:(events.append('disarm') or True,''),manual=lambda **kw:events.append('neutral'))
    b['SrotFC']=lambda *a,**kw:fc
    class Link:
        def __init__(self,fc):pass
        def __enter__(self): events.append('link'); return self
        def __exit__(self,*a): events.append('unlink')
    b['SrotStandaloneLink']=Link
    def fail(**kw): raise RuntimeError('fixture detector failed')
    b['make_detector']=fail
    b['worker']()
    assert events==['guard','link','disarm','neutral','disarm','unlink','close','release']
