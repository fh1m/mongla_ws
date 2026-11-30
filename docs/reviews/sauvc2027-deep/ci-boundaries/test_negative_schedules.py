"""Force the two legal schedules that the original fixtures assumed away."""
from pathlib import Path
import sys
import threading
import subprocess
import linecache
from types import SimpleNamespace, ModuleType

import cv2

ROOT=Path('/workspace/scratch/d72739b25af0/worktrees/ci-boundaries-20261201')
for p in (ROOT/'src/mongla_control',ROOT/'src/mongla_control/test',ROOT/'src/mongla_vision'):
    sys.path.insert(0,str(p))
BASE='77a2026437a19891aec795f12444c0ddb17cf013'
def original(relative,name):
    source=subprocess.check_output(['git','-C',str(ROOT),'show',f'{BASE}:{relative}'],text=True)
    module=ModuleType(name)
    module.__file__=str(ROOT/relative)
    filename=f'<git {BASE}:{relative}>'
    linecache.cache[filename]=(len(source),None,source.splitlines(keepends=True),filename)
    exec(compile(source,filename,'exec'),module.__dict__)
    return module
params=original('src/mongla_control/test/test_param_replies_survive_concurrency.py','original_params')
from mongla_vision.calibration import guide_capture


def test_timer_replies_before_request_threads_is_a_legal_fixture_schedule():
    fc=params._fc()
    fc.note_param_value(params._reply('WARMUP',0))
    got=set();replies_sent=threading.Event();note=fc.note_param_value
    def record(msg):
        note(msg)
        got.add(msg.param_id.decode())
        if got == {'SERVO9_ROLE','JS_GAIN_DEFAULT'}:replies_sent.set()
    fc.note_param_value=record
    params._board(fc,[('SERVO9_ROLE',2.0),('JS_GAIN_DEFAULT',1.0)])
    # The original fixture starts this board thread before either request
    # thread. Schedule it first, without changing production freshness rules.
    assert replies_sent.wait(2)
    out={}
    threads=[threading.Thread(target=lambda key=key,name=name:out.__setitem__(key,fc.get_param(name,timeout=1.0)))
             for key,name in [('role','SERVO9_ROLE'),('gain','JS_GAIN_DEFAULT')]]
    for t in threads:t.start()
    for t in threads:t.join(2)
    assert out == {'role':2.0,'gain':1.0}


def test_equal_wall_reads_within_a_frame_do_not_complete_two_holds(tmp_path,monkeypatch):
    mod=original('src/mongla_vision/test/test_runtime_capture_and_build_contracts.py','original_capture_test')
    frame=[0];now=[1.0];find=cv2.findChessboardCorners
    def found(*args,**kwargs):
        frame[0]+=1
        now[0]=1.0+0.5*(frame[0]-1)
        return find(*args,**kwargs)
    monkeypatch.setattr(guide_capture,'time',SimpleNamespace(time=lambda:now[0],sleep=lambda _:None))
    monkeypatch.setattr(cv2,'findChessboardCorners',found)
    mod.test_real_opencv_sharpness_reaches_capture(tmp_path,monkeypatch,False)
