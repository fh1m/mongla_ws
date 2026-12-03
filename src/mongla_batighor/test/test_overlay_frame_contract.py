"""Display callbacks clear retired evidence; rolling trails continue publishing."""
import ast
import time
from collections import deque
from pathlib import Path
from types import SimpleNamespace as N
from mongla_vision.detection.stream import StreamGate


def source_definitions(names,env):
    path=Path(__file__).parents[1]/'mongla_batighor/overlay.py'
    tree=ast.parse(path.read_text());defs=[n for n in ast.walk(tree) if isinstance(n,(ast.FunctionDef,ast.ClassDef)) and n.name in names]
    exec(compile(ast.fix_missing_locations(ast.Module(body=defs,type_ignores=[])),str(path),'exec'),env)

def frame(sec,gen=1,observed=True,model='gate'):
    return N(header=N(stamp=N(sec=sec,nanosec=0)),producer_id='one',generation=gen,
             model_identity=model,observed=observed,detections=[])

def test_reset_and_delayed_derived_frames_cannot_leave_old_layers():
    streams={k:StreamGate() for k in ('detections','tracks','lock','candidates','contours','features')}
    latest={k:None for k in streams};latest.update(arrivals=deque(),size=(640,480))
    draws=[];published=[];said=[];trails=N(paths={'old':[1]})
    env=dict(latest=latest,draw=lambda:draws.append(1),streams=streams,trails=trails,
             pub=N(publish=published.append),say=said.append,cam='forward',time=time,
             self=N(get_clock=lambda:N(now=lambda:N(nanoseconds=100*10**9))),
             annotate=lambda stamp,**kw:stamp,
             same_frame=lambda msg,stamp:msg is not None and msg.header.stamp==stamp,
             caption=lambda *a,**kw:dict(lines=['model','rate']))
    source_definitions({'on_detections','on_same_frame'},env)
    env['on_detections'](frame(100));env['on_same_frame']('lock')(frame(100))
    assert latest['lock'] is not None
    env['on_detections'](frame(101,2,False,'hole'))
    assert latest['detections'] is None and latest['lock'] is None
    assert not latest['arrivals'] and not trails.paths
    assert said[-1]['state']=='waiting'
    env['on_same_frame']('lock')(frame(102))
    assert latest['lock'] is None
    env['on_detections'](frame(102,2,True,'hole'))
    assert latest['model']=='hole' and len(latest['arrivals'])==1

def test_rolling_window_update_is_reported_when_length_stays_constant():
    env=dict(TRACK_S=180.,TRACK_STEP_M=.05)
    source_definitions({'Track'},env);track=env['Track']()
    changed=[t for t in range(201) if track.note(t,t,0,0,'odom')]
    assert changed[-1]==200 and len(track.points)==181
    assert not track.note(200,200,0,0,'odom')
    assert track.note(200.02,200,0,0,'new_frame')
