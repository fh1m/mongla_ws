"""tools/pool/blackbox.py: the list finds every run, the timeline keeps what matters."""
import importlib.util
import json
import math
from pathlib import Path
from types import SimpleNamespace as NS

TOOL = Path(__file__).resolve().parents[1] / 'tools' / 'pool' / 'blackbox.py'
spec = importlib.util.spec_from_file_location('blackbox_reader', TOOL)
bb = importlib.util.module_from_spec(spec)
spec.loader.exec_module(bb)


def state(armed, mode, depth=math.nan):
    return NS(armed=armed, mode=mode, depth_m=depth)


def log(level, name, msg):
    return NS(level=level, name=name, msg=msg)


def test_the_timeline_keeps_state_changes_warnings_and_the_runner_and_drops_the_rest():
    events = [
        (100.0, '/mongla/state', state(False, 'MANUAL')),
        (100.5, '/mongla/state', state(False, 'MANUAL')),            # no change: dropped
        (101.0, '/rosout', log(20, 'mongla_mission_runner', '=== start ===')),
        (101.1, '/rosout', log(20, 'mongla_manager', 'chatter')),    # manager INFO: dropped
        (102.0, '/rosout', log(40, 'mongla_manager', 'arm -> FAILED')),
        (103.0, '/mongla/state', state(True, 'AUTO', -0.2)),
    ]
    lines = bb.timeline(events, 100.0)
    assert len(lines) == 4
    assert lines[0].split() == ['0.0', 's', 'state', 'disarmed', 'MANUAL', 'depth', '--']
    assert 'mongla_mission_runner: === start ===' in lines[1]
    assert 'ERROR' in lines[2] and 'arm -> FAILED' in lines[2]
    assert lines[3].endswith('ARMED AUTO  depth 0.20 m')


def test_the_list_finds_runs_in_any_run_folder_oldest_first(tmp_path):
    for run, name in (('20261218-0900', 'gate-20261218-091500'),
                      ('20261217-1000', 'pool_route-20261217-101500')):
        d = tmp_path / run / 'blackbox' / name
        (d / 'bag').mkdir(parents=True)
        (d / 'verdict.json').write_text(json.dumps(
            {'mission': name.split('-')[0], 'outcome': 'ok', 'duration_s': 12.0, 'started': run}))
    found = bb.find((tmp_path,))
    assert [d.name for d in found] == ['pool_route-20261217-101500', 'gate-20261218-091500']
    assert 'pool_route' in bb.row(found[0]) and ' ok ' in bb.row(found[0])
