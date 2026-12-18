"""The blackbox records a mission alone and leaves a verdict, opt-in per mission."""
import json
import shlex
import sys
from pathlib import Path

from mongla_planner import blackbox

STACK = Path(__file__).resolve().parents[3] / 'kutum' / 'stack.sh'


def test_opt_in_by_flag_or_by_the_deck_list_and_never_otherwise(tmp_path):
    listing = tmp_path / 'blackbox'
    assert not blackbox.wanted('pool_route', False, listing)          # no file: off
    listing.write_text('# missions that always record\npool_route  # the video run\n\ngate\n')
    assert blackbox.wanted('pool_route', False, listing)
    assert blackbox.wanted('gate', False, listing)
    assert not blackbox.wanted('pool', False, listing)                # a name, not a prefix
    assert not blackbox.wanted('the', False, listing)                 # comments are not names
    assert blackbox.wanted('anything', True, listing)


def test_the_outcome_word_follows_how_mission_py_ended():
    assert blackbox.outcome(0, True) == 'ok'
    assert blackbox.outcome(0, False) == 'no-disarm'
    assert blackbox.outcome(1, True) == 'failed'
    assert blackbox.outcome(130, True) == 'aborted'


def test_a_run_leaves_its_verdict_and_the_recorder_is_stopped_by_sigint(tmp_path):
    # A stand-in recorder that only exits on SIGINT, in its own session, as rosbag2 does.
    launched = []

    def popen(cmd, **kw):
        import subprocess
        launched.append(cmd)
        script = 'import signal,sys,time\nsignal.signal(signal.SIGINT, lambda *a: sys.exit(0))\ntime.sleep(60)'
        return subprocess.Popen([sys.executable, '-c', script], **kw)

    box = blackbox.Blackbox('pool_route', root=str(tmp_path), popen=popen).start()
    assert launched[0][:5] == ['ros2', 'bag', 'record', '-s', 'mcap']
    assert launched[0][-1] == str(box.dir / 'bag')
    import time
    time.sleep(0.3)
    path = box.stop(1, True, 'RuntimeError: preflight refused: no depth')
    v = json.loads(path.read_text())
    assert v['mission'] == 'pool_route' and v['outcome'] == 'failed'
    assert v['failure'].startswith('RuntimeError') and v['recorder_exit'] == 0
    assert path.parent.parent == tmp_path / 'blackbox'


def test_the_stack_and_the_blackbox_record_the_same_topics():
    line = next(ln for ln in STACK.read_text().splitlines() if ln.startswith('BAG_ARGS='))
    assert tuple(shlex.split(line.split('=', 1)[1])[0].split()) == blackbox.RECORD_ARGS
