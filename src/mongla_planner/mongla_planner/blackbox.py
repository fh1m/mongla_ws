"""The blackbox: one mission, its own bag and a verdict, so a failed run can be read later.

    mission pool_route --blackbox          # this run
    echo pool_route >> ~/mongla/deck/blackbox   # every run of it, from any front end

Opt-in per mission (owner, 2026-12-18). `mission.py` starts it before it connects,
so a refused preflight is recorded too, and stops it after the disarm. The folder:

    <run dir>/blackbox/<mission>-<YYYYmmdd-HHMMSS>/
        bag/          every topic, zstd MCAP, raw images left out (RECORD_ARGS)
        verdict.json  mission, outcome, exit code, the failure, start, end, code version

The stack's own bag (`kutum/stack.sh`) records the same topics for the whole session;
the blackbox is what a mission keeps of itself when it runs outside the stack, or
when one run must be handed on alone. `tools/pool/blackbox.py` lists and reads them.
"""
from __future__ import annotations

import json
import os
import signal
import socket
import subprocess
import time
from pathlib import Path

from .dsl_report import _git_sha, _run_dir
from .missions import deck_dir

# Every topic but raw images, zstd-compressed. kutum/stack.sh records the same set;
# test_blackbox.py holds the two equal.
RECORD_ARGS = ('--all-topics', '--include-hidden-topics',
               '--exclude-topic-types', 'sensor_msgs/msg/Image',
               '--storage-preset-profile', 'zstd_fast')
STOP_WAIT_S = 10.0     # rosbag2 closes the MCAP on SIGINT; its footer is the index


def deck_list() -> Path:
    """The deck file naming missions that always record: one name per line, # comments."""
    return deck_dir().parent / 'blackbox'


def wanted(name: str, flag: bool, listing: Path | None = None) -> bool:
    if flag:
        return True
    path = listing or deck_list()
    try:
        lines = path.read_text(encoding='utf-8').splitlines()
    except OSError:
        return False
    return name in {ln.split('#', 1)[0].strip() for ln in lines}


def code_version() -> str:
    """The git SHA, or on Kutum the release folder ~/mongla_ws points at (it has no .git)."""
    return _git_sha() or os.path.basename(os.path.realpath(os.path.expanduser('~/mongla_ws')))


def outcome(exit_code: int, disarmed: bool) -> str:
    """The verdict's one word: how the run ended, as `mission.py` saw it."""
    if exit_code == 130:
        return 'aborted'
    if exit_code == 0 and disarmed:
        return 'ok'
    return 'failed' if exit_code else 'no-disarm'


class Blackbox:
    def __init__(self, mission: str, root: str | None = None, popen=subprocess.Popen):
        stamp = time.strftime('%Y%m%d-%H%M%S')
        self.dir = Path(root or _run_dir()) / 'blackbox' / f'{mission}-{stamp}'
        self.mission, self._popen, self.proc = mission, popen, None
        self.started = time.time()

    def start(self) -> 'Blackbox':
        self.dir.mkdir(parents=True, exist_ok=True)
        cmd = ['ros2', 'bag', 'record', '-s', 'mcap', *RECORD_ARGS, '-o', str(self.dir / 'bag')]
        log = open(self.dir / 'recorder.log', 'w', encoding='utf-8')
        # Its own process group: the operator's Ctrl-C reaches the mission, which
        # aborts and disarms, and only then stops the recorder, so the abort is in the bag.
        self.proc = self._popen(cmd, stdout=log, stderr=subprocess.STDOUT,
                                stdin=subprocess.DEVNULL, start_new_session=True)
        log.close()
        return self

    def stop(self, exit_code: int, disarmed: bool, failure: str = '') -> Path:
        if self.proc is not None and self.proc.poll() is None:
            try:
                os.killpg(self.proc.pid, signal.SIGINT)
                self.proc.wait(timeout=STOP_WAIT_S)
            except subprocess.TimeoutExpired:
                os.killpg(self.proc.pid, signal.SIGKILL)   # the MCAP stays readable to `mcap recover`
            except ProcessLookupError:
                pass
        ended = time.time()
        verdict = {
            'mission': self.mission, 'outcome': outcome(exit_code, disarmed),
            'exit_code': exit_code, 'disarmed': disarmed, 'failure': failure,
            'started': time.strftime('%Y-%m-%dT%H:%M:%S', time.localtime(self.started)),
            'duration_s': round(ended - self.started, 1),
            'recorder_exit': None if self.proc is None else self.proc.poll(),
            'code': code_version(), 'host': socket.gethostname(),
        }
        path = self.dir / 'verdict.json'
        path.write_text(json.dumps(verdict, indent=2) + '\n', encoding='utf-8')
        return path
