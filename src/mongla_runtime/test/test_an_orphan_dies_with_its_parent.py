"""A registered child dies when its parent exits (issue #363).

The docstring promised more than registration gives: a parent that exits
before the call is not covered. This holds what it does give, in disposable
processes: after registration, the parent's exit SIGTERMs the child.
"""
import os
import subprocess
import sys
import time
from pathlib import Path

import pytest

pytestmark = pytest.mark.skipif(sys.platform != 'linux', reason='prctl is Linux only')
PKG = str(Path(__file__).resolve().parents[1])

CHILD = ("import sys, time; sys.path.insert(0, %r); "
         "from mongla_runtime.orphan import die_with_parent; "
         "ok = die_with_parent(); print('registered' if ok else 'refused', flush=True); "
         "time.sleep(30)") % PKG

MIDDLE = ("import subprocess, sys; "
          "c = subprocess.Popen([sys.executable, '-c', %r], stdout=subprocess.PIPE, text=True); "
          "print(c.pid, c.stdout.readline().strip(), flush=True)") % CHILD


def _alive(pid: int) -> bool:
    try:
        with open(f'/proc/{pid}/stat') as f:
            return f.read().split()[2] != 'Z'
    except (FileNotFoundError, ProcessLookupError):
        # Gone between the open and the read: the read fails with ESRCH.
        return False


def test_the_parents_exit_after_registration_terminates_the_child():
    out = subprocess.run([sys.executable, '-c', MIDDLE], capture_output=True,
                         text=True, timeout=20).stdout.split()
    pid, said = int(out[0]), out[1]
    try:
        assert said == 'registered'
        deadline = time.monotonic() + 5.0
        while _alive(pid) and time.monotonic() < deadline:
            time.sleep(0.05)
        assert not _alive(pid), 'the child outlived its parent after registering'
    finally:
        try:
            os.kill(pid, 9)
        except ProcessLookupError:
            pass        # already gone, which is what the test wants
