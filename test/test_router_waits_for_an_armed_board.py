"""A router that dies while the board is armed must not reopen its port and reset it.

Runs the real kutum/system/systemd/srot-router-hold on files whose times are chosen, and
the manager's side (`armed_marker.py`) that writes the one it reads (BUGS B-171).
"""
import importlib.util
import os
import re
import subprocess
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
UNITS = ROOT / 'kutum/system/systemd'
HOLD = UNITS / 'srot-router-hold'


def _marker_module():
    path = ROOT / 'src/arati_manager/arati_manager/armed_marker.py'
    spec = importlib.util.spec_from_file_location('armed_marker', path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _wait(tmp_path, *, armed_ago=None, port_ago=100, hold=3):
    """Seconds the script waited. The port's time is when the device appeared."""
    marker, port = tmp_path / 'armed', tmp_path / 'srot'
    port.symlink_to('/dev/null')
    now = time.time()
    os.utime(port, (now - port_ago,) * 2, follow_symlinks=False)
    if armed_ago is not None:
        marker.touch()
        os.utime(marker, (now - armed_ago,) * 2)
    t = time.monotonic()
    r = subprocess.run([str(HOLD), str(marker), str(port), str(hold)],
                       capture_output=True, text=True, timeout=20)
    assert r.returncode == 0, r.stderr
    return time.monotonic() - t, r.stdout


def test_a_dead_router_waits_out_an_armed_board(tmp_path):
    took, said = _wait(tmp_path, armed_ago=0)
    assert 2.0 <= took <= 5.0 and 'ARMED' in said


def test_a_disarmed_board_or_an_old_heartbeat_is_not_waited_for(tmp_path):
    (tmp_path / 'a').mkdir()
    (tmp_path / 'b').mkdir()
    assert _wait(tmp_path / 'a')[0] < 0.8
    assert _wait(tmp_path / 'b', armed_ago=30)[0] < 0.8


def test_a_usb_drop_reopens_at_once(tmp_path):
    """The board kept running through those, armed (B-154): a wait would lose the run."""
    assert _wait(tmp_path, armed_ago=3, port_ago=0, hold=10)[0] < 0.8


def test_removing_the_marker_ends_the_wait(tmp_path):
    marker = tmp_path / 'armed'
    marker.touch()
    p = subprocess.Popen([str(HOLD), str(marker), str(tmp_path / 'no-port'), '30'])
    time.sleep(0.5)
    assert p.poll() is None
    marker.unlink()
    assert p.wait(timeout=3) == 0


def test_the_unit_runs_it_and_both_sides_name_one_file():
    unit = (UNITS / 'srot-router.service').read_text()
    assert 'ExecStartPre=/usr/local/sbin/srot-router-hold' in unit
    hold = int(re.search(r'HOLD=\$\{3:-(\d+)\}', HOLD.read_text()).group(1))
    limit = int(re.search(r'TimeoutStartSec=(\d+)', unit).group(1))
    assert hold + 10 <= limit, 'systemd would kill the wait'
    assert f'{{1:-{_marker_module().PATH}}}' in HOLD.read_text()
    for script in ('setup.sh', 'doctor.sh'):
        assert 'srot-router-hold' in (ROOT / 'kutum' / script).read_text()


def test_the_manager_writes_what_the_board_said(tmp_path):
    m = _marker_module().ArmedMarker(str(tmp_path / 'armed'))
    f = tmp_path / 'armed'
    m.note(None)
    assert not f.exists()
    m.note(True)
    os.utime(f, (1.0, 1.0))
    m.note(None)                                  # quiet: the last heartbeat's time stays
    assert f.stat().st_mtime == 1.0
    m.note(True)
    assert time.time() - f.stat().st_mtime < 2.0
    m.note(False)
    assert not f.exists()
    m.path = str(tmp_path / 'missing' / 'armed')
    m.note(True)
    assert m.failed


def test_the_telemetry_tick_keeps_it():
    src = (ROOT / 'src/arati_manager/arati_manager/node_telemetry.py').read_text()
    tick = src[src.index('    def telemetry_tick(self):'):]
    assert 'self._note_armed_marker()' in tick[:600]
    assert 'marker.note(self.fc.armed_state())' in src
