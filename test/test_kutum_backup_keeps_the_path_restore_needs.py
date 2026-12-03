"""kutum/backup.sh keeps each source's path under the backup (#506).

The deck lives at ~/mongla/deck. Copied with a plain `rsync -a`, it landed at
<backup>/deck, so restoring the whole backup over ~ put it at ~/deck, where
nothing reads it. The script runs for real here, against a scratch "vehicle"
home reached through a fake ssh that runs each command locally: no network,
no vehicle.
"""
import os
import shutil
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
SCRIPT = ROOT / 'kutum/backup.sh'

FAKE_SSH = """#!/bin/sh
# ssh [-o X]... [-l user] host command...: run the command in the fake home.
while [ $# -gt 0 ]; do
  case "$1" in -o|-l|-p) shift 2 ;; -*) shift ;; *) break ;; esac
done
shift
cd "$FAKE_HOME" && HOME="$FAKE_HOME" exec sh -c "$*"
"""


@pytest.mark.skipif(shutil.which('rsync') is None, reason='rsync is not installed')
def test_a_backup_restores_the_deck_where_the_stack_reads_it(tmp_path):
    vehicle = tmp_path / 'vehicle'
    (vehicle / 'mongla/deck/courses').mkdir(parents=True)
    (vehicle / 'mongla/deck/bringup.yaml').write_text('nodes: {}\n')
    (vehicle / 'mongla/deck/courses/pool.yaml').write_text('floor: tiles\n')
    (vehicle / 'calib_down').mkdir()
    (vehicle / 'calib_down/a.png').write_bytes(b'x')
    bin_ = tmp_path / 'bin'
    bin_.mkdir()
    (bin_ / 'ssh').write_text(FAKE_SSH)
    (bin_ / 'ssh').chmod(0o755)
    backup = tmp_path / 'backup'
    env = dict(os.environ, PATH=f'{bin_}:{os.environ["PATH"]}', FAKE_HOME=str(vehicle),
               KUTUM_BACKUP=str(backup), RSYNC_RSH=str(bin_ / 'ssh'))
    r = subprocess.run(['bash', str(SCRIPT), 'fh1m@kutum.local'], env=env,
                       capture_output=True, text=True, timeout=60)
    assert r.returncode == 0, r.stdout + r.stderr
    got = backup / 'kutum'
    assert (got / 'mongla/deck/bringup.yaml').read_text() == 'nodes: {}\n'
    assert (got / 'mongla/deck/courses/pool.yaml').is_file()
    assert not (got / 'deck').exists(), 'the deck lost its parent folder'
    assert (got / 'calib_down/a.png').is_file()
    assert (got / '.backed-up').is_file()

    # Restoring the whole backup over a fresh home puts the deck back in place.
    fresh = tmp_path / 'fresh'
    shutil.copytree(got, fresh)
    assert (fresh / 'mongla/deck/bringup.yaml').is_file()
