"""The Recording tab's half on Kutum: what each choice records, and the blackbox list."""
import subprocess
import sys
import time

import pytest

from mongla_batighor import recording as rec
from mongla_runtime.recording import RECORD_ARGS


def test_everything_is_the_blackbox_set_with_the_format_chosen_separately(tmp_path):
    cmd = rec.command('everything', 'zstd_small', '', tmp_path / 'r')
    assert cmd[:5] == ['ros2', 'bag', 'record', '-s', 'mcap']
    assert cmd[5:7] == ['--storage-preset-profile', 'zstd_small']
    assert tuple(cmd[7:-2]) == RECORD_ARGS[:-2]
    assert cmd[-2:] == ['-o', str(tmp_path / 'r')]


def test_each_format_names_its_storage_and_none_and_sqlite_add_no_preset(tmp_path):
    assert rec.command('telemetry', 'none', '', tmp_path)[3:6] == ['-s', 'mcap', '--include-hidden-topics']
    assert rec.command('telemetry', 'sqlite3', '', tmp_path)[3:5] == ['-s', 'sqlite3']
    assert '--storage-preset-profile' not in rec.command('vision', 'sqlite3', '', tmp_path)


def test_the_telemetry_profile_keeps_the_vehicle_and_drops_the_cameras():
    import re
    pat = re.compile(rec.TELEMETRY)
    for t in ('/mongla/state', '/mongla/imu', '/mongla/move/_action/status', '/rosout', '/diagnostics'):
        assert pat.search(t), t
    for t in ('/mongla/vision/forward/stream/compressed', '/mongla/statex'):
        assert not pat.search(t), t


@pytest.mark.parametrize('profile,fmt,regex,says', [
    ('custom', 'zstd_fast', '', 'needs a topic regex'),
    ('custom', 'zstd_fast', '([', 'does not compile'),
    ('all', 'zstd_fast', '', 'no profile'),
    ('everything', 'lz4', '', 'no format'),
])
def test_a_bad_choice_is_refused_in_words(tmp_path, profile, fmt, regex, says):
    with pytest.raises(rec.Refused, match=says):
        rec.command(profile, fmt, regex, tmp_path)


def test_ticking_a_blackbox_keeps_the_operators_own_lines(tmp_path):
    deck = tmp_path / 'blackbox'
    deck.write_text('# my notes\ngate   # the qualifier\n')
    assert rec.set_blackbox('pool_route', True, deck) == ['gate', 'pool_route']
    assert rec.set_blackbox('gate', False, deck) == ['pool_route']
    assert deck.read_text().splitlines()[0] == '# my notes'
    assert rec.set_blackbox('pool_route', True, deck) == ['pool_route']   # once, not twice
    with pytest.raises(rec.Refused):
        rec.set_blackbox('../etc', True, deck)


def _sleeper(cmd, **kw):
    script = 'import signal,sys,time\nsignal.signal(signal.SIGINT, lambda *a: sys.exit(0))\ntime.sleep(60)'
    return subprocess.Popen([sys.executable, '-c', script], **kw)


def test_one_recording_at_a_time_and_stop_says_where_it_went(tmp_path, monkeypatch):
    monkeypatch.setenv('MONGLA_RUN_DIR', str(tmp_path))
    r = rec.Recorder(popen=_sleeper)
    assert 'to ' in r.start('ana', 'telemetry', 'zstd_fast')
    with pytest.raises(rec.Refused, match='stop it first'):
        r.start('raf', 'everything', 'zstd_fast')
    now = r.state()['now']
    assert now['who'] == 'ana' and now['profile'] == 'telemetry'
    time.sleep(0.2)
    assert 'telemetry stopped' in r.stop()
    s = r.state()
    assert s['now'] is None and s['last']['profile'] == 'telemetry'
    assert r.stop() == 'nothing is recording from here'


def test_a_full_card_refuses_a_new_recording(tmp_path, monkeypatch):
    monkeypatch.setenv('MONGLA_RUN_DIR', str(tmp_path))
    monkeypatch.setattr(rec, 'MIN_FREE_GB', 1e9)
    with pytest.raises(rec.Refused, match='GB free'):
        rec.Recorder(popen=_sleeper).start('ana', 'everything', 'zstd_fast')
