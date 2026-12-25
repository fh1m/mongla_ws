"""Everyone with a name drives; whoever goes silent has their own verb stopped, and nobody else's.

Driven by a clock the test owns, so a timeout is a number and not a sleep.
"""
from arati_batighor.crew import ANYONE, ARM_CONFIRMS, LOST_S, Crew


def test_everyone_with_a_name_may_send_any_verb():
    c = Crew()
    for who in ('ana', 'raf'):
        for cmd in ('move_forward', 'mission', 'camera'):
            assert c.may_send(who, cmd).ok, (who, cmd)
    v = c.may_send('', 'move_forward')
    assert not v.ok and 'name' in v.message


def test_disarm_stop_and_surface_need_no_name():
    assert ANYONE == {'disarm', 'stop', 'surface'}
    for cmd in ANYONE:
        assert Crew().may_send('', cmd).ok, cmd


def test_arming_needs_both_confirmations():
    c = Crew()
    for ticked in ([], ['propellers_clear'], ['kill_switch_manned']):
        assert not c.may_send('ana', 'arm', ticked).ok, ticked
    assert c.may_send('ana', 'arm', sorted(ARM_CONFIRMS)).ok
    assert not c.may_send('', 'arm', sorted(ARM_CONFIRMS)).ok


def test_a_silent_browser_is_away_after_the_timeout_and_not_before():
    c = Crew()
    c.heard('ana', 1.0)
    assert c.tick(1.0 + LOST_S) is False and list(c.here) == ['ana']
    assert c.tick(1.0 + LOST_S + 0.01) is True and not c.here
    assert c.tick(10.0) is False                          # gone once, said once


def test_one_browsers_beat_does_not_stand_in_for_another():
    c = Crew()
    c.heard('ana', 0.0)
    for t in range(1, 10):
        c.heard('raf', float(t))
    assert list(c.here) == ['raf'] and c.visit('ana') == 0


def test_coming_back_is_a_new_visit():
    c = Crew()
    c.heard('ana', 0.0)
    first = c.visit('ana')
    c.heard('ana', 1.0)
    assert c.visit('ana') == first
    c.heard('ana', 1.0 + LOST_S + 0.1)                     # no tick between: the beat itself notices
    assert c.visit('ana') == first + 1


def test_who_comes_and_goes_is_written_down_and_nobody_is_not_a_name():
    c = Crew()
    c.heard('ana', 0.0)
    assert not c.heard('', 0.0).ok
    c.tick(LOST_S + 1)
    assert c.events == ['ana is here', f'ana is away: silent for {LOST_S:.0f} s']


def test_settings_are_closed_while_a_mission_runs():
    c = Crew()
    assert c.may_tune('raf', '').ok and not c.may_tune('', '').ok
    v = c.may_tune('ana', 'qualify')
    assert not v.ok and 'qualify' in v.message
