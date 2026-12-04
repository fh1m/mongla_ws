"""`drive`: one leased compound leg on MANUAL_CONTROL (#614).

Surge, sway, heave and yaw rate travel in ONE frame. The leg is leased: it
ends at `duration`, on abort, or when the mode it was admitted in is lost,
and it always ends neutral. SURFACE is never left. The result says which axes
the mode honours, and that stock firmware streams no roll or pitch.
"""
from types import SimpleNamespace as NS

import pytest

from mongla_control import drive_verb as dv
from mongla_control.errors import MovementError


# ── the demand ────────────────────────────────────────────────────────────────
def test_axes_are_fractions_of_the_gain_cap():
    d = dv.drive_demand(surge=1.0, sway=-0.5, heave=0.0, yaw_rate=0.25, gain=40.0)
    assert d == {'fwd_pct': 40.0, 'lat_pct': -20.0, 'up_pct': 0.0, 'yaw_pct': 10.0}


@pytest.mark.parametrize('bad', [
    dict(surge=float('nan')), dict(sway=1.5), dict(heave=-1.01),
    dict(yaw_rate=float('inf')), dict(gain=0.0), dict(gain=101.0),
])
def test_a_demand_outside_its_range_is_refused_not_clamped(bad):
    args = dict(surge=0.0, sway=0.0, heave=0.0, yaw_rate=0.0, gain=30.0)
    args.update(bad)
    with pytest.raises(ValueError):
        dv.drive_demand(**args)


def test_the_lease_is_bounded():
    assert dv.lease_refusal(0.0) and dv.lease_refusal(-1.0)
    assert dv.lease_refusal(dv.DRIVE_MAX_LEASE_S + 0.1)
    assert dv.lease_refusal(float('nan'))
    assert dv.lease_refusal(2.0) == ''


# ── the leg ───────────────────────────────────────────────────────────────────
class _Clock:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t

    def sleep(self, s):
        self.t += s


def _loop(**kw):
    clock = _Clock()
    frames = []
    args = dict(send=lambda **f: frames.append(f), demand={
        'fwd_pct': 20.0, 'lat_pct': -10.0, 'up_pct': 5.0, 'yaw_pct': 8.0},
        duration=1.0, abort_fn=lambda: False, guard=lambda: '',
        clock=clock, sleep=clock.sleep)
    args.update(kw)
    return dv.drive_loop(**args), frames


def test_the_leg_runs_its_lease_then_ends():
    out, frames = _loop()
    assert out.code == dv.DONE
    assert len(frames) == pytest.approx(1.0 / dv.DRIVE_PERIOD_S, abs=1)


def test_every_frame_carries_all_four_axes():
    _, frames = _loop()
    assert all(f == {'fwd_pct': 20.0, 'lat_pct': -10.0, 'up_pct': 5.0, 'yaw_pct': 8.0}
               for f in frames)


def test_abort_ends_the_leg_before_another_frame():
    ticks = iter([False, False, True])
    out, frames = _loop(abort_fn=lambda: next(ticks))
    assert out.code == dv.ABORTED and len(frames) == 2


def test_losing_the_admitted_mode_ends_the_leg():
    answers = iter(['', 'board left DEPTH_HOLD'])
    out, frames = _loop(guard=lambda: next(answers))
    assert out.code == dv.LOST and 'DEPTH_HOLD' in out.reason and len(frames) == 1


# ── what the mode honours ─────────────────────────────────────────────────────
def test_depth_hold_says_heave_moves_the_target_and_no_roll_pitch():
    text = dv.honoured_axes('DEPTH_HOLD')
    assert 'depth target' in text and 'no streamed roll or pitch' in text


def test_stabilize_says_heave_is_open_loop():
    text = dv.honoured_axes('STABILIZE')
    assert 'open-loop' in text and 'no streamed roll or pitch' in text


# ── the verb ──────────────────────────────────────────────────────────────────
class _Host(dv.DriveVerb):
    def __init__(self, mode='DEPTH_HOLD'):
        self.sent, self.neutral = [], 0
        self.log = NS(info=lambda *_: None, warning=lambda *_: None)
        self.fc = NS(get_mode=lambda: mode, depth_hold_refusal=lambda: '',
                     mode_kept_refusal=lambda m: '')
        self._abort_fn = lambda: False

    def _command_scope(self, _name):
        import contextlib
        return contextlib.nullcontext()

    def _make_result(self, ok, msg, **kw):
        return NS(success=ok, message=msg, **kw)

    def _send_neutral_and_settle(self):
        self.neutral += 1


def test_surface_is_never_left_and_nothing_is_sent(monkeypatch):
    h = _Host(mode='SURFACE')
    monkeypatch.setattr(dv, '_srot_drive', lambda fc, **kw: h.sent.append(kw))
    r = h.drive(surge=0.5, duration=1.0)
    assert r.success is False and 'SURFACE' in r.message and h.sent == []


def test_a_refused_demand_sends_nothing(monkeypatch):
    h = _Host()
    monkeypatch.setattr(dv, '_srot_drive', lambda fc, **kw: h.sent.append(kw))
    r = h.drive(surge=2.0, duration=1.0)
    assert r.success is False and h.sent == [] and h.neutral == 0


def test_the_leg_ends_neutral_even_when_a_send_raises(monkeypatch):
    h = _Host()

    def boom(fc, **kw):
        raise RuntimeError('link gone')
    monkeypatch.setattr(dv, '_srot_drive', boom)
    with pytest.raises(RuntimeError):
        h.drive(surge=0.5, duration=0.2)
    assert h.neutral == 1


def test_a_completed_leg_reports_the_honoured_axes(monkeypatch):
    h = _Host()
    monkeypatch.setattr(dv, '_srot_drive', lambda fc, **kw: h.sent.append(kw))
    monkeypatch.setattr(dv.time, 'sleep', lambda _s: None)
    r = h.drive(surge=0.5, yaw_rate=0.2, duration=0.2)
    assert r.success is True and 'no streamed roll or pitch' in r.message
    assert h.sent and h.neutral == 1


def test_admission_failure_is_a_refusal(monkeypatch):
    h = _Host()

    def refuse(*_a, **_k):
        raise MovementError('drive: DEPTH_HOLD unconfirmed')
    monkeypatch.setattr(dv, '_require_srot_vision_mode', refuse)
    r = h.drive(surge=0.5, duration=1.0)
    assert r.success is False and 'unconfirmed' in r.message and h.neutral == 0
