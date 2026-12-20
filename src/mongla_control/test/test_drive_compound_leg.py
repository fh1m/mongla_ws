"""`drive`: one leased compound leg on MANUAL_CONTROL (#614).

Surge, sway, heave and yaw rate travel in ONE frame. The leg is leased: it
ends at `duration`, on abort, or when the mode it was admitted in is lost,
and it always ends neutral. SURFACE is never left. The result says which axes
the mode honours. Pitch and roll are sent only to a board that says it reads
them (MC_EXT), and a leg that asks for one is refused otherwise.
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
    assert 'depth target' in text and 'roll and pitch held level' in text


def test_stabilize_says_heave_is_open_loop():
    text = dv.honoured_axes('STABILIZE')
    assert 'open-loop' in text and 'roll and pitch held level' in text


# ── the verb ──────────────────────────────────────────────────────────────────
class _Host(dv.DriveVerb):
    def __init__(self, mode='DEPTH_HOLD'):
        self.sent, self.neutral = [], 0
        self.log = NS(info=lambda *_: None, warning=lambda *_: None)
        self.ext = 0
        self.fc = NS(get_mode=lambda: mode, depth_hold_refusal=lambda mode='DEPTH_HOLD': '',
                     mode_kept_refusal=lambda m: '', manual_ext=lambda: self.ext)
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
    assert r.success is True and 'roll and pitch held level' in r.message
    assert h.sent and h.neutral == 1


def test_admission_failure_is_a_refusal(monkeypatch):
    h = _Host()

    def refuse(*_a, **_k):
        raise MovementError('drive: DEPTH_HOLD unconfirmed')
    monkeypatch.setattr(dv, '_require_srot_vision_mode', refuse)
    r = h.drive(surge=0.5, duration=1.0)
    assert r.success is False and 'unconfirmed' in r.message and h.neutral == 0


# ── pitch and roll (srot-control-board#126) ─────────────────────────
def test_a_leg_that_asks_for_pitch_is_refused_until_the_board_says_it_reads_it(monkeypatch):
    h = _Host()
    monkeypatch.setattr(dv, '_require_srot_vision_mode', lambda *a, **k: 'DEPTH_HOLD')
    monkeypatch.setattr(dv, '_srot_drive', lambda fc, **kw: h.sent.append(kw))
    r = h.drive(surge=0.2, pitch=0.25, duration=0.1)
    assert r.success is False and 'MC_EXT' in r.message and h.sent == []
    h.ext = 0x02                                  # the board reads roll only
    r = h.drive(surge=0.2, pitch=0.25, duration=0.1)
    assert r.success is False and 'pitch' in r.message and h.sent == []


def test_pitch_and_roll_ride_every_frame_and_are_not_scaled_by_the_gain(monkeypatch):
    h = _Host()
    h.ext = 0x03
    monkeypatch.setattr(dv, '_require_srot_vision_mode', lambda *a, **k: 'DEPTH_HOLD')
    monkeypatch.setattr(dv, '_srot_drive', lambda fc, **kw: h.sent.append(kw))
    monkeypatch.setattr(dv.time, 'sleep', lambda s: None)
    r = h.drive(surge=0.5, pitch=0.25, roll=-0.5, duration=0.05, gain=40.0)
    assert r.success is True and h.sent
    assert all(f['pitch'] == 0.25 and f['roll'] == -0.5 for f in h.sent)
    assert h.sent[0]['fwd_pct'] == 20.0
    assert 'pitch +0.25 of the lean limit' in r.message and 'roll -0.50' in r.message


def test_a_level_leg_names_no_attitude_axis_at_all(monkeypatch):
    h = _Host()
    h.ext = 0x03
    monkeypatch.setattr(dv, '_require_srot_vision_mode', lambda *a, **k: 'DEPTH_HOLD')
    monkeypatch.setattr(dv, '_srot_drive', lambda fc, **kw: h.sent.append(kw))
    monkeypatch.setattr(dv.time, 'sleep', lambda s: None)
    h.drive(surge=0.5, duration=0.05)
    assert h.sent and all('pitch' not in f and 'roll' not in f for f in h.sent)


def test_the_leg_ends_when_the_board_stops_saying_it_reads_the_axis(monkeypatch):
    h = _Host()
    h.ext = 0x01
    monkeypatch.setattr(dv, '_require_srot_vision_mode', lambda *a, **k: 'DEPTH_HOLD')

    def send(fc, **kw):
        h.sent.append(kw)
        h.ext = 0                                 # the announcement goes stale
    monkeypatch.setattr(dv, '_srot_drive', send)
    monkeypatch.setattr(dv.time, 'sleep', lambda s: None)
    r = h.drive(pitch=0.25, duration=5.0)
    assert r.success is False and len(h.sent) == 1 and 'MC_EXT' in r.message
    assert h.neutral == 1


@pytest.mark.parametrize('bad', [dict(pitch=1.2), dict(roll=float('nan')), dict(roll=-1.01)])
def test_an_attitude_outside_its_range_is_refused_not_clamped(bad):
    with pytest.raises(ValueError):
        dv.attitude_demand(**{'pitch': 0.0, 'roll': 0.0, **bad})


def test_manual_sets_only_the_extension_bits_the_board_confirmed():
    from io import BytesIO
    from mongla_control.fc import srot_protocol as sp
    from mongla_control.fc.srot_fc import SrotFC
    dialect = pytest.importorskip('pymavlink.dialects.v20.ardupilotmega')
    wire = BytesIO()
    hb = NS(base_mode=128, custom_mode=sp.MODE_DEPTH_HOLD, _mono=1e12)
    master = NS(messages={'HEARTBEAT': hb},
                mav=dialect.MAVLink(wire, srcSystem=sp.SOURCE_SYSID,
                                    srcComponent=sp.SOURCE_COMPID))
    fc = SrotFC(master, log=None)
    fc._warn_if_mode_discards_manual = lambda: None

    fc.manual(0.1, 0.0, 0.0, 0.0, pitch=0.25, roll=-0.5)      # nothing heard yet
    fc.note_named_value(NS(name=b'MC_EXT', value=float(sp.MC_EXT_PITCH)))
    fc.manual(0.1, 0.0, 0.0, 0.0, pitch=0.25, roll=-0.5)      # pitch confirmed, roll not
    fc.note_named_value(NS(name=b'MC_EXT', value=3.0))
    fc.manual(0.1, 0.0, 0.0, 0.0, pitch=0.25, roll=-0.5)
    fc.manual(0.1, 0.0, 0.0, 0.0)                              # a level frame

    a, b, c, d = dialect.MAVLink(None).parse_buffer(wire.getvalue())
    assert (a.enabled_extensions, a.s, a.t) == (0, 0, 0)
    assert (b.enabled_extensions, b.s, b.t) == (sp.MC_EXT_PITCH, 250, 0)
    assert (c.enabled_extensions, c.s, c.t) == (3, 250, -500)
    assert (d.enabled_extensions, d.s, d.t) == (0, 0, 0)
    assert a.x == b.x == c.x == d.x == 100


def test_an_announcement_that_stopped_arriving_confirms_nothing():
    import time
    from mongla_control.fc import srot_protocol as sp
    from mongla_control.fc.srot_fc import SrotFC
    fc = SrotFC(NS(messages={}), log=None)
    assert fc.manual_ext() == 0
    fc.note_manual_ext(3)
    assert fc.manual_ext() == 3
    fc._manual_ext = (3, time.monotonic() - sp.VELOCITY_INGEST_MAX_AGE_S - 0.1)
    assert fc.manual_ext() == 0
