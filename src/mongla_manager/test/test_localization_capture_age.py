"""A queued localization verdict cannot refresh the estimate that go_to uses."""
import time
from types import SimpleNamespace as NS

import pytest

from mongla_manager.localization_state import LocalizationBridge


def state(age, *, x=0.0):
    captured = time.time() - age
    sec = int(captured)
    return NS(header=NS(stamp=NS(sec=sec, nanosec=int((captured-sec)*1e9))),
              usable=True, reason='', x_m=x, imu_age_s=.01)


def bridge():
    warnings = []
    node = NS(create_subscription=lambda *a, **kw: None,
              get_logger=lambda: NS(warning=warnings.append))
    return LocalizationBridge(node), warnings


@pytest.mark.parametrize('age', [2.0, -.6])
def test_queued_or_future_usable_state_is_refused_at_receipt(age):
    b, warnings = bridge()
    b._on_state(state(age))
    assert b.latest() is None
    assert warnings


def test_known_capture_expires_even_when_its_delivery_is_recent():
    b, _ = bridge()
    message = state(.2)
    b._on_state(message)
    assert b.latest() is message
    now = time.monotonic()
    b._clock = lambda: now + .35
    assert b.latest() is None, 'total capture age >.5s while receipt age <.5s'


def test_a_reordered_valid_message_does_not_replace_the_newer_estimate():
    b, _ = bridge()
    current = state(.05, x=1.0)
    b._on_state(current)
    b._on_state(state(.2, x=-1.0))
    assert b.latest() is current


def test_unknown_capture_invalidates_current_state_instead_of_assuming_arrival():
    b, warnings = bridge()
    b._on_state(state(.05))
    invalid = state(.01)
    invalid.header.stamp.sec = invalid.header.stamp.nanosec = 0
    b._on_state(invalid)
    assert b.latest() is None and len(warnings) == 1
    b._on_state(invalid)
    assert len(warnings) == 1, 'one diagnostic per continuous invalid stream'
    recovered = state(.01)
    b._on_state(recovered)
    assert b.latest() is recovered


def test_actual_clock_map_small_fit_lead_uses_the_existing_clock_allowance(monkeypatch):
    from mongla_vision.flow.flow_timing import ClockMap
    mapping = ClockMap()
    for n in range(61):
        # All true one-way delays are nonnegative. The fitted lower envelope
        # can still lead the last zero-delay arrival by a fraction of a ms.
        delay = .001 if n < 60 else 0.0
        mapping.add(100 + n * .02, 1000 + n * .02 + delay)
    assert mapping.fit()
    lead = mapping.to_host(101.2) - 1001.2
    assert 0 < lead < .001
    monkeypatch.setattr(time, 'time', lambda: 1001.2)
    monkeypatch.setattr(time, 'monotonic', lambda: 100.)
    b, _ = bridge()
    b._clock = lambda: 100.
    message = state(-lead)
    b._on_state(message)
    assert b.latest() is message


def test_permitted_clock_lead_consumes_freshness_budget_instead_of_refreshing_it():
    b, _ = bridge()
    message = state(-.4)
    b._on_state(message)
    assert b.latest() is message
    now = time.monotonic()
    b._clock = lambda: now + .15
    assert b.latest() is None, '0.4s timestamp uncertainty +0.15s delivery age is stale'
