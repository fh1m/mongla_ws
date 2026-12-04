"""A flare order is one board observation, not three independently fresh scalars."""
import math
from types import SimpleNamespace

import pytest

from mongla_control.fc.srot_fc import SrotFC
from mongla_control.fc._srot_base import mavutil


@pytest.fixture
def clock(monkeypatch):
    import time
    value = SimpleNamespace(mono=100.0, wall=10_000.0)
    monkeypatch.setattr(time, 'monotonic', lambda: value.mono)
    monkeypatch.setattr(time, 'time', lambda: value.wall)
    return value


def _fc():
    return SrotFC(SimpleNamespace(messages={}))


def _note(fc, clock, name, value, board_ms=50_000, source=(1, 1)):
    encoder = mavutil.mavlink.MAVLink(None, srcSystem=source[0], srcComponent=source[1])
    wire = encoder.named_value_float_encode(board_ms, name.encode(), value).pack(encoder)
    msg = mavutil.mavlink.MAVLink(None).parse_buffer(wire)[0]
    msg._mono = clock.mono
    fc.note_named_value(msg)
    return msg


def _order(fc, clock, board_ms=50_000, digits=123.0, nonce=9.0, age=4.5):
    for name, value in (('FLARE_ORD', digits), ('FLARE_NON', nonce), ('FLARE_AGE', age)):
        last = _note(fc, clock, name, value, board_ms)
    return last


def test_cached_age_advances_and_latch_time_does_not(clock):
    fc = _fc()
    _order(fc, clock)
    first = fc.flare_order()
    clock.mono += 2.0
    clock.wall += 2.0
    second = fc.flare_order()
    assert second['age_s'] == pytest.approx(6.5)
    assert first['latched_at'] == second['latched_at'] == 9995.5


def test_partial_new_triplet_cannot_mix_two_orders(clock):
    fc = _fc()
    _order(fc, clock)
    assert fc.flare_order()['nonce'] == 9
    _note(fc, clock, 'FLARE_ORD', 321.0, 50_500)
    assert fc.flare_order() is None
    _note(fc, clock, 'FLARE_NON', 10.0, 50_500)
    assert fc.flare_order() is None
    _note(fc, clock, 'FLARE_AGE', 0.0, 50_500)
    assert fc.flare_order()['colours'] == ('yellow', 'blue', 'red')
    assert fc.flare_order()['nonce'] == 10


def test_sampled_cache_cannot_renew_the_reader_receipt(clock):
    fc = _fc()
    last = _order(fc, clock)
    fc.master.messages['NAMED_VALUE_FLOAT'] = last
    clock.mono += 3.01
    clock.wall += 3.01
    assert fc.flare_order() is None


@pytest.mark.parametrize(('field', 'value'), [
    ('FLARE_ORD', math.nan), ('FLARE_ORD', math.inf), ('FLARE_ORD', -math.inf),
    ('FLARE_ORD', 123.25),
    ('FLARE_NON', math.nan), ('FLARE_NON', math.inf),
    ('FLARE_NON', 1.25), ('FLARE_NON', -1.0), ('FLARE_NON', 65536.0),
    ('FLARE_AGE', math.nan), ('FLARE_AGE', math.inf), ('FLARE_AGE', -0.1),
])
def test_invalid_wire_fields_are_absence_not_an_order(clock, field, value):
    fc = _fc()
    fields = {'digits': 123.0, 'nonce': 9.0, 'age': 4.5}
    fields[{'FLARE_ORD': 'digits', 'FLARE_NON': 'nonce', 'FLARE_AGE': 'age'}[field]] = value
    _order(fc, clock, **fields)
    assert fc.flare_order() is None


def test_foreign_named_values_cannot_complete_an_order(clock):
    fc = _fc()
    _note(fc, clock, 'FLARE_ORD', 123.0)
    _note(fc, clock, 'FLARE_NON', 9.0)
    _note(fc, clock, 'FLARE_AGE', 0.0, source=(255, 190))
    assert fc.flare_order() is None


def test_repeated_cohort_cannot_make_the_same_latch_newer(clock):
    fc = _fc()
    _order(fc, clock)
    first = fc.flare_order()['latched_at']
    clock.mono += 0.5
    clock.wall += 0.7  # clock step / differing delivery delay is not a new order
    _order(fc, clock, board_ms=50_500, age=5.0)
    assert fc.flare_order()['latched_at'] == first


def test_reordered_cohort_is_refused_but_uint32_wrap_is_newer(clock):
    fc = _fc()
    _order(fc, clock, board_ms=0xfffffff0)
    assert fc.flare_order() is not None
    _order(fc, clock, board_ms=0x10, age=4.532)
    assert fc.flare_order() is not None
    _order(fc, clock, board_ms=0xfffffff0, digits=321.0)
    assert fc.flare_order()['colours'] == ('red', 'blue', 'yellow')
    assert fc.flare_order()['age_s'] == pytest.approx(4.532)


def test_board_restart_clears_the_previous_order(clock):
    fc = _fc()
    fc.master.messages['ATTITUDE'] = SimpleNamespace(time_boot_ms=50_000)
    assert not fc.check_for_reboot()
    _order(fc, clock)
    assert fc.flare_order() is not None
    fc.master.messages['ATTITUDE'] = SimpleNamespace(time_boot_ms=100)
    assert fc.check_for_reboot()
    assert fc.flare_order() is None


def test_conflicting_field_poisons_a_cohort_before_any_consumer_reads(clock):
    fc = _fc()
    _order(fc, clock)
    _note(fc, clock, 'FLARE_ORD', 321.0)
    assert fc.flare_order() is None
    _note(fc, clock, 'FLARE_ORD', 123.0)
    assert fc.flare_order() is None  # replacing the conflict cannot erase ambiguity
    _order(fc, clock, board_ms=50_500)
    assert fc.flare_order() is not None


def test_same_cohort_replay_does_not_renew_any_receipt(clock):
    fc = _fc()
    _order(fc, clock)
    clock.mono += 4.0
    clock.wall += 4.0
    _order(fc, clock)
    assert fc.flare_order() is None


def test_partial_new_tick_cannot_be_replaced_by_older_complete_tick(clock):
    fc = _fc()
    _note(fc, clock, 'FLARE_ORD', 321.0, 50_500)
    _order(fc, clock, board_ms=50_000)
    assert fc.flare_order() is None
    _note(fc, clock, 'FLARE_NON', 10.0, 50_500)
    _note(fc, clock, 'FLARE_AGE', 0.0, 50_500)
    assert fc.flare_order()['colours'] == ('yellow', 'blue', 'red')


def test_cache_drain_cannot_replace_a_new_reader_value_with_its_old_sample(clock):
    fc = _fc()
    old = _note(fc, clock, 'LEAK', 0.0)
    fc.master.messages['NAMED_VALUE_FLOAT'] = old
    fc._drain_named()
    assert fc._last_nvf is old
    clock.mono += 0.5
    clock.wall += 0.5
    cache = fc._cache

    def reader_arrives_after_the_cache_sample(kind):
        sampled = cache(kind)
        # The reader receives a wet-leak value after the consumer samples the
        # old object, but before the consumer compares its identity cursor.
        new = _note(fc, clock, 'LEAK', 1.0, board_ms=50_500)
        fc.master.messages['NAMED_VALUE_FLOAT'] = new
        return sampled

    fc._cache = reader_arrives_after_the_cache_sample
    assert fc._named_value('LEAK') == 1.0
    assert fc._named_cache['LEAK'][0] == 1.0
    assert fc._last_nvf is old  # the cache drain alone owns this cursor
