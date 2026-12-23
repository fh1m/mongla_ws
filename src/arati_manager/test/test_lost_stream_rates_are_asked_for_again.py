"""A stream that falls back to the board's default rate is asked for again.

The request is one unacknowledged frame and the board has one table of rates for
every client, and until 2026-12-23 the rates were checked once, at startup.
"""
from types import SimpleNamespace

import pytest

from arati_manager.node_support import RATE_WATCH, SROT_MESSAGE_RATES
from arati_manager.node_telemetry import TelemetryMixin

GOOD = {name: float(SROT_MESSAGE_RATES[mid]) for mid, name in RATE_WATCH.items()}
ATTITUDE = next(mid for mid, name in RATE_WATCH.items() if name == 'ATTITUDE')


def _node(active=False):
    asked = []
    return SimpleNamespace(
        fc=SimpleNamespace(set_message_rate=lambda mid, hz: asked.append((mid, hz))),
        command_active=active, asked=asked,
        get_logger=lambda: SimpleNamespace(warning=lambda _t: None))


def _seconds(node, rates, n):
    for _ in range(n):
        TelemetryMixin._keep_stream_rates(node, rates)
    return node.asked


def test_the_board_default_is_asked_away_after_three_seconds():
    node, slow = _node(), {**GOOD, 'ATTITUDE': 10.0}
    assert _seconds(node, slow, 2) == []
    assert _seconds(node, slow, 1) == [(ATTITUDE, SROT_MESSAGE_RATES[ATTITUDE])]
    assert len(_seconds(node, slow, 9)) == 1, 'a link too full for the rate is not flooded'
    assert len(_seconds(node, slow, 1)) == 2


@pytest.mark.parametrize('rates', [GOOD, {**GOOD, 'ATTITUDE': 44.0}, {}])
def test_a_healthy_stream_and_a_dead_link_ask_for_nothing(rates):
    assert _seconds(_node(), rates, 30) == []


def test_a_running_verb_keeps_the_ack_slot():
    assert _seconds(_node(active=True), {**GOOD, 'ATTITUDE': 10.0}, 30) == []


def test_one_good_second_starts_the_count_again():
    node, slow = _node(), {**GOOD, 'SCALED_IMU2': 10.0}
    _seconds(node, slow, 2)
    _seconds(node, GOOD, 1)
    assert _seconds(node, slow, 2) == []
