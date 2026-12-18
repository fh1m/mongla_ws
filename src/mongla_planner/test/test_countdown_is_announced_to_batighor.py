"""The tether window reaches Batighor's Vitals on /mongla/mission/countdown,
one message a second and a last one at zero; with no ROS client it is a no-op,
because a display never stops a mission."""
import json
import types

from mongla_planner.dsl_report import ReportMixin


class _Pub:
    def __init__(self):
        self.sent = []

    def publish(self, msg):
        self.sent.append(json.loads(msg.data))


def test_each_second_and_zero_are_published(monkeypatch):
    pub = _Pub()
    topics = []

    def create_publisher(_type, topic, _qos):
        topics.append(topic)
        return pub

    m = ReportMixin.__new__(ReportMixin)
    m.client = types.SimpleNamespace(node=types.SimpleNamespace(create_publisher=create_publisher))
    announce = m._countdown_announcer()
    for r in (3, 2, 1, 0):
        announce(3, r)
    assert topics == ['/mongla/mission/countdown']
    assert [x['remaining'] for x in pub.sent] == [3, 2, 1, 0]
    assert {x['total'] for x in pub.sent} == {3}


def test_no_client_is_a_silent_no_op():
    m = ReportMixin.__new__(ReportMixin)
    m.client = None
    assert m._countdown_announcer()(15, 15) is None
