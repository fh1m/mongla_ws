"""/mongla/pos_hold: each new board hold report once, and once when it stops (srot #225)."""
import types

from mongla_control.fc import srot_protocol as sp
from mongla_control.fc.srot_uplink import SrotUplink


class _Uplink(SrotUplink):
    def __init__(self, named):
        self._named = named

    def _named_value(self, name, max_age_s=None):
        return self._named.get(name)


def _ph(anchor, reacq, sigma, capture_us=1_000_000):
    return types.SimpleNamespace(name=sp.HOLD_REPORT_NAME.encode(), x=anchor, y=reacq,
                                 z=sigma, time_usec=capture_us)


def test_the_manager_publishes_each_new_report_and_the_stop():
    import json
    from std_msgs.msg import String
    from mongla_manager.node_telemetry import TelemetryMixin

    class _Pub:
        def __init__(self):
            self.sent = []

        def publish(self, m):
            self.sent.append(json.loads(m.data))

    up = _Uplink({sp.HOLD_STATUS_NAME: 2 + 4 * 1})
    node = types.SimpleNamespace(fc=up, pos_hold_publisher=_Pub(), _BoardVelocityStatus=String)
    tick = TelemetryMixin._pos_hold_tick.__get__(node)
    tick(json)
    up.note_board_velocity(_ph(1, 0, 0.01))
    tick(json)
    tick(json)                                  # the same report: not again
    up.note_board_velocity(_ph(2, 1, 0.02, capture_us=1_200_000))
    tick(json)
    up._hold_report = (up._hold_report[0], up._hold_report[1], -10.0)   # stale: the hold stopped
    tick(json)
    sent = node.pos_hold_publisher.sent
    assert [m['active'] for m in sent] == [True, True, False]   # nothing to say before a hold
    assert (sent[0]['anchor'], sent[1]['anchor'], sent[1]['reacquisitions']) == (1, 2, 1)
    assert sent[0]['state'] == 'holding' and sent[0]['kind'] == 'hold_move'
