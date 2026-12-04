"""Republishing an order must preserve its original latch estimate."""
import json
from types import SimpleNamespace

from std_msgs.msg import String

from mongla_manager.auv_manager_node import AUVManagerNode


def test_publish_preserves_latch_time_instead_of_reaging_a_cached_scalar(monkeypatch):
    import time
    monkeypatch.setattr(time, 'time', lambda: 10_000.0)
    order = {'colours': ('red', 'blue', 'yellow'), 'nonce': 8,
             'age_s': 2.0, 'latched_at': 9990.0}
    sent = []
    node = AUVManagerNode.__new__(AUVManagerNode)
    node.fc = SimpleNamespace(flare_order=lambda: order)
    node.flare_order_publisher = SimpleNamespace(publish=lambda m: sent.append(json.loads(m.data)))
    node._String = String
    node._flare_key = None
    node.get_logger = lambda: SimpleNamespace(info=lambda text: None)
    node._publish_flare_order()
    monkeypatch.setattr(time, 'time', lambda: 10_002.0)
    node._publish_flare_order()
    assert [m['latched_at'] for m in sent] == [9990.0, 9990.0]
    assert all(m['nonce'] == 8 for m in sent)
