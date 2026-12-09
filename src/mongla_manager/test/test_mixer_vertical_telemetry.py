from mongla_manager.connect_report import _link
from mongla_manager.srot_connect import Snapshot


def test_link_report_includes_geometric_vertical_preview():
    snap = Snapshot()
    snap.window_s = 1.0
    snap.named = {'MIX_VERT': 0.25, 'MIX_VSGN': 4.0, 'MIX_ZSUM': 1.0, 'MIX_ZNUM': 4.0}

    report = '\n'.join(_link(snap))

    assert 'MIX_ZSUM=1' in report
    assert 'MIX_ZNUM=4' in report
