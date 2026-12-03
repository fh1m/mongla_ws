"""The ledger strip renders a ledger whose entries carry no tables (issue #375)."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools' / 'site'))

import ledger_strip  # noqa: E402


def test_entries_without_rows_render_instead_of_dividing_by_zero():
    html = ledger_strip.render([ledger_strip.Entry('prose only', 0, 'ok')])
    assert 'prose only' in html


def test_no_entries_render_too():
    assert isinstance(ledger_strip.render([]), str)
