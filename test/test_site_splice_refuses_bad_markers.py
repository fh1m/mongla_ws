"""tools/_site_splice.py reports malformed markers with status 2 and writes nothing."""
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
from _site_splice import splice  # noqa: E402


@pytest.mark.parametrize('page', [
    '<!-- f:end -->\nold\n<!-- f:begin -->\n',          # reversed (issue #358)
    '<!-- f:begin -->\nold\n',                           # end missing
    '<!-- f:begin --><!-- f:begin --><!-- f:end -->',    # two begins
])
@pytest.mark.parametrize('check', [True, False])
def test_malformed_markers_are_status_2_and_untouched(tmp_path, page, check):
    target = tmp_path / 'index.html'
    target.write_text(page)
    assert splice('f', 'new', check, target=target) == 2
    assert target.read_text() == page


def test_a_good_pair_is_spliced(tmp_path):
    target = tmp_path / 'index.html'
    target.write_text('a\n<!-- f:begin -->\nold\n  <!-- f:end -->\nb\n')
    assert splice('f', 'new', True, target=target) == 1
    assert splice('f', 'new', False, target=target) == 0
    assert 'new' in target.read_text() and 'old' not in target.read_text()
    assert splice('f', 'new', True, target=target) == 0
