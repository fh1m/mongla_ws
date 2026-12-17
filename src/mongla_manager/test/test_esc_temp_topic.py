"""/mongla/esc_temp keeps each ESC's channel, and an ESC with no reading is NaN, not 0 C."""
import math
from pathlib import Path

from mongla_manager.node_telemetry import esc_temp_row

REPO = Path(__file__).resolve().parents[3]


def test_a_missing_reading_is_nan_and_the_channels_keep_their_place():
    row = esc_temp_row((61, None, 43, 72, 64, 65, 83, None))
    assert row[0] == 61 and row[6] == 83
    assert math.isnan(row[1]) and math.isnan(row[7])


def test_nothing_is_published_until_an_esc_has_reported():
    assert esc_temp_row(()) == []
    assert esc_temp_row((None,) * 8) == []


def test_mongla_up_records_it():
    """The pool day's recorder is a regex in kutum/stack.sh; a topic outside it is never in the bag."""
    import re
    src = (REPO / 'kutum' / 'stack.sh').read_text()
    pattern = re.search(r"^BAG='([^']+)'", src, re.M).group(1)
    assert re.match(pattern, '/mongla/esc_temp')
    assert re.match(pattern, '/mongla/esc_rpm')
