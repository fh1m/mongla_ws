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
    """mongla-up records every topic and leaves out raw images alone, so /mongla/esc_temp is in the bag."""
    import re
    import shlex
    src = (REPO / 'kutum' / 'stack.sh').read_text()
    args = shlex.split(re.search(r"^BAG_ARGS='([^']+)'", src, re.M).group(1))
    assert '--all-topics' in args and '--regex' not in args and '--topics' not in args
    excluded = [args[i + 1] for i, a in enumerate(args) if a == '--exclude-topic-types']
    assert excluded == ['sensor_msgs/msg/Image']
    assert '--exclude-regex' not in args and '--exclude-topics' not in args
