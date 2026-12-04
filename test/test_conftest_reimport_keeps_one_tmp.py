"""A second import of the root conftest reuses the session's TMPDIR (#479).

`test_a_failed_ros_fixture_does_not_cascade.py` executes conftest.py again under
another module name. Each import used to make its own session directory and
point TMPDIR at it, while pytest's registered cleanup removed only the first,
so every launch file written afterwards stayed behind.
"""
import importlib.util
import os
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def _import_again(name):
    spec = importlib.util.spec_from_file_location(name, ROOT / 'conftest.py')
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def test_a_second_import_reuses_the_session_directory():
    before = os.environ['TMPDIR']
    again = _import_again('conftest_reimport_probe')
    assert again.SESSION_TMP == before
    assert os.environ['TMPDIR'] == before
    assert Path(before).is_dir()
