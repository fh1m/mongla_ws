"""The underwater library's address is outside the repository, and a missing library is loud.

Four study tools and a test had it written into them. A rename changed the
project's name inside those paths, the folder they then named had never existed,
and the test skipped, which reads as a pass. So: no address in the code, and a
tool that cannot find the library stops and says how to point at it.
"""
import pathlib
import re
import sys

import pytest

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'tools'))
import library_root as L  # noqa: E402


@pytest.fixture
def nowhere(monkeypatch, tmp_path):
    monkeypatch.delenv(L.ENV_VAR, raising=False)
    monkeypatch.setattr(L, '_homes', lambda: iter([tmp_path]))
    return tmp_path


def _library(at):
    (at / '2025').mkdir(parents=True)
    (at / 'index.jsonl').write_text('')
    return at


def test_the_environment_wins_over_the_file(nowhere, monkeypatch):
    a, b = _library(nowhere / 'a'), _library(nowhere / 'b')
    (nowhere / '.arati').mkdir()
    (nowhere / '.arati' / 'library_root').write_text(f'{a}\n')
    assert L.library_root() == str(a)
    monkeypatch.setenv(L.ENV_VAR, str(b))
    assert L.library('2025') == str(b / '2025')


def test_a_missing_library_stops_the_tool_and_names_the_way_out(nowhere):
    with pytest.raises(SystemExit, match=L.ENV_VAR):
        L.library('2025', 'datasets')
    assert L.library('2025', required=False) == ''


def test_a_folder_without_an_index_is_not_the_library(nowhere, monkeypatch):
    """An unmounted mount point is an empty folder, and it exists."""
    (nowhere / 'mount').mkdir()
    monkeypatch.setenv(L.ENV_VAR, str(nowhere / 'mount'))
    with pytest.raises(SystemExit):
        L.library_root()


def test_no_tool_writes_the_address_down():
    bad = re.compile(r"""['"][^'"\n]*/(?:raw_videos|raw_images|detector-runs|Music/detect)""")
    for p in [*(ROOT / 'tools' / 'studies').glob('*.py'), *(ROOT / 'src/arati_vision/test').glob('*.py')]:
        for i, line in enumerate(p.read_text().splitlines(), 1):
            assert not (bad.search(line) and '/home/' in line), f'{p.name}:{i}: {line.strip()}'
