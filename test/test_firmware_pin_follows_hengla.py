"""tools/ci/firmware_pin.py moves one commit and nothing else, and refuses what it cannot read."""
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'tools/ci'))
import firmware_pin  # noqa: E402

NEW = 'ab' * 20


def test_the_real_pin_reads_and_moves_without_touching_its_notes():
    text = firmware_pin.PIN.read_text(encoding='utf-8')
    url, commit = firmware_pin.read(text)
    out = firmware_pin.moved(text, NEW)
    assert firmware_pin.read(out) == (url, NEW)
    assert out.replace(NEW, commit) == text


@pytest.mark.parametrize('text', ['', '# only notes\n',
                                  'https://github.com/someone/else.git ' + 'a' * 40 + '\n',
                                  'https://github.com/Compasless/srot-control-board.git main\n'])
def test_a_pin_that_is_not_one_hengla_commit_is_refused(text):
    with pytest.raises(SystemExit):
        firmware_pin.read(text)


def test_documents_do_not_count_as_firmware():
    changed = ['docs/AUDIT.md', 'README.md', 'src/control/mixer.cpp', 'test/host/x.py', 'platformio.ini', '']
    assert firmware_pin.firmware_files(changed) == ['src/control/mixer.cpp', 'platformio.ini']


@pytest.mark.parametrize('commit', ['main', NEW[:8], NEW + '\nrm', ''])
def test_only_a_whole_commit_is_written(commit):
    with pytest.raises(SystemExit):
        firmware_pin.moved(firmware_pin.PIN.read_text(encoding='utf-8'), commit)
