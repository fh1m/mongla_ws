"""The site's video is one copy, pinned, so a re-edit cannot quietly grow every clone.

Git keeps every committed version of a file for ever: a 20 MB video committed
five times is 100 MB in every clone, and only a history rewrite takes it back.
So docs/assets/video holds exactly the files listed here, each pinned by its
hash. A new edit of the video goes to a GitHub release (as the submitted
original did, release sauvc-2027-prequal), not into the tree. Replacing the web
copy is still possible, deliberately: change the file and its hash here in the
same commit, knowing what it costs.
"""

import hashlib
import pathlib
import sys

ROOT = pathlib.Path(__file__).resolve().parents[1]
VIDEO = ROOT / 'docs/assets/video'

PINNED = {
    # The H.264 web edition the site plays (1080p30, index first): the submitted film with
    # its on-screen name and addresses redrawn as Arati. The script is kept with the footage,
    # outside the tree.
    'sauvc-2027-prequal.mp4': 'bbda64873bb10cce',
    'sauvc-2027-prequal-poster.jpg': 'ced588507daada58',
    # The README's autoplaying preview: launch, the clockwise turn, the kill.
    'sauvc-2027-prequal-preview.webp': '42985e4f5d884b88',
}
BUDGET_MB = 30


def _sha(path: pathlib.Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()[:16]


def test_the_video_folder_holds_only_the_pinned_files():
    assert sorted(p.name for p in VIDEO.iterdir()) == sorted(PINNED), \
        'a new file in docs/assets/video: put new video edits on a release'


def test_each_file_is_the_pinned_copy():
    for name, want in PINNED.items():
        assert _sha(VIDEO / name) == want, \
            f'{name} changed: every version stays in git history; update its pin knowingly'


def test_the_folder_stays_inside_its_budget():
    total = sum(p.stat().st_size for p in VIDEO.iterdir()) / 1e6
    assert total <= BUDGET_MB, f'{total:.1f} MB of video in the tree'


def test_a_changed_file_fails(tmp_path, monkeypatch):
    """Injection: a different byte is a different copy."""
    for name in PINNED:
        (tmp_path / name).write_bytes(b'x')
    monkeypatch.setattr(sys.modules[__name__], 'VIDEO', tmp_path)
    try:
        test_each_file_is_the_pinned_copy()
    except AssertionError:
        return
    raise AssertionError('the pin did not notice a changed file')
