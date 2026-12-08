"""The README and the site show the test counts of the last full run, exactly.

They were typed by hand in six places until 2026-11-06. Now the root
`conftest.py` writes `docs/stats.json` at the end of every full run and
`tools/ci/published_counts.py` copies it into the pages; this fails if any page
was edited by hand, or if a pattern stopped matching so a count would freeze.
"""
import importlib.util
import json
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
_spec = importlib.util.spec_from_file_location('published_counts',
                                               ROOT / 'tools' / 'ci' / 'published_counts.py')
pc = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(pc)


def test_every_page_shows_the_last_full_run():
    assert pc.apply(pc.load(), check=True) == 0


def test_every_published_count_has_exactly_one_home_on_its_page():
    s = pc.load()
    for page, pairs in pc.edits(s).items():
        text = page.read_text(encoding='utf-8')
        for pat, _ in pairs:
            assert len(re.findall(pat, text, flags=re.S)) == 1, (page.name, pat)


def test_the_stats_add_up():
    s = pc.load()
    # Every suite of testpaths, plus only the extra ones the tool itself counts.
    extra = {name for name, _ in pc.EXTRA_SUITES}
    assert set(pc.SUITE_NAMES) <= set(s['suites']) <= set(pc.SUITE_NAMES) | extra
    for k in ('passed', 'failed', 'skipped', 'xfailed'):
        assert s[k] == sum(c.get(k, 0) for c in s['suites'].values()), k
    assert s['collected'] == sum(s[k] for k in ('passed', 'failed', 'skipped',
                                                'xfailed', 'xpassed'))


def test_a_hand_edited_count_is_caught(tmp_path, monkeypatch):
    """Injection: change one published number and the check must fail."""
    s = pc.load()
    fake = tmp_path / 'README.md'
    fake.write_text(pc.README.read_text().replace(
        f'{pc.num(s["passed"])} passed, ', f'{pc.num(s["passed"] + 1)} passed, ', 1))
    monkeypatch.setattr(pc, 'README', fake)
    assert pc.apply(s, check=True) == 1


def test_a_failing_run_is_published_red():
    s = json.loads(json.dumps(pc.load()))
    s['failed'] = 2
    assert pc._badge(s).endswith('-red') and '2%20failing' in pc._badge(s)


def test_every_package_with_tests_is_a_published_suite():
    """A full run publishes only when the suites it ran are exactly SUITE_NAMES.

    `mongla_runtime` and `mongla_batighor` arrived with tests and were never
    added, so from then on no run was full by this definition, nothing was
    published, and the guard above kept comparing the pages with a frozen file.
    """
    have = {p.parent.name for p in (ROOT / 'src').glob('*/test')
            if any(p.glob('test_*.py'))}
    assert have <= set(pc.SUITE_NAMES), sorted(have - set(pc.SUITE_NAMES))


def test_check_with_code_writes_nothing(tmp_path, monkeypatch):
    """Issue #376: `--code --check` rewrote stats.json."""
    stats = tmp_path / 'stats.json'
    stats.write_text(pc.STATS.read_text(encoding='utf-8'), encoding='utf-8')
    before = stats.read_text(encoding='utf-8')
    monkeypatch.setattr(pc, 'STATS', stats)
    monkeypatch.setattr(pc, 'code_stats', lambda: {'changed': True})
    monkeypatch.setattr(pc, 'apply', lambda s, check: 0)
    pc.main(['--code', '--check'])
    assert stats.read_text(encoding='utf-8') == before
    pc.main(['--code'])
    assert '"changed"' in stats.read_text(encoding='utf-8')


def test_a_run_of_single_files_is_not_a_full_run():
    """Issue #377: one test file per suite reached the publication call."""
    whole = pc.whole_directories
    assert whole(['src/mongla_control/test', 'test'], ROOT)
    assert whole([], ROOT)
    assert not whole(['src/mongla_control/test/test_code_text.py', 'test'], ROOT)
    assert not whole(['test/test_published_test_counts_are_the_last_run.py::'
                      'test_the_stats_add_up'], ROOT)
