"""The documentation contract: what must be true of the docs, not of the prose.

Why this exists. Three defects this repo actually shipped, none of which any
test could see:

  1. `.claude/context` accumulated SEVEN dead links (`esp32c3_bno085.md`,
     `anchor-system.md`, five pointing outside the repo). A reader following one
     learns nothing; an agent following one wastes a turn.
  2. Every package went un-documented -- seven directories of Python and no page
     saying what any of them was for.
  3. The entry points described a vehicle we stopped flying. `CLAUDE.md` still
     stated a firmware safety floor of 2 when the code had required 10 since the
     revision that INVERTED YAW, and the published site had a Pixhawk badge and
     zero occurrences of the board we actually fly.

These are read as TEXT, never imported: the docs are the artefact under test.
"""
import os
import pathlib
import re
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]          # .../arati_ws
CTX = ROOT / '.claude' / 'context'
DOCS = ROOT / 'docs'

PACKAGES = sorted(p.name for p in (ROOT / 'src').iterdir()
                  if p.is_dir() and (p / 'package.xml').exists())


def _markdown():
    """Every doc a reader or an agent is pointed at."""
    out = [ROOT / 'README.md', ROOT / 'CLAUDE.md']
    out += sorted(CTX.glob('**/*.md'))
    out += sorted(DOCS.glob('*.md'))
    return [p for p in out if p.is_file()]


# ── 1. every package is documented, from both directions ────────────────────

def test_every_package_has_a_page_and_a_stub():
    assert PACKAGES, 'no packages found -- the sweep would pass vacuously'
    missing = []
    for pkg in PACKAGES:
        if not (CTX / 'packages' / pkg / 'README.md').is_file():
            missing.append(f'.claude/context/packages/{pkg}/README.md')
        if not (ROOT / 'src' / pkg / 'README.md').is_file():
            missing.append(f'src/{pkg}/README.md')
    assert not missing, 'undocumented packages:\n  ' + '\n  '.join(missing)


def test_the_package_index_lists_every_package():
    index = (CTX / 'packages' / 'README.md').read_text()
    absent = [p for p in PACKAGES if p not in index]
    assert not absent, f'packages/README.md does not mention: {absent}'


# ── 2. every relative link resolves ─────────────────────────────────────────

_LINK = re.compile(r'\]\(([^)]+)\)')


def _targets(doc):
    for raw in _LINK.findall(doc.read_text()):
        href = raw.split()[0].strip()                 # drop a title after the url
        if href.startswith(('http://', 'https://', 'mailto:', '#')):
            continue
        yield href.split('#', 1)[0]


def test_every_relative_markdown_link_resolves():
    bad = []
    for doc in _markdown():
        for href in _targets(doc):
            if not href:
                continue
            target = (doc.parent / href).resolve()
            if ROOT not in target.parents and target != ROOT:
                continue          # a sibling repository; not ours to verify
            if target.exists():
                continue
            # a published page links its sibling by the name Jekyll will serve
            if target.suffix == '.html' and target.with_suffix('.md').exists():
                continue
            bad.append(f'{doc.relative_to(ROOT)} -> {href}')
    assert not bad, 'dead links:\n  ' + '\n  '.join(bad)


# ── 3. the entry points describe the vehicle we fly ─────────────────────────
#
# The token sweep across EVERY file lives in test/test_the_retired_stack_stays_retired.py.
# What is left here is the one positive claim: a reader is told where the old stack went,
# and no page pretends to document it from main.

def test_the_retired_stack_is_pointed_at_not_documented():
    """CLAUDE.md names the tag; no legacy page survives on main to drift."""
    assert 'last-with-pixhawk-and-sim' in (ROOT / 'CLAUDE.md').read_text(), (
        'CLAUDE.md no longer says where the earlier stack lives')
    legacy = sorted(str(p.relative_to(ROOT)) for p in CTX.rglob('legacy-*.md'))
    assert not legacy, f'a legacy page is back on main: {legacy}'


ENTRY_POINTS = ('README.md', 'CLAUDE.md', 'docs/index.html', 'docs/_config.yml')


# ── 3b. the book indexes every shelf, by each document's own title ──────────

def _book_entries():
    """{target path -> title} for every numbered entry in .claude/context/README.md."""
    out = {}
    for title, href in re.findall(r'^\d+\. \[(.+)\]\(([^)]+)\)\s*$',
                                  (CTX / 'README.md').read_text(), re.M):
        out[(CTX / href).resolve()] = title
    return out


def _first_heading(path):
    for line in path.read_text(encoding='utf-8').splitlines():
        if line.startswith('# '):
            return line[2:].strip()
    return None


def test_every_shelved_document_is_reachable_from_the_book():
    """A doc no reader can reach is how documents get buried: nobody reads it,
    nobody updates it, and it goes on asserting what used to be true. Reachable
    means linked from the book, or from a document the book reaches -- the
    upstream asks are indexed by `upstream/README.md`, not one by one."""
    book = _book_entries()
    assert len(book) > 40, f'parsed only {len(book)} entries -- the parser broke'
    seen, todo = set(), [CTX / 'README.md', *book]
    while todo:
        doc = Path(todo.pop()).resolve()
        if doc.is_dir():                    # a link to a folder indexes what is in it
            todo += [p for p in doc.rglob('*.md') if p.resolve() not in seen]
            continue
        if doc in seen or doc.suffix != '.md' or not doc.is_file():
            continue
        seen.add(doc)
        todo += [(doc.parent / h).resolve() for h in _targets(doc) if h]
    buried = [str(p.relative_to(ROOT)) for p in sorted(CTX.rglob('*.md'))
              if p.resolve() not in seen]
    assert not buried, ('no link from .claude/context/README.md reaches these -- add '
                        'them to the book, link them from a page that is, or delete '
                        'them:\n  ' + '\n  '.join(buried))


def test_every_book_title_is_its_documents_own_heading():
    """The book cannot describe a document as something it is not."""
    bad = [f'{p.relative_to(ROOT)}: book says {t!r}, the page says {_first_heading(p)!r}'
           for p, t in _book_entries().items()
           if p.is_file() and _first_heading(p) != t]
    assert not bad, 'book titles drifted:\n  ' + '\n  '.join(bad)


# ── 4. the two flagship documents ───────────────────────────────────────────

def test_the_shift_and_the_capability_map_are_published():
    for name in ('the-shift.md', 'capability-map.md'):
        assert (DOCS / name).is_file(), f'docs/{name} is missing'
        assert (CTX / name).is_file(), f'.claude/context/{name} pointer is missing'


def test_the_shift_credits_the_firmware_lead_and_names_all_four_repositories():
    text = (DOCS / 'the-shift.md').read_text()
    assert 'Rakibul Islam' in text, 'the firmware development team lead is not credited'
    for repo in ('srot-control-board', 'srot-ground-station', 'srot-esc-flasher', 'arati_ws'):
        assert repo in text, f'{repo} is not named'
    for codename in ('Hengla', 'Bondor', 'Arati'):
        assert codename in text, f'{codename} is not named'


_STATES = ('WATER', 'RIG', 'BENCH', 'BUILT', 'BLOCKED')


def _state_cells(text: str) -> list:
    """(capability, State cell) for every row of every table with a State column."""
    out, header = [], None
    for line in text.splitlines():
        if not line.startswith('|'):
            header = None
            continue
        cells = [c.strip() for c in line.strip().strip('|').split('|')]
        if header is None:
            header = cells
        elif not set(line) <= set('|-: ') and 'State' in header:
            out.append((cells[0], cells[header.index('State')]))
    return out


def test_a_row_with_an_empty_state_fails_even_with_the_legend_present():
    """Issue #374: the five words anywhere on the page passed for every row."""
    page = ('| state | meaning |\n|---|---|\n' + ''.join(
        f'| **{s}** | x |\n' for s in _STATES) +
        '\n| Capability | How | Evidence | State |\n|---|---|---|---|\n'
        '| Thing | a | b |  |\n')
    assert [r for r in _state_cells(page) if r[1] not in _STATES] == [('Thing', '')]


def test_the_capability_map_states_a_verification_state_on_every_row():
    """A capability map that quietly drops the honest states is marketing."""
    text = (DOCS / 'capability-map.md').read_text()
    rows = _state_cells(text)
    assert len(rows) >= 40, 'the capability tables were not found'
    bad = [r for r in rows if r[1] not in _STATES]
    assert not bad, f'rows without a verification state: {bad}'
    # First water was 2026-12-14, by hand; on 2026-12-15 Arati's own missions ran
    # untethered on depth and heading. Until vision, localization or position
    # control runs there, the map has to say so beside the WATER rows.
    flat = ' '.join(text.split())
    assert 'No vision, localization or position control has run in water' in flat, (
        'the map no longer says what has not run in water -- if that changed, '
        'the rows should say WATER and this test should be updated deliberately')


# ── 5. the rename holds, and the record stays straight ──────────────────────

# The project was renamed from the vehicle's name to its own in September 2026,
# when the author left the university that owned those vehicles. The word may
# appear in history -- a defect record, a competition result -- but never as a
# live identifier, and never as a claim of current affiliation.
RETIRED_NAME = 'duburi'

# Filenames that live on the FIRMWARE team's repositories. We reference them; we
# cannot rename them -- that would take a pull request on someone else's repo.
FOREIGN = ('TASKS_FROM_DUBURI_WS', 'DUBURI_WS_INTEGRATION', 'INTEGRATION_DUBURI_WS',
           'DUBURI_WS_PR', 'bracuduburi')

CODE_ROOTS = ('src', 'tools')


# Only source-shaped files, and never the recorded datasets (gigabytes of frames).
SOURCE_SUFFIXES = {'.py', '.sh', '.md', '.yaml', '.yml', '.xml', '.cfg', '.json',
                   '.html', '.css', '.js', '.jsx', '.sdf', '.urdf', '.rviz',
                   '.action', '.msg', '.in', '.dsv', '.rules', '.pkla', '.txt'}
SKIP_DIRS = {'__pycache__', '.pytest_cache', 'node_modules', 'datasets',
             'build', 'install', 'log', 'models', 'meshes'}


def _source_files():
    for root in CODE_ROOTS:
        base = ROOT / root
        if not base.is_dir():
            continue
        for f in base.rglob('*'):
            if not f.is_file() or f.suffix.lower() not in SOURCE_SUFFIXES:
                continue
            if any(part in SKIP_DIRS for part in f.parts):
                continue
            yield f


def test_no_live_code_carries_the_retired_project_name():
    bad = []
    for f in _source_files():
            try:
                text = f.read_text()
            except (UnicodeDecodeError, OSError):
                continue
            if f.name == pathlib.Path(__file__).name:
                continue                      # this file names the retired word to ban it
            for i, line in enumerate(text.splitlines(), 1):
                probe = line
                for foreign in FOREIGN:
                    probe = probe.replace(foreign, '')
                if RETIRED_NAME in probe.lower():
                    bad.append(f'{f.relative_to(ROOT)}:{i}: {line.strip()[:80]}')
    assert not bad, (
        'the retired project name is live in code again:\n  ' + '\n  '.join(bad[:20]))


def test_no_path_carries_the_retired_project_name():
    bad = [str(f.relative_to(ROOT)) for f in _source_files()
           if RETIRED_NAME in f.name.lower()]
    assert not bad, 'paths still named for the retired project:\n  ' + '\n  '.join(bad[:20])


def test_authorship_is_stated_once_and_consistently():
    authors = ROOT / 'AUTHORS.md'
    assert authors.is_file(), 'AUTHORS.md is missing'
    text = authors.read_text()
    assert 'Muhammad Fahim Faisal' in text, 'the author is not named'
    assert 'Rakibul Islam' in text, 'the firmware co-author is not credited'

    import re
    names = set()
    for pkg in (ROOT / 'src').glob('*/package.xml'):
        names |= set(re.findall(r'<maintainer[^>]*>([^<]+)</maintainer>', pkg.read_text()))
    assert names == {'Muhammad Fahim Faisal'}, f'package maintainers disagree: {sorted(names)}'


def test_nothing_claims_a_current_institutional_affiliation():
    """Past tense is allowed and wanted -- the competition record is real. A
    PRESENT-tense claim of belonging is what must not exist."""
    claims = ('BRACU', 'BRAC University Arati', "BRAC University's")
    bad = []
    for name in ENTRY_POINTS + ('AUTHORS.md',):
        text = (ROOT / name).read_text()
        for c in claims:
            if c in text:
                bad.append(f'{name}: {c}')
    assert not bad, 'a current affiliation is claimed: ' + ', '.join(bad)


# ── the byte figure on the site is the frame the code sends ─────────────────
def test_site_wire_frame_is_the_frame_the_code_sends():
    """docs/machine.html draws `move_forward` as its 44 real bytes. Those bytes are
    generated by tools/site/wire_frame.py from `srot_moves._build_params` and the
    protocol constants. If the verb table or a wire constant changes and nobody
    re-runs the tool, the site shows a frame the vehicle no longer sends -- a
    plausible number standing in for the real one. `--check` re-derives the
    figure and compares it with the page."""
    import subprocess
    import sys
    pytest.importorskip('pymavlink')
    r = subprocess.run([sys.executable, str(ROOT / 'tools' / 'site' / 'wire_frame.py'), '--check'],
                       capture_output=True, text=True, cwd=ROOT)
    assert r.returncode == 0, r.stdout + r.stderr


def test_site_ledger_strip_is_counted_from_the_ledger():
    """The retractions section states how many ledger entries took a result
    back, and draws every entry. Both are counted from measured-bars.md by
    tools/site/ledger_strip.py. The hand-written sentence it replaced said "more
    than half" when the file supported about a fifth -- so the count is now
    generated, and this fails the moment the page and the file disagree."""
    import subprocess
    import sys
    r = subprocess.run([sys.executable, str(ROOT / 'tools' / 'site' / 'ledger_strip.py'), '--check'],
                       capture_output=True, text=True, cwd=ROOT)
    assert r.returncode == 0, r.stdout + r.stderr


def test_the_readme_ledger_counts_are_the_ledgers():
    """The README states the same counts in prose. It said 50 entries / 8 taken
    back for six weeks after the file passed 100 / 18 -- a second copy nobody
    regenerated. Counted by the reader the site and the banner use."""
    import sys
    sys.path.insert(0, str(ROOT / 'tools'))  # shared libraries
    sys.path.insert(0, str(ROOT / 'tools' / 'site'))
    import ledger_strip
    e = ledger_strip.read_ledger(ledger_strip.LEDGER.read_text(encoding='utf-8'))
    n, rows = len(e), sum(x.rows for x in e)
    back, no = sum(x.kind == 'back' for x in e), sum(x.kind == 'no' for x in e)
    text = ' '.join((ROOT / 'README.md').read_text(encoding='utf-8').split())
    for want in (f'**{n} entries, {rows:,} rows of numbers**',
                 f'**{back} of those {n} entries say in their own title',
                 f'{n} measurement entries, of which {back} say',
                 f'{no} more measured an idea'):
        assert want in text, (f'README.md does not say {want!r} -- run '
                              'tools/site/ledger_strip.py, which writes these counts')
    assert text.count('more measured an idea') == 2, (
        'the README states the ledger counts in two places and ledger_strip.py '
        'rewrites both; a third copy would go stale unseen')


def test_every_css_token_the_site_uses_is_defined():
    """A `var(--x)` naming a token that does not exist is not an error in CSS:
    the declaration is silently dropped. That is how the two Markdown pages lost
    their monospace tables and their code background -- a palette rename left
    `--red`, `--mono` and `--hull` behind in the layout, and nothing noticed.
    Tokens set inline by a generated figure (`style="--w:.."`) count as defined."""
    token = re.compile(r'(--[a-z0-9-]+)\s*:')
    files = [DOCS / 'assets' / 'site.css', DOCS / 'assets' / 'site.js', *DOCS.glob('*.html'),
             *DOCS.glob('_layouts/*.html'), *DOCS.glob('_includes/*.html')]
    defined = set()
    for f in files:
        defined |= set(token.findall(f.read_text(encoding='utf-8')))
    missing = {}
    for f in files:
        used = set(re.findall(r'var\((--[a-z0-9-]+)', f.read_text(encoding='utf-8')))
        if used - defined:
            missing[f.name] = sorted(used - defined)
    assert not missing, f'undefined CSS tokens: {missing}'


def test_site_colour_chart_matches_the_measurement():
    """The colour-loss chart is measured off the real 2025 archive by
    tools/studies/colour_loss.py, which caches the result in docs/imgs/real/colour.json
    so this check works on a machine without the 20 GB archive. If the cache and
    the page disagree, the page is showing a number nobody measured."""
    import subprocess
    import sys
    r = subprocess.run([sys.executable, str(ROOT / 'tools' / 'studies' / 'colour_loss.py'), '--check'],
                       capture_output=True, text=True, cwd=ROOT,
                       env={k: v for k, v in os.environ.items() if k != 'ARATI_ARCHIVE'})
    assert r.returncode == 0, r.stdout + r.stderr


def test_generated_command_reference_matches_the_code():
    """.claude/context/reference/commands.md is generated by tools/ci/gen_reference.py
    from commands.py, srot_fc.py, srot_protocol.py, the setup.py entry points,
    the launch files and every declare_parameter call. A hand-written reference
    table drifts the day someone edits the code beside it; this one cannot,
    because this test regenerates it and compares."""
    import subprocess
    import sys
    r = subprocess.run([sys.executable, str(ROOT / 'tools' / 'ci' / 'gen_reference.py'), '--check'],
                       capture_output=True, text=True, cwd=ROOT)
    assert r.returncode == 0, r.stdout + r.stderr


# The published test counts are guarded by
# test/test_published_test_counts_are_the_last_run.py: one docs/stats.json,
# written by every full run, copied into the README and the site.



def test_competition_placements_match_the_official_sheets():
    """Placements were typed by hand in eight places, and the author's own log
    disagreed with the repo about 2025 (it said 9th; RoboNation's published
    sheet says 8th of 58 -- the "9th" was the 2026 Semi-Final 1 rank). The
    record now lives once, in docs/data/robosub.json, read out of those sheets
    by tools/site/robosub_record.py. This checks two things:
      * the site figure is what the tool renders from that record;
      * every "RoboSub <year> (<n>th ..." in the prose agrees with it, and no
        copy drops back to the bare, un-sourced "(8th place)" form."""
    import json
    import subprocess
    import sys
    r = subprocess.run([sys.executable, str(ROOT / 'tools' / 'site' / 'robosub_record.py'), '--check'],
                       capture_output=True, text=True, cwd=ROOT)
    assert r.returncode == 0, r.stdout + r.stderr

    record = json.loads((DOCS / 'data' / 'robosub.json').read_text())['years']
    prose = [ROOT / 'README.md', ROOT / 'AUTHORS.md', *DOCS.glob('*.html'), *DOCS.glob('*.md')]
    seen = 0
    for path in prose:
        text = path.read_text(encoding='utf-8')
        assert not re.search(r'RoboSub 202[5-9] \(\d+(st|nd|rd|th) place\)', text), \
            f'{path.name}: un-sourced placement — say "Nth of M", from the record'
        for year, rank, teams in re.findall(r'RoboSub (\d{4}) \((\d+)(?:st|nd|rd|th) of (\d+)', text):
            rec = record.get(year)
            assert rec, f'{path.name}: RoboSub {year} is not in the record'
            assert (int(rank), int(teams)) == (rec['overall']['rank'], rec['teams']), \
                f'{path.name}: RoboSub {year} {rank} of {teams} disagrees with the sheets'
            seen += 1
    assert seen, 'no placement found in the prose — did the pattern stop matching?'


def test_front_page_long_read_cards_match_their_documents():
    """The front page previews the-shift.md and capability-map.md with a figure
    taken out of each: the board's timetable, and the tally of capabilities by
    state. tools/site/site_pages.py generates both from the documents, so a card
    cannot keep advertising a count or a rate the page itself no longer says."""
    import subprocess
    import sys
    r = subprocess.run([sys.executable, str(ROOT / 'tools' / 'site' / 'site_pages.py'), '--check'],
                       capture_output=True, text=True, cwd=ROOT)
    assert r.returncode == 0, r.stdout + r.stderr


def test_live_board_panel_matches_the_snapshot():
    """The board panel on the front page is rendered from docs/data/board.json
    by tools/site/board_panel.py -- a reading taken over the cable, not prose. If the
    page and the snapshot disagree, the page is claiming something the board did
    not say."""
    import subprocess
    import sys
    r = subprocess.run([sys.executable, str(ROOT / 'tools' / 'site' / 'board_panel.py'), '--check'],
                       capture_output=True, text=True, cwd=ROOT)
    assert r.returncode == 0, r.stdout + r.stderr


def test_readme_section_banners_exist_and_are_referenced():
    """Four section banners open the README's movements, drawn by
    tools/site/section_banners.py from the same chart the title banner uses. A
    reference to an image that is not there renders as a broken box on the
    front page of the project, and GitHub caches it."""
    import subprocess
    import sys
    r = subprocess.run([sys.executable, str(ROOT / 'tools' / 'site' / 'section_banners.py'), '--check'],
                       capture_output=True, text=True, cwd=ROOT)
    assert r.returncode == 0, r.stdout + r.stderr

    readme = (ROOT / 'README.md').read_text(encoding='utf-8')
    for src in re.findall(r'src="(docs/imgs/banners/[^"]+)"', readme):
        assert (ROOT / src).exists(), f'README references {src}, which does not exist'
    assert readme.count('docs/imgs/banners/') == 4, \
        'expected the four section banners in the README'


def test_the_board_panel_prose_follows_the_snapshot():
    """Issue #378: the caption said disarmed whatever the heartbeat said, and
    the revision and FRAME_REVERSE were typed rather than read."""
    import copy
    import importlib.util
    import json
    spec = importlib.util.spec_from_file_location(
        '_board_panel', ROOT / 'tools' / 'site' / 'board_panel.py')
    bp = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(bp)
    d = json.loads((DOCS / 'data' / 'board.json').read_text())
    armed = copy.deepcopy(d)
    armed['heartbeat']['armed'] = True
    armed['statustext'] = ['CFG r15 FR=0 DIR=-1,-1,-1,-1,-1,-1,-1,-1']
    out = bp.render(armed)
    assert '<strong>ARMED</strong>' in out and 'disarmed' not in out
    assert 'revision <b>15</b>' in out and 'FRAME_REVERSE = 0' in out
    assert 'IS present' in out


def test_an_absent_battery_reading_is_not_drawn_as_zero_volts():
    """Issue #400: an empty batteries mapping rendered "0.00 V"."""
    import copy
    import importlib.util
    import json
    spec = importlib.util.spec_from_file_location(
        '_board_panel', ROOT / 'tools' / 'site' / 'board_panel.py')
    bp = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(bp)
    d = json.loads((DOCS / 'data' / 'board.json').read_text())
    for batteries in ({}, {'0': {}}, {'0': {'voltage_mv': None}}):
        none = copy.deepcopy(d)
        none['batteries'] = batteries
        out = bp.render(none)
        assert '0.00 V' not in out, batteries
        assert 'no battery reading' in out, batteries


def test_the_shift_card_groups_tasks_by_their_core(monkeypatch):
    """Issue #379: a core-1 task at 400 Hz was drawn under core 0."""
    import importlib.util
    spec = importlib.util.spec_from_file_location(
        '_site_pages', ROOT / 'tools' / 'site' / 'site_pages.py')
    sp = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(sp)
    monkeypatch.setattr(sp, 'board_timetable',
                        lambda: [('1', 'fast loop', '400 Hz'), ('0', 'slow job', '20 Hz')])
    out = sp.render()
    core1, core0 = out.split('core 0 —', 1)
    assert 'fast loop' in core1 and '400<u>Hz' in core1
    assert 'fast loop' not in core0 and 'slow job' in core0
