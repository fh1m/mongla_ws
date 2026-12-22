#!/usr/bin/env python3
"""The measurement ledger as a core sample -- counted, not characterised.

`.claude/context/measured-bars.md` is appended to in the order things were
measured. This tool reads it and draws one column per entry (`## ` heading),
left to right in that order:

  height  the number of table rows in the entry -- how many numbers it holds
  colour  what the entry's OWN HEADING says happened:
            taken back  -- RETRACT / REFUTED / WITHDRAWN / REJECTED / WRONG /
                           DELETED / CONTAMINATED
            said no     -- the idea was measured and the answer was to leave it
                           off (leave it off / OFF wins / not chosen /
                           Unsupported / adopt nothing)
            stands      -- everything else

The rule is deliberately crude and printed on the page: it counts what each
entry says about itself, so it can undercount (an entry that retracts something
without saying so in its title is counted as standing) but it cannot invent a
retraction. That is the right direction to be wrong in.

It also writes the lede sentence that carries the counts, because the previous
hand-written one said "more than half" and the file never supported it.

    python3 tools/site/ledger_strip.py            # rewrite the figure in place
    python3 tools/site/ledger_strip.py --check    # exit 1 if the page has drifted
"""
from __future__ import annotations

import argparse
import html
import re
import sys
from dataclasses import dataclass
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

sys.path.insert(1, str(Path(__file__).resolve().parents[1]))  # tools/: shared libraries
from _site_splice import splice  # noqa: E402

LEDGER = Path(__file__).resolve().parents[2] / '.claude' / 'context' / 'measured-bars.md'
TAKEN_BACK = re.compile(r'RETRACT|REFUTED|WITHDRAWN|REJECTED|WRONG|DELETED|CONTAMINATED')
SAID_NO = re.compile(r'leave it off|OFF wins|not chosen|UNSUPPORTED|ADOPT NOTHING', re.I)
RULE_ROW = re.compile(r'^\|[\s:|-]+\|?\s*$')          # a markdown table's |---| line


@dataclass(frozen=True)
class Entry:
    title: str
    rows: int
    kind: str      # 'back' | 'no' | 'ok'


def read_ledger(text: str) -> list[Entry]:
    entries, title, rows = [], None, 0
    for line in text.split('\n') + ['## ']:
        if line.startswith('## '):
            if title is not None:
                kind = ('back' if TAKEN_BACK.search(title)
                        else 'no' if SAID_NO.search(title) else 'ok')
                entries.append(Entry(title, rows, kind))
            title, rows = line[3:].strip(), 0
        elif title is not None and line.startswith('|') and not RULE_ROW.match(line):
            rows += 1
    return entries


def _plain(title: str) -> str:
    """Heading text for a tooltip: markdown backticks dropped."""
    return title.replace('`', '').strip()


def render(entries: list[Entry]) -> str:
    e = html.escape
    # A ledger whose entries carry no tables has nothing to scale against; draw
    # every core at the floor height rather than divide by zero (issue #375).
    tallest = max((x.rows for x in entries), default=0) or 1
    back = [x for x in entries if x.kind == 'back']
    said_no = [x for x in entries if x.kind == 'no']
    rows = sum(x.rows for x in entries)
    cols = ''.join(
        f'<li class="core--{x.kind}" style="--h:{max(x.rows / tallest, 0.04):.3f}" '
        f'title="{e(_plain(x.title))} · {x.rows} rows"></li>'
        for x in entries)
    lede = (
        f'  <p class="lede col quiet">The measurement ledger holds {len(entries)} entries and '
        f'{rows} rows of numbers. {len(back)} of those entries say, in their own title, that '
        f'they took an earlier result back; {len(said_no)} more measured an idea and the answer '
        f'was to leave it off. They are kept where anyone can read them, because a project that '
        f'quietly deletes its wrong answers is a project you cannot check. The full ledger is '
        f'<a href="https://github.com/Compasless/arati_ws/blob/main/.claude/context/measured-bars.md">'
        f'here</a>.</p>')
    fig = (
        f'  <figure class="core" aria-label="{len(entries)} ledger entries in the order they '
        f'were written; {len(back)} taken back, {len(said_no)} said no">\n'
        f'   <ol class="core__cols">{cols}</ol>\n'
        f'   <div class="core__axis"><span>first entry</span><span>newest</span></div>\n'
        f'   <figcaption><span class="core__k core--back">taken back · {len(back)}</span>'
        f'<span class="core__k core--no">measured, answer was no · {len(said_no)}</span>'
        f'<span class="core__k core--ok">stands · '
        f'{len(entries) - len(back) - len(said_no)}</span><br>'
        f'One column per entry, in the order the file was written; height is how many numbers '
        f'it holds. The colour is what each entry says about <em>itself</em> in its title, '
        f'counted by <code>tools/site/ledger_strip.py</code> &mdash; so it can miss a retraction '
        f'that is not in a title, but it cannot invent one.</figcaption>\n'
        f'  </figure>')
    return lede + '\n' + fig


def _anchor(title: str, seen: dict) -> str:
    """The id GitHub (and the wiki) give a heading: lower case, punctuation
    other than '-' and '_' dropped, spaces to '-', a repeat numbered."""
    a = re.sub(r'[^\w\- ]', '', title.lower()).replace(' ', '-')
    n = seen.get(a, 0)
    seen[a] = n + 1
    return a if n == 0 else f'{a}-{n}'


def contents(entries: list[Entry]) -> str:
    """The ledger's own contents list: every entry, linked, its outcome marked."""
    seen: dict = {}
    tag = {'back': ' — *taken back*', 'no': ' — *measured, not adopted*', 'ok': ''}
    lines = ['**Contents.** Every entry, in order. *Taken back* marks a number later retracted;',
             '*measured, not adopted* marks an option the measurement said no to.', '']
    for x in entries:
        lines.append(f'- [{x.title}](#{_anchor(x.title, seen)}){tag[x.kind]}')
    return '\n'.join(lines)


README = LEDGER.parents[2] / 'README.md'
SITE_JS = LEDGER.parents[2] / 'docs/assets/site.js'


def readme_counts(entries: list[Entry], check: bool) -> int:
    """The README states the ledger's counts in prose. Written here, so two
    branches that each add an entry need this tool re-run after a merge and
    never a hand count (three hand resolutions on 2026-11-10)."""
    n, rows = len(entries), sum(x.rows for x in entries)
    back = sum(x.kind == 'back' for x in entries)
    no = sum(x.kind == 'no' for x in entries)
    old = README.read_text(encoding='utf-8')
    subs = [
        (r'\*\*[\d,]+ entries, [\d,]+ rows of numbers\*\*',
         f'**{n} entries, {rows:,} rows of numbers**'),
        (r'\*\*\d+ of those \d+ entries', f'**{back} of those {n} entries'),
        (r'\d+(\s+)more measured an idea', rf'{no}\1more measured an idea'),
        (r'\d+ measurement entries, of(\s+)which \d+ say',
         rf'{n} measurement entries, of\1which {back} say'),
    ]
    new = old
    for pattern, to in subs:
        new, hits = re.subn(pattern, to, new)
        if not hits:
            print(f'README.md no longer has the sentence {pattern!r} rewrites',
                  file=sys.stderr)
            return 1
    if new == old:
        return 0
    if check:
        print('README.md ledger counts have drifted -- re-run tools/site/ledger_strip.py',
              file=sys.stderr)
        return 1
    README.write_text(new, encoding='utf-8')
    return 0


def figure_counts(entries: list[Entry], check: bool) -> int:
    """The story room's Feynman instrument reads the retractions out; its numbers are these."""
    back = sum(x.kind == 'back' for x in entries)
    no = sum(x.kind == 'no' for x in entries)
    old = new = SITE_JS.read_text(encoding='utf-8')
    for pattern, to in (
            (r'(<span class=\\"num\\">)\d+(</span> entries whose titles say)', rf'\g<1>{back}\g<2>'),
            (r'(<span class=\\"num\\">)\d+(</span> more that measured an idea)', rf'\g<1>{no}\g<2>'),
            (r'("ins": "retractions", "num": ")\d+(")', rf'\g<1>{back}\g<2>')):
        new, hits = re.subn(pattern, to, new)
        if hits != 1:
            print(f'site.js: expected {pattern!r} once, found it {hits} times', file=sys.stderr)
            return 1
    if new != old and check:
        print('site.js ledger counts have drifted -- re-run tools/site/ledger_strip.py', file=sys.stderr)
        return 1
    if new != old:
        SITE_JS.write_text(new, encoding='utf-8')
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--check', action='store_true', help='exit 1 if the page has drifted')
    args = ap.parse_args()
    entries = read_ledger(LEDGER.read_text(encoding='utf-8'))
    rc = splice('ledger', render(entries), args.check)
    rc = rc or splice('contents', contents(entries), args.check, target=LEDGER, indent='')
    rc = rc or readme_counts(entries, args.check)
    rc = rc or figure_counts(entries, args.check)
    if rc == 0:
        kinds = {k: sum(1 for x in entries if x.kind == k) for k in ('back', 'no', 'ok')}
        print(f'{len(entries)} entries, {sum(x.rows for x in entries)} rows, {kinds}')
    return rc


if __name__ == '__main__':
    sys.exit(main())
