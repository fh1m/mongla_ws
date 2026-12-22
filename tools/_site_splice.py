"""Replace a generated block in one of the site's pages between two HTML comment markers.

Shared by the tools that write figures into the site (`wire_frame.py`,
`ledger_strip.py`), so the splice-and-check logic exists once. Standalone and
dependency-free: `tools/` runs without a ROS environment.
"""
from __future__ import annotations

import sys
from pathlib import Path

DOCS = Path(__file__).resolve().parents[1] / 'docs'


def page_with(name: str) -> Path:
    """The one page in docs/ that holds the `{name}` markers. A section may move between
    rooms; the tool that draws its figure follows the markers."""
    held = [p for p in sorted(DOCS.glob('*.html')) if f'<!-- {name}:begin -->' in p.read_text(encoding='utf-8')]
    return held[0] if len(held) == 1 else DOCS / 'index.html'


def splice(name: str, block: str, check: bool, target: Path | None = None, indent: str = '  ') -> int:
    """Put `block` between `<!-- {name}:begin -->` and `<!-- {name}:end -->` in
    `target` (the site page that holds the markers, unless told otherwise).

    With `check`, write nothing and return 1 if the file differs from what the
    tool would write -- the drift guard the docs contract test runs."""
    begin, end = f'<!-- {name}:begin -->', f'<!-- {name}:end -->'
    PAGE = target or page_with(name)
    page = PAGE.read_text(encoding='utf-8')
    if (page.count(begin) != 1 or page.count(end) != 1
            or page.index(end) < page.index(begin)):        # reversed pair (issue #358)
        print(f'expected exactly one {begin} / {end} pair, in that order, in {PAGE}',
              file=sys.stderr)
        return 2
    head, rest = page.split(begin, 1)
    _, tail = rest.split(end, 1)
    new = f'{head}{begin}\n{block}\n{indent}{end}{tail}'
    if check:
        if new != page:
            print(f'{name} figure has drifted -- re-run its tool', file=sys.stderr)
            return 1
        return 0
    PAGE.write_text(new, encoding='utf-8')
    return 0
