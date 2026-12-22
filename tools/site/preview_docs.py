#!/usr/bin/env python3
"""Render the whole site into docs/_site/ (gitignored) to look at before it is published.

GitHub Pages builds docs/ with Jekyll. This draws the same pages without a Ruby toolchain:
the layouts and includes here use only the part of Liquid that Jinja2 reads the same way
(if, for, include, and the three filters below), and test/test_site_rooms.py keeps it so.

    python3 tools/site/preview_docs.py            # then: python3 -m http.server -d docs/_site
"""
import json
import re
import shutil
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
DOCS = ROOT / 'docs'
OUT = DOCS / '_site'


def front(path: Path) -> tuple[dict, str]:
    """A page's front matter and its body; a file without front matter is copied, not built."""
    import yaml
    m = re.match(r'---\n(.*?)\n---\n(.*)', path.read_text(encoding='utf-8'), re.S)
    return (yaml.safe_load(m.group(1)), m.group(2)) if m else ({}, '')


def render(path: Path) -> str:
    import jinja2
    import yaml
    env = jinja2.Environment(undefined=jinja2.ChainableUndefined)
    env.filters.update(
        relative_url=lambda u: '.' + u if u != '/' else './',
        absolute_url=lambda u: 'https://compasless.github.io/arati_ws' + u,
        jsonify=lambda v: json.dumps(v, ensure_ascii=False))

    def expand(text: str) -> str:
        found = re.sub(r'\{% include ([\w.]+) %\}',
                       lambda m: expand((DOCS / '_includes' / m.group(1)).read_text()), text)
        return found

    page, body = front(path)
    page['url'] = '/' if path.stem == 'index' else f'/{path.stem}.html'
    ctx = {'page': page, 'site': {'data': {
        'rooms': yaml.safe_load((DOCS / '_data/rooms.yml').read_text())}}}
    if path.suffix == '.md':
        import markdown
        body = markdown.markdown(body, extensions=['tables', 'fenced_code', 'toc', 'md_in_html'])
    else:
        body = env.from_string(expand(body)).render(ctx)
    layout = (DOCS / '_layouts' / f"{page.get('layout', 'default')}.html").read_text()
    return env.from_string(expand(layout)).render(ctx, content=body)


def main() -> None:
    shutil.rmtree(OUT, ignore_errors=True)
    OUT.mkdir()
    for d in ('assets', 'imgs', 'evidence', 'data'):
        (OUT / d).symlink_to(DOCS / d)
    for path in sorted([*DOCS.glob('*.html'), *DOCS.glob('*.md')]):
        if front(path)[0]:
            (OUT / f'{path.stem}.html').write_text(render(path), encoding='utf-8')
    print(f'rendered {len(list(OUT.glob("*.html")))} pages into {OUT.relative_to(ROOT)}')


if __name__ == '__main__':
    main()
