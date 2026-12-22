"""The site is a home page and six rooms, and one list says what is in them.

docs/_data/rooms.yml draws the top bar and what drops from it, every room's contents, the map on the home
page and the redirect for links made when the site was one long page. If it names a chapter
its room does not hold, a reader lands nowhere, so the list is compared with the pages.
"""
import re
import sys
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
DOCS = ROOT / 'docs'
ROOMS = yaml.safe_load((DOCS / '_data/rooms.yml').read_text(encoding='utf-8'))
PAGES = sorted(DOCS.glob('*.html'))


def chapters(html: str) -> list[tuple[str, str]]:
    return re.findall(r'<section\b[^>]*\bid="([^"]+)"[^>]*\bdata-chapter="([^"]+)"', html)


@pytest.mark.parametrize('room', ROOMS, ids=lambda r: r['id'])
def test_a_room_holds_the_chapters_the_list_gives_it_in_order(room):
    html = (DOCS / room['url']).read_text(encoding='utf-8')
    assert chapters(html) == [(c['id'], c['name']) for c in room['chapters']]
    assert re.search(rf'^room: {room["id"]}$', html, re.M), 'the layout finds the room by this line'
    assert all(isinstance(room[k], str) for k in ('num', 'name', 'title', 'sub', 'bn', 'en'))
    letter = ' '.join((DOCS / 'why-arati.md').read_text(encoding='utf-8').replace('> ', '').split())
    assert room['bn'] in letter and room['en'] in letter, 'a room quotes the letter, not a paraphrase'
    assert all(c.get('line') and set(c) == {'id', 'name', 'line'} for c in room['chapters'])


def test_every_page_is_the_home_or_a_room():
    assert {p.name for p in PAGES} == {'index.html'} | {r['url'] for r in ROOMS}


def test_no_id_is_used_twice_across_the_site():
    """An old link carries only an id; two pages with the same one would make it a guess."""
    seen: dict[str, str] = {}
    for page in PAGES:
        for i in re.findall(r'\sid="([^"]+)"', page.read_text(encoding='utf-8')):
            assert i not in seen, f'#{i} is in {seen.get(i)} and {page.name}'
            seen[i] = page.name


def broken_links(pages: dict[str, str]) -> list[str]:
    ids = {n: set(re.findall(r'\sid="([^"]+)"', t)) for n, t in pages.items()}
    out = []
    for name, text in pages.items():
        for page, frag in re.findall(r'href="(\./|[\w-]+\.html)?#([^"{]+)"', text):
            target = {'': name, './': 'index.html'}.get(page, page)
            if target in ids and frag not in ids[target]:
                out.append(f'{name} -> {target}#{frag}')
    return out


def test_every_link_between_rooms_lands():
    assert broken_links({p.name: p.read_text(encoding='utf-8') for p in PAGES}) == []


def test_a_link_to_a_moved_chapter_is_caught():
    assert broken_links({'index.html': '<a href="water.html#gone">', 'water.html': '<b id="here">'})


def test_the_templates_use_only_what_the_preview_can_draw():
    """GitHub builds the site with Liquid and tools/site/preview_docs.py draws it with Jinja2.
    A filter with an argument, or a tag Jinja2 lacks, would make the preview lie."""
    allowed = re.compile(r'''\{%\s(?:if|elif|else|endif|for|endfor|include)\b[^%]*%\}'''
                         r'''|\{\{ ?(?:'[^']*'|[\w.]+)(?: \| (?:relative_url|absolute_url|jsonify))? ?\}\}''')
    for path in [*DOCS.glob('_layouts/*.html'), *DOCS.glob('_includes/*.html'), *PAGES]:
        text = path.read_text(encoding='utf-8')
        for tag in re.findall(r'\{\{.*?\}\}|\{%.*?%\}', text):
            assert allowed.fullmatch(tag), f'{path.name}: {tag}'


def test_the_tools_find_the_page_that_holds_their_figure():
    sys.path.insert(0, str(ROOT / 'tools'))
    from _site_splice import page_with
    assert page_with('board').name == 'machine.html'
    assert page_with('ledger').name == 'evidence.html'


def test_every_picture_reserves_its_place():
    """Without a width and a height a picture takes its room only once it loads, and pushes a
    reader who followed a link to a chapter off that chapter."""
    for page in PAGES:
        for tag in re.findall(r'<img\b[^>]*>', page.read_text(encoding='utf-8')):
            assert re.search(r' width="\d+"', tag) and re.search(r' height="\d+"', tag), f'{page.name}: {tag[:90]}'
