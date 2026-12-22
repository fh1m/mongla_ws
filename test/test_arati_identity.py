"""The project's name and story, held where a reader meets them.

Arati is named for Arati of Satyajit Ray's Mahanagar (docs/why-arati.md). Every surface that
introduces the project carries the name, the Bangla, the way to the letter, and the Compasless
mark it is published under. Each check reads the file a reader actually gets.
"""
from __future__ import annotations

import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SITE = (ROOT / 'docs/index.html').read_text(encoding='utf-8')
ESSAY = (ROOT / 'docs/why-arati.md').read_text(encoding='utf-8')
README = (ROOT / 'README.md').read_text(encoding='utf-8')


def test_the_site_title_spells_the_name_one_letter_per_span():
    title = re.search(r'<h1[^>]*class="[^"]*title[^"]*"[^>]*>(.*?)</h1>', SITE, re.S)
    assert title, 'the hero title is gone'
    letters = re.findall(r'<span>([A-Za-z])</span>', title.group(1))
    assert ''.join(letters) == 'Arati'
    assert 'আরতি' in title.group(0) or 'আরতি' in SITE[title.end():title.end() + 600]


def test_the_site_says_where_the_name_comes_from_and_links_the_letter():
    origin = re.search(r'class="title__origin"[^>]*>(.*?)</p>', SITE, re.S)
    assert origin, 'the origin line under the title is gone'
    assert 'Mahanagar' in origin.group(1) and 'why-arati.html' in origin.group(1)
    chapter = re.search(r'<section id="name".*?</section>', SITE, re.S)
    assert chapter, 'the name chapter is gone'
    beats = re.findall(r'<article class="beat">.*?</article>', chapter.group(0), re.S)
    assert len(beats) == 6
    for beat in beats:
        assert re.search(r'<p lang="bn">[\u0980-\u09FF]', beat), 'each beat carries its Bangla line'


def test_the_essay_is_a_page_of_its_own_with_its_title_in_bangla():
    front = ESSAY.split('---', 2)[1]
    assert 'title: Why Arati · আরতি' in front
    assert re.search(r'^essay: true$', front, re.M), 'the essay layout sets its measure'
    body = ESSAY.split('---', 2)[2]
    for heading in ('## What I would send back', '## The other lamp', '## Reading and evidence'):
        assert heading in body


def test_the_readme_wiki_and_book_lead_to_the_letter():
    assert 'docs/why-arati.md' in README
    for page in ('.claude/context/wiki/Home.md', '.claude/context/README.md'):
        assert 'why-arati.md' in (ROOT / page).read_text(encoding='utf-8'), page


def test_the_compasless_mark_is_served_and_shown():
    for size in (16, 32, 64, 512):
        assert (ROOT / f'docs/assets/compasless/compasless-icon-{size}.png').is_file()
    foot = (ROOT / 'docs/_includes/colophon.html').read_text(encoding='utf-8')
    assert 'assets/compasless/compasless-icon-64.png' in foot
    assert 'docs/assets/compasless/compasless-icon-64.png' in README
    assert 'github.com/Compasless' in foot and 'github.com/Compasless' in README


def test_the_ros_graph_carries_the_name():
    msgs = ROOT / 'src/arati_interfaces/msg'
    assert (msgs / 'AratiState.msg').is_file() and (msgs / 'AratiSafety.msg').is_file()
    packages = sorted(p.name for p in (ROOT / 'src').iterdir() if (p / 'package.xml').is_file())
    assert packages and all(name.startswith('arati_') for name in packages), packages
