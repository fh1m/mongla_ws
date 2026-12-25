"""Lichtblick waits for every font on the page and draws nothing if one fails; a browser extension can bring one."""
import re
import shutil
import subprocess

import pytest

from arati_batighor.serve import FONTS_HEAD, THEME_HEAD

NODE = shutil.which('node')
# `waitForFonts` of Lichtblick 1.30.0, with one font that loads and one that cannot.
PAGE = """
class FontFace { constructor(bad) { this.bad = bad; } load() { return this.bad ? Promise.reject(new Error('network')) : Promise.resolve(this); } }
const window = { FontFace };
%s
Promise.all([new FontFace(false), new FontFace(true)].map(async e => await e.load())).then(() => console.log('drawn'), () => console.log('black'));
"""


def drawn(script: str) -> str:
    return subprocess.run([NODE, '-e', PAGE % script], capture_output=True, text=True, timeout=30).stdout.strip()


@pytest.mark.skipif(NODE is None, reason='node runs the page script')
def test_the_console_is_drawn_when_a_font_cannot_load():
    script = re.fullmatch(r'<script>(.*)</script>', FONTS_HEAD.decode()).group(1)
    assert drawn('') == 'black'            # the app as it is, or this proves nothing
    assert drawn(script) == 'drawn'


def test_it_comes_before_everything_else_in_the_head():
    assert THEME_HEAD.startswith(FONTS_HEAD)
