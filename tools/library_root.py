"""Where the underwater library is: footage, labelled sets, frames and detector runs, by year.

The library left the development box for the storage machine on 2026-12-24, because
the box was 99 % full. Four study tools and one test had its old address written
into them. They had already been broken by a rename: a sweep that changed the
project's name in the text changed it inside a path as well, and the folder it
then named had never existed. One of them was a test, and it SKIPPED, which
reads as a pass.

So the address is written in one place, outside the repository, and a tool that
cannot find the library says so instead of reporting that no clips matched.

Resolution order, first hit wins:

  1. $ARATI_LIBRARY
  2. the first line of ~/.arati/library_root

Both are operator state, outside the repository. `library('2025', 'raw_videos')`
is a path inside it. The layout is in `.claude/context/perception/data-library.md`.
"""
from __future__ import annotations

import os
import pathlib

ENV_VAR = 'ARATI_LIBRARY'
CONFIG = pathlib.Path('.arati') / 'library_root'


def _homes():
    """The login home first. Inside the dev container $HOME is the workspace."""
    user = os.environ.get('USER', '')
    if user:
        yield pathlib.Path('/home') / user
    yield pathlib.Path.home()


def library_root(required: bool = True) -> str:
    """The library's root. Raises SystemExit with instructions when it cannot be found."""
    said = os.environ.get(ENV_VAR, '').strip()
    if not said:
        for home in _homes():
            f = home / CONFIG
            if f.is_file() and f.read_text().strip():
                said = f.read_text().splitlines()[0].strip()
                break
    try:
        if said and (pathlib.Path(said) / 'index.jsonl').is_file():
            return said
    except OSError:                          # a network mount whose far end is asleep
        pass
    if not required:
        return ''
    raise SystemExit(
        'the underwater library is not reachable'
        + (f' at {said!r}' if said else '') + '.\n'
        '  Is the storage machine on and mounted? To point at a copy instead:\n'
        f'  export {ENV_VAR}=/path/to/Underwater\n'
        '  mkdir -p ~/.arati && echo /path/to/Underwater > ~/.arati/library_root')


def library(*parts: str, required: bool = True) -> str:
    """A path inside the library. With `required=False`, '' when there is no library."""
    root = library_root(required)
    return os.path.join(root, *parts) if root else ''
