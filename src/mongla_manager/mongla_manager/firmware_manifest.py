"""Which firmware build is on the board: its identity, matched to a CI manifest.

From firmware 77f963d the board reports a 128-bit build identity in
AUTOPILOT_VERSION (identity schema 1): the first 16 bytes of its ELF's
SHA-256. On its own that proves nothing. Firmware CI writes a
`build-manifest.json` beside every clean build that pairs the identity with
the source commit, the build profile and the artifact hashes. A board is
verified only when its identity matches one of those.

The manifests the vehicle trusts live on the deck, `~/mongla/deck/firmware/`
(or `$MONGLA_FIRMWARE_MANIFESTS`), one JSON file each, copied from the CI
artifact of the build that was flashed. Only a clean, unpatched Hengla
manifest of identity schema 1 counts. A local build reports a valid identity
and matches nothing, which is the truth: CI did not build it.
"""
from __future__ import annotations

import json
import os
from pathlib import Path

ENV = 'MONGLA_FIRMWARE_MANIFESTS'
DEFAULT_DIR = Path('~/mongla/deck/firmware')


def manifest_dir() -> Path:
    return Path(os.environ.get(ENV) or DEFAULT_DIR).expanduser()


def _trusted(m) -> bool:
    src = m.get('source') or {}
    return (m.get('manifest_schema') == 1 and m.get('component') == 'hengla'
            and m.get('identity_schema') == 1 and isinstance(m.get('build_id'), str)
            and len(m['build_id']) == 32 and src.get('dirty') is False
            and src.get('patched') is False)


def load(directory=None) -> dict:
    """{build_id: manifest} for every trusted manifest in `directory`.

    An unreadable or untrusted file is skipped: one bad file must not hide the
    good ones, and an absent directory is simply no manifests.
    """
    d = manifest_dir() if directory is None else Path(directory)
    out = {}
    try:
        files = sorted(d.glob('*.json'))
    except OSError:
        return out
    for f in files:
        try:
            m = json.loads(f.read_text())
        except (OSError, ValueError):
            continue
        if isinstance(m, dict) and _trusted(m):
            out[m['build_id'].lower()] = m
    return out


def verify(identity: dict, manifests: dict) -> dict:
    """{'verified', 'build_id', 'commit', 'profile', 'reason'} for one board."""
    bid = (identity or {}).get('build_id')
    out = {'verified': False, 'build_id': bid, 'commit': None, 'profile': None, 'reason': ''}
    if not bid:
        out['reason'] = 'the board sends no build identity (firmware before 77f963d)'
        return out
    m = manifests.get(bid.lower())
    if m is None:
        out['reason'] = (f'no trusted manifest for {bid[:8]} in {manifest_dir()} '
                         '(a local build, or its CI manifest was not copied there)')
        return out
    out.update(verified=True, commit=m['source'].get('commit'), profile=m.get('profile'),
               reason='matches a clean CI build manifest')
    return out


def describe(identity: dict, manifests=None) -> str:
    """The one line `connect` prints for the build."""
    v = verify(identity, load() if manifests is None else manifests)
    if v['verified']:
        return f'{v["build_id"][:8]} = {(v["commit"] or "?")[:7]} {v["profile"]} (CI manifest)'
    if v['build_id']:
        return f'{v["build_id"][:8]} unverified: {v["reason"]}'
    return f'unverified: {v["reason"]}'
