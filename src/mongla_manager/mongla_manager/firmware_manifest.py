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
import re
from pathlib import Path

ENV = 'MONGLA_FIRMWARE_MANIFESTS'
DEFAULT_DIR = Path('~/mongla/deck/firmware')


def manifest_dir() -> Path:
    return Path(os.environ.get(ENV) or DEFAULT_DIR).expanduser()


def _hex(value, digits) -> bool:
    return isinstance(value, str) and re.fullmatch(f'[0-9a-f]{{{digits}}}', value) is not None


def why_untrusted(m) -> str:
    """Why this parsed JSON proves nothing about a board, or '' when it does.

    The fields are the ones the firmware's `tools/build_manifest.py` writes for
    Hengla. Each is checked for type as well as value: a file damaged in transit
    must be refused here, not crash `connect` at the pool.
    """
    if not isinstance(m, dict):
        return 'not a JSON object'
    if m.get('manifest_schema') != 1 or m.get('identity_schema') != 1:
        return 'not manifest and identity schema 1'
    if m.get('component') != 'hengla':
        return 'not a Hengla build'
    src = m.get('source')
    if not isinstance(src, dict):
        return 'no source record'
    if src.get('dirty') is not False or src.get('patched') is not False:
        return 'not a clean, unpatched build'
    if not (_hex(src.get('commit'), 40) and _hex(src.get('tree'), 40)):
        return 'no full source commit and tree'
    if not (isinstance(m.get('profile'), str) and m['profile'].strip()):
        return 'no build profile'
    if m.get('identity_algorithm') != 'elf-sha256-prefix128':
        return 'not the Hengla identity algorithm'
    if not (_hex(m.get('build_id'), 32) and _hex(m.get('elf_sha256'), 64)
            and m['elf_sha256'].startswith(m['build_id'])):
        return 'the build id is not the start of the ELF hash'
    return ''


def _scan(directory) -> tuple[dict, list]:
    """({build_id: manifest}, ['file: why it was ignored'])."""
    d = manifest_dir() if directory is None else Path(directory)
    good, ignored = {}, []
    try:
        files = sorted(d.glob('*.json'))
    except OSError:
        return good, ignored
    for f in files:
        try:
            m = json.loads(f.read_text())
        except (OSError, ValueError, RecursionError):
            ignored.append(f'{f.name}: unreadable')
            continue
        why = why_untrusted(m)
        if why:
            ignored.append(f'{f.name}: {why}')
        else:
            good[m['build_id']] = m
    return good, ignored


def load(directory=None) -> dict:
    """{build_id: manifest} for every trusted manifest in `directory`.

    An unreadable or untrusted file is skipped: one bad file must not hide the
    good ones, and an absent directory is simply no manifests. `verify` names
    the skipped files when the board matches none.
    """
    return _scan(directory)[0]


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
        ignored = _scan(None)[1]
        if ignored:
            out['reason'] += '; ignored there: ' + '; '.join(ignored)
        return out
    out.update(verified=True, commit=m['source']['commit'], profile=m['profile'],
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
