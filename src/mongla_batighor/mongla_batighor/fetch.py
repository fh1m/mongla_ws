"""Put the pinned Lichtblick web build on this machine.

    ros2 run mongla_batighor fetch                  # download, check, unpack
    ros2 run mongla_batighor fetch --from FILE.tgz  # a tarball already here

The tarball must match the hash in LICHTBLICK.json, or nothing is written.
Source maps are left out (130 of 173 MB, and only a debugger reads them),
and every text asset of a type in `_COMPRESS` and over 1 KB gets a gzip copy
beside it, so a weak link loads about a quarter of the bytes.
"""
from __future__ import annotations

import argparse
import gzip
import hashlib
import shutil
import sys
import tarfile
import tempfile
import urllib.request
from pathlib import Path

from mongla_batighor.pin import HOME, pin, web_dir

_COMPRESS = ('.js', '.wasm', '.css', '.html', '.json', '.svg', '.ttf')
# A socket that sends nothing for this long is a failed download, not a wait.
DOWNLOAD_TIMEOUT_S = 60


def sha256(path: Path) -> str:
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        for block in iter(lambda: f.read(1 << 20), b''):
            h.update(block)
    return h.hexdigest()


def unpack(tarball: Path, dest: Path, expected: str) -> int:
    """Check, unpack and compress. Returns the number of files written."""
    got = sha256(tarball)
    if got != expected:
        raise ValueError(f'{tarball}: sha256 {got}, expected {expected}; '
                         'nothing written')
    tmp = Path(tempfile.mkdtemp(prefix='.batighor-', dir=dest.parent))
    n = 0
    try:
        with tarfile.open(tarball) as tar:
            for m in tar.getmembers():
                name = Path(m.name)
                if name.is_absolute() or '..' in name.parts:
                    raise ValueError(f'{tarball}: unsafe path {m.name!r}')
                if not m.isfile() or name.suffix == '.map':
                    continue
                out = tmp / name
                out.parent.mkdir(parents=True, exist_ok=True)
                with tar.extractfile(m) as src, open(out, 'wb') as dst:
                    shutil.copyfileobj(src, dst)
                n += 1
                if name.suffix in _COMPRESS and m.size > 1024:
                    with open(out, 'rb') as src, gzip.open(
                            str(out) + '.gz', 'wb', compresslevel=9) as dst:
                        shutil.copyfileobj(src, dst)
        if not (tmp / 'index.html').exists():
            raise ValueError(f'{tarball}: no index.html; not a web build')
        # The working install moves aside, not away, until the new one is in
        # place: a failed rename puts it back (issue #404).
        old = None
        if dest.exists():
            old = Path(tempfile.mkdtemp(prefix='.batighor-old-', dir=dest.parent))
            old.rmdir()
            dest.rename(old)
        try:
            tmp.rename(dest)
        except BaseException:
            if old is not None:
                old.rename(dest)
            raise
        if old is not None:
            shutil.rmtree(old)
    finally:
        if tmp.exists():
            shutil.rmtree(tmp)
    return n


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--from', dest='src', type=Path,
                    help='a tarball already on this machine')
    ap.add_argument('--home', type=Path, default=HOME)
    a, _ = ap.parse_known_args(argv)
    p = pin()
    dest = web_dir(p['version'], a.home)
    if (dest / 'index.html').exists() and a.src is None:
        print(f'ok  Lichtblick {p["version"]} found at {dest} (not checked again; '
              'use --from to replace it)')
        return 0
    dest.parent.mkdir(parents=True, exist_ok=True)
    src = a.src
    if src is None:
        src = dest.parent / f'lichtblick-web-{p["version"]}.tar.gz'
        print(f'downloading {p["url"]}')
        try:
            with urllib.request.urlopen(p['url'], timeout=DOWNLOAD_TIMEOUT_S) as r, \
                    open(src, 'wb') as f:
                shutil.copyfileobj(r, f)
        except OSError:
            src.unlink(missing_ok=True)
            raise
    try:
        n = unpack(src, dest, p['sha256'])
    except ValueError as exc:
        print(f'FAIL {exc}', file=sys.stderr)
        return 1
    finally:
        if a.src is None and src.exists():
            src.unlink()
    print(f'ok  Lichtblick {p["version"]}: {n} files at {dest}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
