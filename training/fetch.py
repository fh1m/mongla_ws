#!/usr/bin/env python3
"""Download every public set named in `open_sets.txt`, and say what is in each.

    training/fetch.py                       # all of them; what is held already is skipped
    training/fetch.py owner/project ...
    training/fetch.py --list                # what each is, without downloading it

Needs your own Roboflow key, in ~/.config/roboflow_key or $ROBOFLOW_API_KEY. It is sent to Roboflow and
to nobody else, and never printed. Each set lands in $ARATI_DATA/datasets/universe with a SOURCE.md that
names its owner and licence. A set is data: its pictures and labels are taken, and nothing in it is run.
"""
import argparse
import concurrent.futures
import datetime
import json
import os
import pathlib
import shutil
import sys
import time
import urllib.error
import urllib.parse
import urllib.request
import zipfile

import yaml

from common import DATA, HERE, IMG_EXT

API = 'https://api.roboflow.com/'
TAKEN = {*IMG_EXT, '.txt', '.yaml'}
MOST = 20 << 30          # bytes one archive may unpack to


def key() -> str:
    said = os.environ.get('ROBOFLOW_API_KEY', '').strip()
    for home in (pathlib.Path('/home') / os.environ.get('USER', ''), pathlib.Path.home()):
        file = home / '.config/roboflow_key'
        if not said and file.is_file():
            said = file.read_text().strip()
    if not said:
        raise SystemExit('no Roboflow key: put yours in ~/.config/roboflow_key')
    return said


def ask(path: str, secret: str, tries: int = 4) -> dict:
    for k in range(tries):
        try:
            with urllib.request.urlopen(API + path + '?' + urllib.parse.urlencode({'api_key': secret}), timeout=60) as r:
                return json.load(r)
        except urllib.error.HTTPError as e:
            if e.code not in (429, 500, 502, 503) or k == tries - 1:
                raise RuntimeError(f'Roboflow answered {e.code}') from None      # its text holds the address, and so the key
        except (urllib.error.URLError, TimeoutError):
            if k == tries - 1:
                raise RuntimeError('Roboflow did not answer') from None
        time.sleep(5.0 * (k + 1))
    raise RuntimeError('Roboflow did not answer')


def unpack(archive: pathlib.Path, to: pathlib.Path) -> None:
    """Pictures, labels and data.yaml, each inside `to` whatever its name in the archive says."""
    with zipfile.ZipFile(archive) as z:
        if sum(i.file_size for i in z.infolist()) > MOST:
            raise RuntimeError('unpacks to more than 20 GB')
        for i in z.infolist():
            parts = [p for p in pathlib.PurePosixPath(i.filename).parts if p not in ('..', '/', '.')]
            if i.is_dir() or not parts or pathlib.PurePosixPath(parts[-1]).suffix.lower() not in TAKEN:
                continue
            out = to.joinpath(*parts)
            out.parent.mkdir(parents=True, exist_ok=True)
            with z.open(i) as src, open(out, 'wb') as dst:
                shutil.copyfileobj(src, dst)


def newest(project: dict) -> dict:
    versions = project.get('versions') or []
    if not versions:
        raise RuntimeError('its owner published no version')
    return max(versions, key=lambda v: int(str(v['id']).rsplit('/', 1)[-1]))


def fetch(which: str, secret: str, only_say: bool) -> str:
    owner, name = which.split('/')
    root = DATA / 'datasets/universe'
    held = list(root.glob(f'{owner}__{name}__v*'))
    if held:
        return f'{which}: held, {held[0].name}'
    got = ask(which, secret)
    project, version = got['project'], newest(got)
    number = str(version['id']).rsplit('/', 1)[-1]
    classes = project.get('classes') or {}
    says = f'{which}: v{number}, {version.get("images", "?")} pictures, {project.get("license") or "licence not said"}, {", ".join(list(classes)[:14])}'
    if only_say:
        return says
    for _ in range(40):                              # it makes an export when one is first asked for
        link = (ask(f'{which}/{number}/yolov8', secret).get('export') or {}).get('link')
        if link:
            break
        time.sleep(15.0)
    else:
        raise RuntimeError('no export after ten minutes')
    to = root / f'{owner}__{name}__v{number}'
    part = root / f'.{to.name}.part'
    shutil.rmtree(part, ignore_errors=True)          # only ever what an earlier try of this left
    part.mkdir(parents=True)
    archive = part / 'set.zip'
    with urllib.request.urlopen(link, timeout=120) as r, open(archive, 'wb') as f:
        shutil.copyfileobj(r, f, 1 << 20)
    unpack(archive, part)
    archive.unlink()
    count = sum(1 for p in part.rglob('*') if p.suffix.lower() in IMG_EXT)
    if not count or not (part / 'data.yaml').exists():
        raise RuntimeError('came without pictures or without data.yaml')
    names = yaml.safe_load((part / 'data.yaml').read_text())['names']
    (part / 'SOURCE.md').write_text(
        f'# {project.get("name", name)}\n\nSource: https://universe.roboflow.com/{which}/dataset/{number}\nOwner: {owner}. '
        f'Licence: {project.get("license") or "not said"}. Downloaded {datetime.date.today()} as YOLOv8. Classes: {names}.\n'
        f'Images in this version: {count}.\n')
    part.rename(to)
    return f'{says}: {count} here'


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('sets', nargs='*')
    ap.add_argument('--list', action='store_true')
    ap.add_argument('--at-once', type=int, default=4)
    a = ap.parse_args()
    lines = (HERE / 'open_sets.txt').read_text().splitlines()
    sets = a.sets or [s.split('#')[0].strip() for s in lines if s.split('#')[0].strip()]
    secret, failed = key(), 0
    with concurrent.futures.ThreadPoolExecutor(a.at_once) as pool:
        for job in concurrent.futures.as_completed(jobs := {pool.submit(fetch, s, secret, a.list): s for s in sets}):
            try:
                print(job.result(), flush=True)
            except Exception as e:                   # one bad set does not stop the rest
                failed += 1
                print(f'{jobs[job]}: FAIL {type(e).__name__}: {e}'.replace(secret, '<key>'), flush=True)
    print(f'{len(sets) - failed} of {len(sets)}')
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main())
