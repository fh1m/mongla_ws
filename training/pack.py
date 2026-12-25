#!/usr/bin/env python3
"""Make one training set out of every source in `mix.yaml`: small, quick to load, no near-copies.

    training/pack.py --out ~/arati_data/training/packs/v1            # 640 px
    training/pack.py --out ... --size 960 --apart 40
    training/pack.py --self-test

Published sets are films cut into pictures, and teams copy each other's: of 44 448 pictures 28 % were
within 28 of 256 fingerprint bits of another. A copy costs an epoch as much as a new picture does and
teaches nothing, so one of each is kept. Pictures are written at the size they are trained at, which a
small processor reads several times faster than the originals, and which fits on another machine.

Writes images/{train,val}, labels/{train,val}, data.yaml and pack.json (what came from where).
"""
import argparse
import collections
import json
import multiprocessing
import pathlib
import random
import sys
import tempfile

import cv2
import numpy as np
import yaml

from common import DATA, HERE, boxes, label_of, pictures


def fingerprint(picture) -> np.ndarray:
    """256 bits: a 17 by 16 grey, each pixel darker than its left neighbour or not."""
    small = cv2.resize(cv2.cvtColor(picture, cv2.COLOR_BGR2GRAY), (17, 16), interpolation=cv2.INTER_AREA).astype(int)
    return np.where((small[:, 1:] > small[:, :-1]).ravel(), 1, -1).astype(np.int8)


def _read(job):
    """One picture at the size it is trained at, its fingerprint and its boxes in our classes."""
    path, names, classes, size = job
    cv2.setNumThreads(1)
    frame = cv2.imread(str(path))
    if frame is None:
        return None
    rows = []
    for c, *b in boxes(label_of(path)):
        name = names[c] if c < len(names) else None
        if name is None:
            return None                              # a prop left without a box would be taught as background
        x0, y0, x1, y1 = np.clip(b, 0.0, 1.0)
        if name in classes and x1 > x0 and y1 > y0:
            rows.append(f'{classes.index(name)} {(x0 + x1) / 2:.6f} {(y0 + y1) / 2:.6f} {x1 - x0:.6f} {y1 - y0:.6f}')
    k = size / max(frame.shape[:2])
    if k < 1.0:
        frame = cv2.resize(frame, None, fx=k, fy=k, interpolation=cv2.INTER_AREA)
    return cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 93])[1].tobytes(), fingerprint(frame), rows


class Seen:
    """Fingerprints kept so far; `new` says whether one is `apart` bits from them all, and keeps it."""

    def __init__(self, apart: int, room: int):
        self.apart, self.bank, self.n = apart, np.zeros((room, 256), np.float32), 0

    def new(self, print_) -> bool:
        if self.n and ((256 - self.bank[:self.n] @ print_.astype(np.float32)) / 2).min() < self.apart:
            return False
        self.bank[self.n] = print_
        self.n += 1
        return True


def listed(mix) -> dict:
    """source: [(train or val, picture)], names, share."""
    from library_root import library
    judged = [s.get('at', s.get('library')) for s in yaml.safe_load((HERE / 'sets.yaml').read_text())['judged'].values()]
    out = {}
    for name, s in mix['sources'].items():
        where = s.get('split') or s.get('at') or s['library']
        if where in judged:
            raise SystemExit(f'{name}: {where} is judged on, and cannot be trained on')
        root = library(*where.split('/')) if 'library' in s else DATA / where
        if 'split' in s:
            found = [(part, p) for part in ('train', 'val') for p in pictures(pathlib.Path(root) / part / 'images')]
        else:                                       # one in twenty is for watching the training, not judging it
            found = [('val' if k % 20 == 0 else 'train', p) for k, p in enumerate(pictures(root))]
        if not found:
            print(f'WARNING: {name}: no pictures in {root}')
        out[name] = found, s.get('names', mix['classes']), s.get('share')
    return out


def pack(mix: dict, out: pathlib.Path, size: int, apart: int, workers: int, sources=None) -> dict:
    out = pathlib.Path(out)
    if out.exists() and any(out.iterdir()):
        raise SystemExit(f'{out} is not empty')
    for part in ('train', 'val'):
        for kind in ('images', 'labels'):
            (out / kind / part).mkdir(parents=True)
    sources = sources or listed(mix)
    seen = Seen(apart, sum(len(f) for f, _, _ in sources.values()))
    report, total = {}, 0
    # Fresh processes: a forked one inherits OpenCV's threads locked, and waits for ever.
    with multiprocessing.get_context('spawn').Pool(workers) as pool:
        # Those with no share first: a share is of what they came to.
        for name, (found, names, share) in sorted(sources.items(), key=lambda s: s[1][2] is not None):
            found = list(found)
            random.Random(0).shuffle(found)
            most = int(total * share / (1.0 - share)) if share else len(found)
            kept, near, props = 0, 0, collections.Counter()
            jobs = ((p, names, mix['classes'], size) for _, p in found)
            for (part, p), got in zip(found, pool.imap(_read, jobs, chunksize=16)):
                if got is None or kept >= most:
                    continue
                jpg, print_, rows = got
                if not seen.new(print_):
                    near += 1
                    continue
                stem = f'{name}_{kept:06d}'
                (out / 'images' / part / f'{stem}.jpg').write_bytes(jpg)
                (out / 'labels' / part / f'{stem}.txt').write_text('\n'.join(rows) + '\n' if rows else '')
                kept += 1
                props.update(mix['classes'][int(r.split()[0])] for r in rows)
            total += kept
            report[name] = dict(had=len(found), kept=kept, near_copies=near, props=dict(props))
            print(f'{name}: {kept} of {len(found)}, {near} near-copies left out; {dict(props)}', flush=True)
    (out / 'data.yaml').write_text('train: images/train\nval: images/val\nnames:\n' + ''.join(
        f'  {i}: {c}\n' for i, c in enumerate(mix['classes'])))
    (out / 'pack.json').write_text(json.dumps(dict(size=size, apart=apart, sources=report), indent=1))
    return report


def self_test() -> int:
    rng = np.random.default_rng(0)
    with tempfile.TemporaryDirectory() as td:
        td = pathlib.Path(td)
        (td / 'a/images').mkdir(parents=True)
        (td / 'a/labels').mkdir()
        first = cv2.resize((rng.random((9, 12, 3)) * 255).astype(np.uint8), (1200, 900), interpolation=cv2.INTER_CUBIC)
        other = cv2.resize((rng.random((9, 12, 3)) * 255).astype(np.uint8), (1200, 900), interpolation=cv2.INTER_CUBIC)
        for k, f in enumerate((first, cv2.GaussianBlur(first, (5, 5), 0), other)):      # the second is a copy
            cv2.imwrite(str(td / f'a/images/{k}.jpg'), f)
            (td / f'a/labels/{k}.txt').write_text('1 .5 .5 .2 .2\n0 .1 .1 .3 .1 .3 .5\n')
        cv2.imwrite(str(td / 'a/images/3.jpg'), cv2.flip(other, 1))                     # holds a prop with no name
        (td / 'a/labels/3.txt').write_text('1 .5 .5 .2 .2\n2 .5 .5 .1 .1\n')
        found = [('train', p) for p in pictures(td / 'a')]
        got = pack(dict(classes=['gate', 'flare_red']), td / 'out', 640, 28, 1,
                   {'a': (found, ['gate', 'flare_red', None], None)})['a']
        frame = cv2.imread(str(next((td / 'out/images/train').iterdir())))
        rows = next((td / 'out/labels/train').iterdir()).read_text().splitlines()
        good = (got['kept'], got['near_copies'], frame.shape[1]) == (2, 1, 640) and rows == [
            '1 0.500000 0.500000 0.200000 0.200000', '0 0.200000 0.300000 0.200000 0.400000']
    print('self-test', 'ok' if good else f'FAIL {got}')
    return 0 if good else 1


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--out')
    ap.add_argument('--mix', default=str(HERE / 'mix.yaml'))
    ap.add_argument('--size', type=int, default=640, help='the longer side, in pixels')
    ap.add_argument('--apart', type=int, default=28, help='fingerprint bits two pictures must differ by, of 256')
    ap.add_argument('--workers', type=int, default=4)
    ap.add_argument('--self-test', action='store_true')
    a = ap.parse_args()
    if a.self_test:
        return self_test()
    if not a.out:
        ap.error('--out is needed')
    pack(yaml.safe_load(pathlib.Path(a.mix).read_text()), pathlib.Path(a.out).expanduser(), a.size, a.apart, a.workers)
    return 0


if __name__ == '__main__':
    sys.exit(main())
