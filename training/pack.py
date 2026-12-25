#!/usr/bin/env python3
"""Make one training set out of every source in `mix.yaml`: small, quick to load, no near-copies.

    training/pack.py --out ~/arati_data/training/packs/v1            # 640 px
    training/pack.py --out ... --size 960 --apart 40
    training/pack.py --out ... --day ~/arati_data/datasets/labelled/today      # this morning's film, in minutes
    training/pack.py --out .../v5 --like .../v4 --size 1280     # the same pictures and labels, at the camera's own size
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
import shutil
import sys
import tempfile

import cv2
import numpy as np
import yaml

from common import DATA, HERE, boxes, label_of, pictures


SAME_PICTURE = 6         # of 256 bits: what a second round of JPEG changes


def fingerprint(picture) -> np.ndarray:
    """256 bits: a 17 by 16 grey, each pixel darker than its left neighbour or not."""
    small = cv2.resize(cv2.cvtColor(picture, cv2.COLOR_BGR2GRAY), (17, 16), interpolation=cv2.INTER_AREA).astype(int)
    return np.where((small[:, 1:] > small[:, :-1]).ravel(), 1, -1).astype(np.int8)


def _read(job):
    """One picture at the size it is trained at, its fingerprint and its boxes in our classes."""
    path, names, classes, size = job
    if names is None:                                # an exam picture: only what it looks like
        cv2.setNumThreads(1)
        frame = cv2.imread(str(path))
        return None if frame is None else fingerprint(frame)
    cv2.setNumThreads(1)
    frame = cv2.imread(str(path))
    if frame is None:
        return None
    rows, round_several = [], False
    for c, *b in boxes(label_of(path)):
        name = names[c] if c < len(names) else 'leave'
        if name == 'leave':
            return None                              # a prop left without a box would be taught as background
        round_several |= name == 'drums'
        x0, y0, x1, y1 = np.clip(b, 0.0, 1.0)
        if name in classes and x1 > x0 and y1 > y0:
            rows.append(f'{classes.index(name)} {(x0 + x1) / 2:.6f} {(y0 + y1) / 2:.6f} {x1 - x0:.6f} {y1 - y0:.6f}')
    if round_several and not any(r.split()[0] == str(classes.index('drum')) for r in rows):
        return None
    k = size / max(frame.shape[:2])
    if k < 1.0:
        frame = cv2.resize(frame, None, fx=k, fy=k, interpolation=cv2.INTER_AREA)
    return cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 93])[1].tobytes(), fingerprint(frame), rows


class Seen:
    """Fingerprints kept so far; `new` says whether one is `apart` bits from them all, and keeps it.

    Kept as bits, 32 bytes each, and compared by OpenCV's own bit count. As numbers it was fifty megabytes
    read for every picture, which kept every core waiting on memory and made one pack an hour's work.
    """

    def __init__(self, apart: int, room: int):
        self.apart, self.bank, self.n = apart, np.zeros((room, 32), np.uint8), 0

    def new(self, print_) -> bool:
        bits = np.packbits(print_ > 0)[None]
        if self.n and cv2.batchDistance(bits, self.bank[:self.n], cv2.CV_32S, normType=cv2.NORM_HAMMING, K=1)[0].min() < self.apart:
            return False
        self.bank[self.n] = bits
        self.n += 1
        return True


def listed(mix) -> dict:
    """source: [(train or val, picture)], what each class number means, share."""
    from library_root import library
    out = {}
    for name, s in mix['sources'].items():
        root = pathlib.Path(library(*s['library'].split('/'))) if 'library' in s else DATA / s['at']
        order = s.get('order')
        if order is None:
            order = yaml.safe_load((root / 'data.yaml').read_text())['names']
            order = order if isinstance(order, list) else [order[k] for k in sorted(order)]
        wrong = set(s['names'].values()) - set(mix['classes']) - {'ignore', 'leave', 'drums'}
        if wrong or set(s['names']) - set(order):
            raise SystemExit(f'{name}: no such class: {wrong or set(s["names"]) - set(order)}')
        found = [p for p in pictures(root) if label_of(p).exists()]
        if not found:
            print(f'WARNING: {name}: no labelled pictures in {root}')
        # One in twenty is for watching the training, not for judging it.
        out[name] = [('val' if k % 20 == 0 else 'train', p) for k, p in enumerate(found)], [s['names'].get(n, 'leave') for n in order], s.get('share')
    return out


def with_day(sources: dict, folder: pathlib.Path, classes, times=2) -> dict:
    """The day's own pictures, all of them, and `times` as many of every other pool, so those are not forgotten."""
    names = yaml.safe_load((folder / 'data.yaml').read_text())['names']
    names = names if isinstance(names, list) else [names[k] for k in sorted(names)]
    found = [('val' if k % 20 == 0 else 'train', p) for k, p in enumerate(p for p in pictures(folder / 'images') if label_of(p).exists())]
    k = min(1.0, times * len(found) / max(1, sum(len(f) for f, _, _ in sources.values())))
    rest = {n: (random.Random(1).sample(f, max(1, round(len(f) * k))), c, s) for n, (f, c, s) in sources.items() if f}
    return {'day': (found, [n if n in classes else 'ignore' for n in names], None), **rest}


def exams() -> list:
    from exam import pictures_of
    return [p for s in yaml.safe_load((HERE / 'sets.yaml').read_text())['judged'].values() for _, p in pictures_of(s)]


def pack(mix: dict, out: pathlib.Path, size: int, apart: int, workers: int, sources=None, judged=()) -> dict:
    out = pathlib.Path(out)
    if out.exists() and any(out.iterdir()):
        raise SystemExit(f'{out} is not empty')
    for part in ('train', 'val'):
        for kind in ('images', 'labels'):
            (out / kind / part).mkdir(parents=True)
    sources = sources or listed(mix)
    judged = list(judged)
    seen = Seen(apart, len(judged) + sum(len(f) for f, _, _ in sources.values()))
    report, total = {}, 0
    # Fresh processes: a forked one inherits OpenCV's threads locked, and waits for ever.
    with multiprocessing.get_context('spawn').Pool(workers) as pool:
        for print_ in pool.imap(_read, ((p, None, None, None) for p in judged), chunksize=16):
            if print_ is not None:
                seen.new(print_)
        print(f'{seen.n} exam pictures nothing may look like', flush=True)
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
            named = set(names)
            said = mix.get('sources', {}).get(name, {})
            absent = [] if said.get('complete') else sorted((set(mix['classes']) - named) | set(said.get('missing', ())))
            report[name] = dict(had=len(found), kept=kept, absent=absent, near_copies=near, props=dict(props))
            print(f'{name}: {kept} of {len(found)}, {near} near-copies left out; {dict(props)}', flush=True)
    (out / 'data.yaml').write_text('train: images/train\nval: images/val\nnames:\n' + ''.join(
        f'  {i}: {c}\n' for i, c in enumerate(mix['classes'])))
    (out / 'pack.json').write_text(json.dumps(dict(size=size, apart=apart, sources=report), indent=1))
    return report


def _print_of(job):
    """The fingerprint a picture had when it was packed at `size`."""
    path, size = job
    cv2.setNumThreads(1)
    frame = cv2.imread(str(path))
    if frame is None:
        return None
    k = size / max(frame.shape[:2])
    return np.packbits(fingerprint(cv2.resize(frame, None, fx=k, fy=k, interpolation=cv2.INTER_AREA) if k < 1.0 else frame) > 0)


def _bigger(job):
    path, out, size = job
    cv2.setNumThreads(1)
    frame = cv2.imread(str(path))
    k = size / max(frame.shape[:2])
    if k < 1.0:
        frame = cv2.resize(frame, None, fx=k, fy=k, interpolation=cv2.INTER_AREA)
    cv2.imwrite(str(out), frame, [cv2.IMWRITE_JPEG_QUALITY, 92])
    return max(frame.shape[:2])


def again(like: pathlib.Path, out: pathlib.Path, size: int, workers: int, sources=None) -> dict:
    """`like` once more with its pictures bigger, and the labels it has now: what was filled in and taken out since it was
    packed stays so. A picture is found again by what it looks like, not by its number."""
    was = json.loads((like / 'pack.json').read_text())['size']
    mix = yaml.safe_load((HERE / 'mix.yaml').read_text())
    sources = sources or listed(mix)
    for part in ('train', 'val'):
        (out / 'images' / part).mkdir(parents=True)
    shutil.copytree(like / 'labels', out / 'labels', ignore=shutil.ignore_patterns('*.cache'))
    report = {}
    with multiprocessing.get_context('spawn').Pool(workers) as pool:
        for name, (found, _, _) in sources.items():
            mine = [p for part in ('train', 'val') for p in sorted((like / 'images' / part).glob(f'{name}_[0-9][0-9][0-9][0-9][0-9][0-9].jpg'))]
            if not mine:
                continue
            paths = [p for _, p in found]
            theirs = pool.map(_print_of, [(p, was) for p in paths], 16)
            paths, bank = zip(*[(p, b) for p, b in zip(paths, theirs) if b is not None])
            bank, jobs, small = np.array(bank), [], 0
            for p, b in zip(mine, pool.map(_print_of, [(p, was) for p in mine], 16)):
                d, k = cv2.batchDistance(b[None], bank, cv2.CV_32S, normType=cv2.NORM_HAMMING, K=1)
                to = out / 'images' / p.parent.name / p.name
                if d[0, 0] <= SAME_PICTURE:
                    jobs.append((paths[int(k[0, 0])], to, size))
                else:
                    small += 1
                    shutil.copy(p, to)
            sizes = pool.map(_bigger, jobs, 16)
            report[name] = dict(kept=len(mine), found_again=len(jobs), left_small=small, px=int(np.median(sizes)) if sizes else was)
            print(name, report[name], flush=True)
    shutil.copy(like / 'data.yaml', out / 'data.yaml')
    (out / 'pack.json').write_text(json.dumps(dict(size=size, like=str(like), sources=report), indent=1))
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
        third = cv2.resize((rng.random((9, 12, 3)) * 255).astype(np.uint8), (1200, 900), interpolation=cv2.INTER_CUBIC)
        cv2.imwrite(str(td / 'exam.jpg'), third)                                        # and a copy of an exam picture
        cv2.imwrite(str(td / 'a/images/4.jpg'), cv2.GaussianBlur(third, (5, 5), 0))
        (td / 'a/labels/4.txt').write_text('1 .5 .5 .2 .2\n')
        found = [('train', p) for p in pictures(td / 'a')]
        got = pack(dict(classes=['gate', 'flare_red']), td / 'out', 640, 28, 1,
                   {'a': (found, ['gate', 'flare_red', 'leave'], None)}, judged=[td / 'exam.jpg'])['a']
        frame = cv2.imread(str(next((td / 'out/images/train').iterdir())))
        rows = next((td / 'out/labels/train').iterdir()).read_text().splitlines()
        good = (got['kept'], got['near_copies'], frame.shape[1]) == (2, 2, 640) and rows == [
            '1 0.500000 0.500000 0.200000 0.200000', '0 0.200000 0.300000 0.200000 0.400000']
        label = next((td / 'out/labels/train').iterdir())
        label.write_text('0 .5 .5 .1 .1\n')                                             # put right since it was packed
        more = again(td / 'out', td / 'big', 1200, 1, {'a': (found, [], None)})['a']
        wide = [cv2.imread(str(p)).shape[1] for p in (td / 'big/images/train').iterdir()]
        good = good and more == dict(kept=2, found_again=2, left_small=0, px=1200) and wide == [1200, 1200] and (
            td / 'big/labels/train' / label.name).read_text() == label.read_text()
    print('self-test', 'ok' if good else f'FAIL {got}')
    return 0 if good else 1


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--out')
    ap.add_argument('--mix', default=str(HERE / 'mix.yaml'))
    ap.add_argument('--day', type=pathlib.Path, help='a folder label.py made: all of it, and twice as many of the other pools')
    ap.add_argument('--size', type=int, default=640, help='the longer side, in pixels')
    ap.add_argument('--apart', type=int, default=28, help='fingerprint bits two pictures must differ by, of 256')
    ap.add_argument('--workers', type=int, default=4)
    ap.add_argument('--like', type=pathlib.Path, help='a set to make once more at --size, with the labels it has now')
    ap.add_argument('--self-test', action='store_true')
    a = ap.parse_args()
    if a.self_test:
        return self_test()
    if not a.out:
        ap.error('--out is needed')
    if a.like:
        again(a.like.expanduser(), pathlib.Path(a.out).expanduser(), a.size, a.workers)
        return 0
    mix = yaml.safe_load(pathlib.Path(a.mix).read_text())
    sources = listed(mix)
    if a.day:
        sources = with_day(sources, a.day.expanduser(), mix['classes'])
    pack(mix, pathlib.Path(a.out).expanduser(), a.size, a.apart, a.workers, sources, judged=exams())
    return 0


if __name__ == '__main__':
    sys.exit(main())
