#!/usr/bin/env python3
"""Hold one pool out: does a detector work in water it has never seen?

Why this exists. Every detector here scores near 0.98-0.995 mAP50 on a random
split, and on a random split the test frames are near-copies of training
frames from the same run. That measures memory. The question a competition
asks is whether the model finds the props in a pool it was not trained in,
and that needs a split by SOURCE: train on every pool but one, test on the
one held out. (Research report "YOLO on Hailo 8 model pipeline", item 1.)

What it builds. From several YOLO datasets (other teams' labelled pools, our
archive), one dataset with:

  * one coarse class set, by keyword, because every team names the props its
    own way ('Red pail', 'red_tub', 'Blue Bucket', 'ember-biru' are one prop).
    `--classes coarse` keeps colour out of the class; `--classes fine` keeps
    it in (flare_red, drum_blue, ...) where the team's own name says it, and
    leaves out a frame whose prop names no colour. Nothing in the stack reads
    colour from a coarse box yet: which of the two to ship is the colour A/B
    (tools/studies/colour_ab.py). Classes nothing maps are dropped, not guessed;
  * each team's own split, as the team published it: never re-split, capped
    or shuffled. train = the other sources' train splits, val = their valid
    splits, test = the held-out source's own test split (its train and valid
    are left out entirely). Each other source's own test split is written as
    `tests/<source>.txt`, so the same model is also scored in-pool on splits
    nobody here chose;
  * no held-out image in train under another name. Teams fork each other's
    datasets, so the same frame can sit in two sources. Every training image
    whose 64-bit difference hash is within `--hamming` bits of a held-out one
    is dropped and counted. Without this the test leaks and reads high.

Images are symlinked, labels rewritten. The output is a `data.yaml` that
`yolo detect train` and `yolo detect val split=test` read directly.

    python3 tools/studies/pool_holdout.py --self-test
    python3 tools/studies/pool_holdout.py --holdout ntu \\
        --sources $ARATI_DATA/datasets/universe/*

Falsifier for the dedupe, in the self-test: a planted copy of a held-out
image in a training source must be found and dropped, and a different image
must not be.
"""
from __future__ import annotations

import argparse
import json
import os
import pathlib
import sys
import tempfile

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))  # tools/

# Coarse class by keyword, first match wins. Order matters: 'gate pole' is a
# gate's post, not a gate; 'tubs' (a group box around several tubs) is not one
# drum. A bare 'pole' IS a flare: two teams label the flare (a coloured pole on
# a weighted base) 'pole', 5 804 boxes; dropping them taught the model those
# flares were background and scored its correct boxes as false (2026-11-21,
# sheets in studies/holdout_flare/labels_*_pole.jpg). 'tiang-golf' is the pole
# of a different task and stays dropped.
COARSE = (
    ('gate pole', None), ('tiang', None),   # tiang: Indonesian for pole
    ('pole', 'flare'),
    ('tubs', None),
    ('gate', 'gate'),
    ('flare', 'flare'), ('suar', 'flare'),   # suar: Indonesian for flare
    ('pail', 'drum'), ('bucket', 'drum'), ('tub', 'drum'), ('drum', 'drum'),
    ('ember', 'drum'),             # Indonesian for bucket
)
CLASSES = ('gate', 'flare', 'drum')

# The fine set: colour in the class, for the arm that learns it (`--classes
# fine`). Only a label that NAMES its colour is used. A prop with no colour in
# its label ('flare', 'pole', 'suar') cannot teach one, and leaving its box in
# would teach that a red flare is background, so `rewrite` returns UNUSABLE
# for the whole frame and `build` leaves it out. Colour words include the
# Indonesian two teams use (merah, kuning, biru, oranye, hitam).
FINE_CLASSES = ('gate', 'flare_red', 'flare_yellow', 'flare_blue', 'flare_orange',
                'drum_red', 'drum_blue', 'ball')
_COLOURS = (('red', 'red'), ('merah', 'red'), ('yellow', 'yellow'), ('kuning', 'yellow'),
            ('blue', 'blue'), ('biru', 'blue'), ('orange', 'orange'),
            ('oranye', 'orange'), ('black', 'black'), ('hitam', 'black'))
UNCOLOURED = 'uncoloured'
IMG_EXT = ('.jpg', '.jpeg', '.png', '.bmp')


def coarse(name: str):
    n = str(name).strip().lower().replace('-', ' ').replace('_', ' ')
    for key, out in COARSE:
        if key in n.split() or key in n:
            return out
    return None


def fine(name: str):
    """A fine class, UNCOLOURED for a prop whose label names no colour, or
    None for a class nothing maps."""
    base = coarse(name)
    n = str(name).strip().lower().replace('-', ' ').replace('_', ' ')
    if base is None:
        return 'ball' if ('ball' in n or 'golf' in n.split()) and 'tiang' not in n else None
    if base == 'gate':
        return 'gate'
    colour = next((c for k, c in _COLOURS if k in n), None)
    if colour is None:
        return UNCOLOURED
    out = f'{base}_{colour}'
    return out if out in FINE_CLASSES else None


def dhash(path) -> int | None:
    """64-bit difference hash: 9x8 grey, each pixel brighter than its right
    neighbour. Robust to re-encoding and small resizes, which is what a
    re-uploaded fork does to a frame."""
    import cv2
    im = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
    if im is None:
        return None
    s = cv2.resize(im, (9, 8), interpolation=cv2.INTER_AREA)
    bits = (s[:, 1:] > s[:, :-1]).flatten()
    return int(np.packbits(bits).view('>u8')[0])


def _popcount(x: np.ndarray) -> np.ndarray:
    x = x.astype(np.uint64)
    c = np.zeros(x.shape, dtype=np.uint64)
    while x.any():
        c += x & np.uint64(1)
        x >>= np.uint64(1)
    return c


def near(h: int, bank: np.ndarray, bits: int) -> bool:
    if bank.size == 0:
        return False
    return bool((_popcount(bank ^ np.uint64(h)) <= bits).any())


def source_items(root: pathlib.Path, mapper=None):
    """(split, image, label path, {source class id: coarse name or None})."""
    import yaml
    y = yaml.safe_load((root / 'data.yaml').read_text())
    names = y['names']
    names = names if isinstance(names, list) else [names[k] for k in sorted(names)]
    cmap = {i: (mapper or coarse)(n) for i, n in enumerate(names)}
    out = []
    for split in ('train', 'valid', 'val', 'test'):
        idir = root / split / 'images'
        if not idir.is_dir():
            continue
        for img in sorted(idir.iterdir()):
            if img.suffix.lower() in IMG_EXT:
                out.append((split, img, root / split / 'labels' / (img.stem + '.txt')))
    return out, cmap


def as_box(row: str):
    """`(class number, [cx, cy, w, h])` of one label row, as the file spells them, or None for junk.

    Teams label with outlines as well as boxes, often in one set. An outline becomes the box round it.
    Leaving it out while its picture stays teaches that the prop is background: until 2026-12-25 that
    was 9 302 props in 5 862 of 70 779 pictures, and half of the held-out team's.
    """
    p = row.split()
    if len(p) == 5:
        return int(float(p[0])), p[1:]
    if len(p) < 7 or len(p) % 2 == 0:
        return None
    x, y = ([min(1.0, max(0.0, float(v))) for v in p[k::2]] for k in (1, 2))
    box = (min(x) + max(x)) / 2, (min(y) + max(y)) / 2, max(x) - min(x), max(y) - min(y)
    return int(float(p[0])), [f'{v:.6g}' for v in box]


def rewrite(label: pathlib.Path, cmap: dict, classes=CLASSES):
    """YOLO lines in `classes`, or None when a box names no colour the fine
    set needs (the frame cannot be used, see FINE_CLASSES)."""
    lines = []
    if label.exists():
        for line in label.read_text().splitlines():
            row = as_box(line)
            if row is None:
                continue
            c = cmap.get(row[0])
            if c == UNCOLOURED:
                return None
            if c is not None:
                lines.append(' '.join([str(classes.index(c)), *row[1]]))
    return lines


def build(sources, holdout: str, out: pathlib.Path, hamming: int = 4,
          classes: str = 'coarse') -> dict:
    names = FINE_CLASSES if classes == 'fine' else CLASSES
    mapper = fine if classes == 'fine' else coarse

    def lab(path, cmap):
        return rewrite(path, cmap, names)
    sources = [pathlib.Path(s) for s in sources]
    held = [s for s in sources if holdout in s.name]
    if len(held) != 1:
        raise SystemExit(f'--holdout {holdout!r} matches {[s.name for s in held]}; need one')
    held = held[0]
    out = pathlib.Path(out)
    if out.exists() and any(out.iterdir()):
        raise FileExistsError(
            f'{out} is not empty; choose a new --out directory. Reusing a '
            'split would retain samples and labels excluded by this build.')
    for sub in ('train', 'val', 'test', 'own_test'):
        (out / sub / 'images').mkdir(parents=True, exist_ok=True)
        (out / sub / 'labels').mkdir(parents=True, exist_ok=True)
    report = {'holdout': held.name, 'classes': list(names), 'sources': {},
              'dropped_as_holdout_copies': 0, 'dropped_uncoloured': 0}

    (out / 'tests').mkdir(exist_ok=True)

    def place(sub, img, lines, tag):
        name = f'{tag}__{img.name}'
        dst = out / sub / 'images' / name
        if not dst.exists():
            os.symlink(img.resolve(), dst)
        (out / sub / 'labels' / (pathlib.Path(name).stem + '.txt')).write_text(
            '\n'.join(lines) + ('\n' if lines else ''))
        return dst

    items, cmap = source_items(held, mapper)
    test = [i for i in items if i[0] == 'test']
    if not test:
        raise SystemExit(f'{held.name} publishes no test split; hold out a source that does')
    bank = []
    for _, img, lp in test:
        lines = lab(lp, cmap)
        h = dhash(img)        # hashed even when unusable: its copies stay out of train
        if h is not None:
            bank.append(h)
        if lines is None:
            report['dropped_uncoloured'] += 1
            continue
        place('test', img, lines, held.name)
        h = None
        if h is not None:
            bank.append(h)
    bank = np.array(bank, dtype=np.uint64)
    report['sources'][held.name] = {'test': len(test), 'left_out': len(items) - len(test),
                                    'map': {str(k): v for k, v in cmap.items()}}

    for src in sources:
        if src == held:
            continue
        items, cmap = source_items(src, mapper)
        kept: dict = {'train': 0, 'val': 0, 'test': 0, 'dropped': 0, 'uncoloured': 0}
        own_test = []
        for split, img, lp in items:
            sub = {'train': 'train', 'valid': 'val', 'val': 'val', 'test': 'test'}[split]
            h = dhash(img)
            if h is not None and near(h, bank, hamming):
                kept['dropped'] += 1
                continue
            lines = lab(lp, cmap)
            if lines is None:
                kept['uncoloured'] += 1
                continue
            if sub == 'test':      # scored in-pool, never trained on
                own_test.append(str(place('own_test', img, lines, src.name)))
            else:
                place(sub, img, lines, src.name)
            kept[sub] += 1
        if own_test:
            (out / 'tests' / f'{src.name}.txt').write_text('\n'.join(own_test) + '\n')
        report['dropped_as_holdout_copies'] += kept['dropped']
        report['dropped_uncoloured'] += kept['uncoloured']
        kept['map'] = {str(k): v for k, v in cmap.items()}
        report['sources'][src.name] = kept

    (out / 'data.yaml').write_text(
        f'path: {out}\ntrain: train/images\nval: val/images\ntest: test/images\n'
        'names:\n' + ''.join(f'  {i}: {c}\n' for i, c in enumerate(names)))
    (out / 'holdout.json').write_text(json.dumps(report, indent=1))
    return report


def _self_test() -> int:
    import cv2
    rng = np.random.default_rng(0)
    with tempfile.TemporaryDirectory() as td:
        td = pathlib.Path(td)

        def make(name, names, frames):
            for split in ('train', 'valid', 'test'):
                (td / name / split / 'images').mkdir(parents=True)
                (td / name / split / 'labels').mkdir(parents=True)
            (td / name / 'data.yaml').write_text(
                'names: [' + ', '.join(repr(n) for n in names) + ']\n')
            for i, (split, im, lab) in enumerate(frames):
                cv2.imwrite(str(td / name / split / 'images' / f'f{i}.jpg'), im)
                (td / name / split / 'labels' / f'f{i}.txt').write_text(lab)

        def img():
            return (rng.random((64, 96, 3)) * 255).astype(np.uint8)

        held_frame = img()
        make('team_a', ['Gate', 'Red pail', 'Cloth'],
             [('test', held_frame, '0 .5 .5 .2 .2\n1 .3 .3 .1 .1\n2 .1 .1 .1 .1\n'),
              ('train', img(), '0 .5 .5 .1 .1\n')])
        copy = cv2.resize(cv2.resize(held_frame, (80, 54)), (96, 64))  # a re-encoded fork
        make('team_b', ['gate pole', 'flare', 'blue_tub', 'tubs'],
             [('train', copy, '1 .5 .5 .1 .1\n'),
              ('train', img(), '0 .5 .5 .1 .1\n1 .2 .2 .1 .1\n2 .7 .7 .1 .1\n3 .5 .5 .9 .9\n'),
              ('valid', img(), '2 .4 .4 .1 .1\n'),
              ('test', img(), '1 .4 .4 .1 .1\n')])
        rep = build([td / 'team_a', td / 'team_b'], 'team_a', td / 'out')
        ok = True

        def check(cond, what):
            nonlocal ok
            print(('ok   ' if cond else 'FAIL ') + what)
            ok &= bool(cond)

        check(rep['dropped_as_holdout_copies'] == 1, 'the re-encoded copy of a held-out frame is dropped')
        check(rep['sources']['team_b']['train'] == 1, 'the other training frame is kept')
        check(rep['sources']['team_a'] ['left_out'] == 1 and rep['sources']['team_b']['test'] == 1
              and not any('team_a' in f.name for f in (td / 'out/train/images').iterdir())
              and (td / 'out/tests/team_b.txt').exists(),
              "the held-out team's train split stays out; the other team's test split is kept apart")
        test_lab = (td / 'out/test/labels/team_a__f0.txt').read_text().split('\n')
        check(test_lab[:2] == ['0 .5 .5 .2 .2', '2 .3 .3 .1 .1'] and len([x for x in test_lab if x]) == 2,
              'Gate -> gate, Red pail -> drum, Cloth dropped')
        tr = (td / 'out/train/labels').glob('*.txt')
        lab = next(iter(tr)).read_text().split('\n')
        check([x for x in lab if x] == ['1 .2 .2 .1 .1', '2 .7 .7 .1 .1'],
              "'gate pole' and the 'tubs' group box dropped; flare and blue_tub kept")
        check(coarse('pole') == 'flare' and coarse('gate pole') is None,
              "a bare 'pole' is a flare; a 'gate pole' is dropped")
        check(coarse('suar') == 'flare' and coarse('tiang-golf') is None
              and coarse('ember-biru') == 'drum' and coarse('Blue Bucket') == 'drum'
              and coarse('gate-loreng') == 'gate' and coarse('golf-merah') is None,
              'other teams\' names map')
        check(fine('Red flare') == 'flare_red' and fine('suar') == UNCOLOURED
              and fine('pole') == UNCOLOURED and fine('bluedrum') == 'drum_blue'
              and fine('Blue Bucket') == 'drum_blue' and fine('red_tub') == 'drum_red'
              and fine('ember-biru') == 'drum_blue' and fine('ember-hitam') is None
              and fine('golf-merah') == 'ball' and fine('Ball') == 'ball'
              and fine('tiang-golf') is None and fine('GATE') == 'gate'
              and fine('Cloth') is None,
              'fine names: colour named or the frame is unusable; black drums and golf poles dropped')
        outline = td / 'outline.txt'
        outline.write_text('0 .1 .2 .5 .2 .5 .8 .1 .8\n1 .1 .1 .2 .1 .2\n')
        check(rewrite(outline, {0: 'gate', 1: 'gate'}) == ['0 0.3 0.5 0.4 0.6'],
              'an outline is kept as the box round it; a row cut short is junk')
        check(rewrite(outline, {0: UNCOLOURED}, FINE_CLASSES) is None,
              'an outline that names no colour makes the frame unusable, as a box does')
        rep2 = build([td / 'team_a', td / 'team_b'], 'team_a', td / 'fine', classes='fine')
        check(rep2['sources']['team_b']['uncoloured'] == 2 and rep2['sources']['team_b']['train'] == 0
              and rep2['dropped_as_holdout_copies'] == 1,
              "fine: every team_b frame with a colourless 'flare' is left out, not trained as background")
        flab = (td / 'fine/test/labels/team_a__f0.txt').read_text().split('\n')
        check([x for x in flab if x] == ['0 .5 .5 .2 .2', '5 .3 .3 .1 .1'],
              'fine: Gate -> gate, Red pail -> drum_red')
        print('self-test', 'PASSED' if ok else 'FAILED')
        return 0 if ok else 1


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--sources', nargs='+')
    ap.add_argument('--holdout', help='substring naming the one source to hold out')
    ap.add_argument('--out', help='output dir (default: <data root>/holdout/<holdout>)')
    ap.add_argument('--hamming', type=int, default=4)
    ap.add_argument('--classes', choices=('coarse', 'fine'), default='coarse',
                    help='fine: colour in the class (FINE_CLASSES)')
    ap.add_argument('--self-test', action='store_true')
    a = ap.parse_args(argv)
    if a.self_test:
        return _self_test()
    if not (a.sources and a.holdout):
        ap.error('--sources and --holdout are required')
    if a.out:
        out = pathlib.Path(a.out)
    else:
        from data_root import data_root
        out = pathlib.Path(data_root('holdout', a.holdout))
    rep = build(a.sources, a.holdout, out, hamming=a.hamming, classes=a.classes)
    print(json.dumps({k: (v if k != 'sources' else
                          {s: {x: y for x, y in d.items() if x != 'map'} for s, d in v.items()})
                      for k, v in rep.items()}, indent=1))
    print(f'data: {out / "data.yaml"}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
