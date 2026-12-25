#!/usr/bin/env python3
"""Find the props a public set shows and never marked, before a detector learns they are water.

    training/fill.py ~/arati_data/training/packs/v3 runs/v8n_v1/weights/best.pt [another.onnx ...]
    training/fill.py --self-test

A set that boxes only the blue drum teaches that the red one beside it is background. For the classes a
set leaves unmarked (it never names them, or `mix.yaml` says `missing`) each model looks at each picture:

  sure (0.60 or more, by any model)   its box is added
  in between (0.25 to 0.60)           nobody knows: the picture goes to `aside/`, and is not trained on
  nothing                             the picture stays as it is

The box of a prop already marked is never touched. `fill.json` says what was done to each set. A pack is
filled once.
"""
import argparse
import collections
import json
import pathlib
import sys
import tempfile

import cv2
import numpy as np
import yaml

from common import boxes, coarse, label_of, orange, pictures
from judge import Onnx, Torch, overlap

SURE, MAYBE = 0.60, 0.25


def ours(name: str, classes) -> str:
    """Another model's class name in this pack's words."""
    if name in classes:
        return name
    return 'flare_orange' if orange(name) else (coarse(name) or '')


def fill_one(looks, had, absent):
    """`looks` and `had` are [(class, score, box)] and [(class, box)] in pixels. (boxes to add, is it in doubt)."""
    add, doubt = [], False
    for name, score, at in sorted(looks, key=lambda x: -x[1]):
        if score < MAYBE or name not in absent:
            continue
        kind = coarse(name) or name
        if any(coarse(n) == coarse(name) and overlap(at, b, kind == 'flare') > 0.3 for n, b in [*had, *add]):
            continue                                     # that one is marked
        if score >= SURE:
            add.append((name, at))
        else:
            doubt = True
    return add, doubt


def fill(folder: pathlib.Path, models) -> dict:
    if (folder / 'fill.json').exists():
        raise SystemExit(f'{folder} was filled before')
    classes = list(yaml.safe_load((folder / 'data.yaml').read_text())['names'].values())
    absent = {k: set(v.get('absent', ())) for k, v in json.loads((folder / 'pack.json').read_text())['sources'].items()}
    report = collections.defaultdict(collections.Counter)
    (folder / 'aside').mkdir(exist_ok=True)
    for path in pictures(folder / 'images'):
        source = path.stem.rsplit('_', 1)[0]
        if not absent.get(source):
            continue
        frame, label = cv2.imread(str(path)), label_of(path)
        size = np.array([frame.shape[1], frame.shape[0]] * 2)
        had = [(classes[c], np.array(b) * size) for c, *b in boxes(label)]
        looks = [(ours(n, classes), s, np.asarray(b)) for m in models for n, s, b in m(frame)]
        add, doubt = fill_one(looks, had, absent[source])
        report[source]['looked'] += 1
        if doubt:
            report[source]['aside'] += 1
            path.rename(folder / 'aside' / path.name)
            label.rename(folder / 'aside' / label.name)
        elif add:
            report[source]['filled'] += 1
            with open(label, 'a') as f:
                for name, at in add:
                    report[source][name] += 1
                    x0, y0, x1, y1 = np.clip(at / size, 0, 1)
                    f.write(f'{classes.index(name)} {(x0 + x1) / 2:.6f} {(y0 + y1) / 2:.6f} {x1 - x0:.6f} {y1 - y0:.6f}\n')
    out = {k: dict(v) for k, v in report.items()}
    (folder / 'fill.json').write_text(json.dumps(out, indent=1))
    return out


def self_test() -> int:
    """Three pictures of a set that never marks drums: a sure drum, a doubtful one, and one marked already."""
    with tempfile.TemporaryDirectory() as td:
        td = pathlib.Path(td)
        for k in ('images', 'labels'):
            (td / k / 'train').mkdir(parents=True)
        for k, (shade, rows) in enumerate(((50, '0 .2 .2 .1 .1\n'), (100, ''), (150, '1 .5 .5 .2 .2\n'))):
            cv2.imwrite(str(td / f'images/train/a_{k:06d}.jpg'), np.full((100, 100, 3), shade, np.uint8))
            (td / f'labels/train/a_{k:06d}.txt').write_text(rows)
        (td / 'data.yaml').write_text('names: {0: gate, 1: drum}\n')
        (td / 'pack.json').write_text(json.dumps(dict(sources=dict(a=dict(absent=['drum'])))))

        def model(f):
            return [('drum_red', {50: 0.9, 100: 0.4, 150: 0.9}[int(f[0, 0, 0])], np.array([40, 40, 60, 60.0])), ('gate', 0.9, np.array([80, 80, 99, 99.0]))]
        got = fill(td, [model])['a']
        texts = [(td / f'labels/train/a_{k:06d}.txt') for k in range(3)]
        good = (got == dict(looked=3, filled=1, drum=1, aside=1) and texts[0].read_text().splitlines()[1] == '1 0.500000 0.500000 0.200000 0.200000'
                and not texts[1].exists() and texts[2].read_text().count('\n') == 1)
    print('self-test', 'ok' if good else f'FAIL {got}')
    return 0 if good else 1


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('pack', nargs='?', type=pathlib.Path)
    ap.add_argument('models', nargs='*')
    ap.add_argument('--self-test', action='store_true')
    a = ap.parse_args()
    if a.self_test:
        return self_test()
    if not a.pack or not a.models:
        ap.error('name a pack and at least one model')
    for name, v in fill(a.pack.expanduser(), [Onnx(m) if m.endswith('.onnx') else Torch(m, 640) for m in a.models]).items():
        print(name, v)
    return 0


if __name__ == '__main__':
    sys.exit(main())
