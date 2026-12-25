#!/usr/bin/env python3
"""Which colour is this flare or drum? A small reader that looks at the box and the water round it.

    training/hue.py crops                    # cut every coloured prop out of the split, and the unseen pool's
    training/hue.py add FOLDER ...           # and out of sets of our own that name their colours: the simulator's (arati_sim tools/score_detector.py --keep)
    training/hue.py train [--also FOLDER]    # a few minutes; judged on the unseen pool, and on FOLDER; writes hue.onnx
    training/hue.py --self-test

A detector that also names the colour has two weaknesses. It learns each colour in the few pools it saw it
in, and water changes a colour more than a pool changes a shape. And two sets in five say "flare" or "drum"
and name no colour, so they cannot teach it at all. Here the detector finds the prop and this names it.

The crop is twice the box, so the water beside the prop is in it: red at 5 m is brown, but still redder than
what is next to it. From afar the detector calls the orange flare a flare, and a gate's post too, so the reader
learns to say `none` of both: from the orange flares, and from the two posts of every gate that is labelled.

Three seeds each on the unseen pool: 0.913 of single looks right as they are, 0.906 with half of them put in
other water and light (no telling those two apart), 0.882 with all. Many real pools teach the water better.
"""
import argparse
import collections
import json
import multiprocessing
import pathlib
import sys

import cv2
import numpy as np

from common import DATA, HERE, RUNS, boxes, coarse, colour, label_of, pictures
from pack import fingerprint
from arati_vision.detection.named import COLOURS, MAY, SIDE, cut     # what the vehicle runs

POSTS_FROM = 0.12       # of the picture: a gate narrower than this has posts of a pixel or two
UNSEEN = 'muhammad-firzha-farhan-5qozw__sauvc-wnsdh__v3'


def grey(frame) -> bool:
    """A picture its publisher turned grey: it says a colour that is not in it."""
    some = frame[::8, ::8].astype(int)
    return bool((some.max(2) - some.min(2)).mean() < 4)


def _cut_all(job):
    """Every coloured prop of a picture. `names` are (kind, colour) or None by class number; `apart` from the exam's."""
    path, names, exam = job
    cv2.setNumThreads(1)
    out, frame = [], None
    for c, *b in boxes(label_of(path)):
        kind, what = (names[c] if c < len(names) else None) or (None, None)
        if what not in COLOURS:
            continue
        if frame is None:
            frame = cv2.imread(str(path))
            if frame is None or grey(frame):
                return out
            if exam is not None and ((256 - exam @ fingerprint(frame).astype(np.int32)) // 2).min() < 28:
                return out                           # a copy of a picture it will be judged on
        h, w = frame.shape[:2]
        x0, y0, x1, y1 = b[0] * w, b[1] * h, b[2] * w, b[3] * h
        if kind == 'gate':                           # its posts, a fourteenth of its width each: a detector boxes them so
            if x1 - x0 < POSTS_FROM * w or not 0.4 < (y1 - y0) / (x1 - x0) < 2.5:
                continue
            some = [(x0, y0, x0 + (x1 - x0) / 14, y1), (x1 - (x1 - x0) / 14, y0, x1, y1)]
        else:
            some = [(x0, y0, x1, y1)]
        for box in some:
            got = cut(frame, box)
            if got is not None:
                out.append((got, COLOURS.index(what), kind == 'drum', box[2] - box[0]))
    return out


def meant(names, ours) -> list:
    """(kind, colour) by class number. `ours` is the mix's map: a "red flare" that is the orange one is no red."""
    short = {'b-flare': 'blue', 'r-flare': 'red', 'y-flare': 'yellow', 'ember': 'blue', 'Blue Tu': 'blue'}
    whole = {'gate': ('gate', 'none'), 'flare_orange': ('flare', 'none')}
    return [(ours[n], short.get(n) or colour(n)) if ours.get(n) in MAY else whole.get(ours.get(n)) for n in names]


def crops(out, workers) -> None:
    """The pool it is judged on, of which only what its team did not alter; and every real set that says a colour."""
    import yaml
    from pack import exams, listed
    judged_names = yaml.safe_load((DATA / 'datasets/universe' / UNSEEN / 'data.yaml').read_text())['names']
    unseen = [p for w in ('valid', 'test') for p in pictures(DATA / 'datasets/universe' / UNSEEN / w / 'images')]
    mix = yaml.safe_load((HERE / 'mix.yaml').read_text())
    with multiprocessing.get_context('spawn').Pool(workers) as pool:
        exam = np.array([f for f in pool.imap(_print, exams(), chunksize=16) if f is not None])
        jobs = {'unseen': [(UNSEEN, p, meant(judged_names, {n: coarse(n) for n in judged_names}), None) for p in unseen], 'train': []}
        for name, (found, _, _) in listed(mix).items():
            s = mix['sources'][name]
            if s.get('complete'):
                continue                             # drawn: its colours are paint, not light through water
            order = s.get('order') or yaml.safe_load((DATA / s['at'] / 'data.yaml').read_text())['names']
            say = meant(order, s['names'])
            if any(x and x[1] in COLOURS for x in say):
                jobs['train'] += [(name, p, say, exam) for _, p in found]
        for part, todo in jobs.items():
            x, y, drum, wide, who = [], [], [], [], []
            for (name, *_), got in zip(todo, pool.imap(_cut_all, (j[1:] for j in todo), chunksize=16)):
                for a, b, c, d in got:
                    x.append(a), y.append(b), drum.append(c), wide.append(d), who.append(name)
            np.savez(out / f'{part}.npz', x=np.array(x), y=np.array(y), drum=np.array(drum), wide=np.array(wide), who=np.array(who))
            print(part, len(todo), 'pictures', len(x), 'props')
            for k, n in sorted(collections.Counter((w, 'drum' if d else 'flare', COLOURS[i]) for w, d, i in zip(who, drum, y)).items()):
                print('  ', *k, n, flush=True)


def of_folder(folder, workers) -> dict:
    """The coloured props of one YOLO set whose classes name them (`flare_red`, `drum_blue`)."""
    import yaml
    folder = pathlib.Path(folder).expanduser()
    names = yaml.safe_load((folder / 'data.yaml').read_text())['names']
    names = names if isinstance(names, list) else [names[k] for k in sorted(names)]
    say = [(n.split('_')[0], n.split('_')[1]) if n.count('_') == 1 and n.split('_')[0] in MAY and n.split('_')[1] in COLOURS
           else {'gate': ('gate', 'none'), 'flare_orange': ('flare', 'none')}.get(n) for n in names]
    with multiprocessing.get_context('spawn').Pool(workers) as pool:
        got = [g for some in pool.imap(_cut_all, ((p, say, None) for p in pictures(folder / 'images')), chunksize=16) for g in some]
    x, y, drum, wide = zip(*got)
    return dict(x=np.array(x), y=np.array(y), drum=np.array(drum), wide=np.array(wide), who=np.array([folder.name] * len(x)))


def add(root, folders, workers) -> None:
    """Those of `folders` beside what is there. Kept apart in `also.npz`, so that `crops` can be run again without them."""
    sets = [of_folder(f, workers) for f in folders]
    np.savez(root / 'also.npz', **{k: np.concatenate([s[k] for s in sets]) for k in sets[0]})
    print('added', {f'{COLOURS[i]} {"drum" if d else "flare"}': int(n) for (d, i), n in sorted(collections.Counter(
        (bool(d), int(i)) for s in sets for d, i in zip(s['drum'], s['y'])).items())})


def _print(path):
    cv2.setNumThreads(1)
    frame = cv2.imread(str(path))
    return None if frame is None else fingerprint(frame).astype(np.int32)


def net():
    import torch.nn as nn

    def step(a, b, s):
        return [nn.Conv2d(a, b, 3, s, 1, bias=False), nn.BatchNorm2d(b), nn.ReLU(True)]
    return nn.Sequential(*step(3, 24, 2), *step(24, 48, 2), *step(48, 64, 1), *step(64, 96, 2), nn.AdaptiveAvgPool2d(1), nn.Flatten(), nn.Dropout(0.3), nn.Linear(96, len(COLOURS)))


def water(x, torch):
    """`x` (n, 3, s, s) of 0..1, blue first: other water, light and camera over the whole crop."""
    n = len(x)
    r = lambda lo, hi, *s: torch.rand(n, *s, 1, 1, device=x.device) * (hi - lo) + lo      # noqa: E731
    x = x * r(0.55, 1.45, 3)                                   # each channel dimmed or lifted by itself
    haze = r(0.0, 0.45, 1)                                     # and drowned in the water's own light
    x = x * (1 - haze) + haze * x.mean((2, 3), keepdim=True)
    x = (x * r(0.6, 1.5, 1)).clamp(1e-4, 1) ** r(0.7, 1.4, 1)
    x = torch.where(r(0, 1, 1) < 0.5, x.flip(3), x)
    return (x + torch.randn_like(x) * r(0, 0.03, 1)).clamp(0, 1)


def share_right(p, y, drum):
    """Right in all, and for each colour of each kind."""
    ok, out = p == y, {}
    for d, kind in ((False, 'flare'), (True, 'drum')):
        for i, c in enumerate(COLOURS):
            at = (drum == d) & (y == i)
            if at.sum() >= 5:
                out[f'{kind}_{c}'] = (round(float(ok[at].mean()), 3), int(at.sum()))
    return round(float(ok.mean()), 4), out


def train(root, epochs, share=0.0, seed=0, name='hue', also=None) -> dict:
    """`share` of the looks are put in other water and light. `also`: a second set to be judged on, as `of_folder` gives it."""
    import torch
    torch.manual_seed(seed)
    dev = 'cuda' if torch.cuda.is_available() else 'cpu'
    a, b = (dict(np.load(root / f'{part}.npz')) for part in ('train', 'unseen'))
    if (root / 'also.npz').exists():
        more = dict(np.load(root / 'also.npz'))
        a = {k: np.concatenate([a[k], more[k]]) for k in a}
    x, y = torch.from_numpy(a['x']), torch.from_numpy(a['y'])
    # One team's thousand frames of one yellow flare say little more than its first hundred.
    _, group = np.unique([f'{w} {d} {i}' for w, d, i in zip(a['who'], a['drum'], a['y'])], return_inverse=True)
    weight = torch.from_numpy(1.0 / np.bincount(group)[group] ** 0.5)
    model = net().to(dev)
    steps = epochs * (len(y) // 512)
    opt = torch.optim.AdamW(model.parameters(), 3e-3, weight_decay=0.02)
    plan = torch.optim.lr_scheduler.OneCycleLR(opt, 3e-3, total_steps=steps)
    may = torch.tensor([MAY['flare'], MAY['drum']], device=dev).bool()

    def told(z, drum):
        return z.masked_fill(~may[torch.as_tensor(drum, device=dev).long()], -1e4)

    def test(d):
        model.eval()
        with torch.no_grad():
            p = torch.cat([told(model(torch.from_numpy(d['x'][k:k + 4096]).to(dev).permute(0, 3, 1, 2) / 255.0), d['drum'][k:k + 4096]) for k in range(0, len(d['y']), 4096)])
        model.train()
        s = p.softmax(1)
        return s.argmax(1).cpu().numpy(), s.max(1).values.cpu().numpy()
    for k in range(steps):
        at = torch.multinomial(weight, 512, replacement=True)
        z = x[at].to(dev).permute(0, 3, 1, 2) / 255.0
        z = torch.where(torch.rand(len(z), 1, 1, 1, device=dev) < share, water(z, torch), z)
        loss = torch.nn.functional.cross_entropy(told(model(z), a['drum'][at.numpy()]), y[at].to(dev))
        opt.zero_grad()
        loss.backward()
        opt.step()
        plan.step()
        if (k + 1) % (steps // 5) == 0:
            print(k + 1, round(float(loss), 3), 'unseen pool', share_right(test(b)[0], b['y'], b['drum'])[0], flush=True)
    p, s = test(b)
    got = dict(unseen=share_right(p, b['y'], b['drum']), sure={})
    for bar in (0.5, 0.7, 0.9):
        got['sure'][bar] = (round(float((s >= bar).mean()), 3), round(float((p == b['y'])[s >= bar].mean()), 4))
    if also is not None:
        got['also'] = share_right(test(also)[0], also['y'], also['drum'])
    out = root / f'{name}.onnx'
    (root / (out.stem + '.json')).write_text(json.dumps(got, indent=1))
    print(json.dumps(got), flush=True)
    torch.save(model.cpu().state_dict(), out.with_suffix('.pt'))
    export(out)
    return got


def export(out) -> None:
    """`hue.onnx` from the `hue.pt` beside it."""
    import torch
    model = net().eval()
    model.load_state_dict(torch.load(out.with_suffix('.pt'), map_location='cpu', weights_only=True))
    torch.onnx.export(model, torch.zeros(1, 3, SIDE, SIDE), str(out), input_names=['crop'], output_names=['colour'],
                      dynamic_axes={'crop': {0: 'n'}, 'colour': {0: 'n'}}, dynamo=False)


def self_test() -> int:
    """The crop holds the prop in its middle and water at its sides, wherever and however big the prop is."""
    ok = True
    for box in ((300, 100, 306, 400), (0, 50, 40, 90), (500, 10, 1100, 700), (1270, 300, 1280, 600)):
        frame = np.full((720, 1280, 3), (200, 120, 40), np.uint8)
        frame[box[1]:box[3], box[0]:box[2]] = (30, 30, 220)
        got = cut(frame, box).astype(int)
        mid, side = got[SIDE // 2, SIDE // 2], got[SIDE // 2, 2 if box[0] else -3]
        ok &= bool(np.abs(mid - (30, 30, 220)).max() < 12 and np.abs(side - (200, 120, 40)).max() < 12)
    ok &= grey(np.full((80, 80, 3), 90, np.uint8)) and not grey(np.full((80, 80, 3), (120, 90, 40), np.uint8))
    ok &= cut(np.zeros((100, 100, 3), np.uint8), (400, 0, 420, 50)) is None
    ok &= share_right(np.array([0, 1]), np.array([0, 0]), np.array([False, False]))[0] == 0.5
    print('self-test', 'ok' if ok else 'FAIL')
    return 0 if ok else 1


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('do', nargs='?', choices=('crops', 'add', 'train', 'export'))
    ap.add_argument('folders', nargs='*', help='add: YOLO sets whose classes name the colours')
    ap.add_argument('--also', help='train: a set to be judged on as well, and not learnt from')
    ap.add_argument('--at', default=str(RUNS / 'hue'))
    ap.add_argument('--workers', type=int, default=4)
    ap.add_argument('--epochs', type=int, default=12)
    ap.add_argument('--water', type=float, default=0.0, metavar='SHARE',
                    help='of the looks put in other water and light; it was no help once many pools were in the set')
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--name', default='hue')
    ap.add_argument('--self-test', action='store_true')
    a = ap.parse_args()
    if a.self_test:
        return self_test()
    root = pathlib.Path(a.at).expanduser()
    root.mkdir(parents=True, exist_ok=True)
    if a.do == 'crops':
        crops(root, a.workers)
    elif a.do == 'train':
        train(root, a.epochs, a.water, a.seed, a.name, of_folder(a.also, a.workers) if a.also else None)
    elif a.do == 'add':
        add(root, a.folders, a.workers)
    elif a.do == 'export':                                  # where the training machine has no `onnx`
        export(root / f'{a.name}.onnx')
    else:
        ap.error('crops, add, train or export')
    return 0


if __name__ == '__main__':
    sys.exit(main())
