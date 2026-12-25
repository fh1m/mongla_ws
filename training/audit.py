#!/usr/bin/env python3
"""Where do unrelated models and the exam's labels disagree, and who is right? A person says, once for each place.

    training/audit.py MODEL MODEL ...            the open questions, as numbered sheets (--sealed for the sealed sets)
    training/audit.py --say 12=yes 13=no 14-20=no 21=out        your answers; `exam.py --freeze` then takes them in
    training/audit.py --left | --self-test

Three kinds of question:
  is it one?     two models see a prop where no label is: `yes` adds the label
  is it there?   no model sees anything where a label is: `no` takes the label away; a hard one stays, which is what an exam is for
  is it this?    a label calls it something else than the models do: `yes` renames it
`out` takes the whole picture away: its labels are of another moment.
Ask models of different teams: a question only our own model can raise is an exam that slowly learns to agree with us.
"""
import argparse
import json
import pathlib
import sys

import cv2
import numpy as np

from common import KINDS, RUNS, coarse, label_of  # noqa: F401
from judge import answers, overlap

BOOK = RUNS / 'exams' / 'audit.json'
SURE, FAINT = 0.4, 0.12


def short(path) -> str:
    """The same on every computer."""
    return '/'.join(pathlib.Path(path).parts[-4:])


def questions(rows, truth) -> list:
    """`rows`: what each model says of one picture, `[[name, score, x0, y0, x1, y1]]`; boxes in shares."""
    out, heard = [], []
    for m, said in enumerate(rows):
        for name, s, *b in said:
            kind = coarse(name)
            if not kind:
                continue
            for h in heard:
                if h['kind'] == kind and overlap(h['box'], b, kind == 'flare') > .4:
                    h['by'][m] = max(h['by'].get(m, 0), s)
                    if s > h['score']:
                        h.update(score=s, box=b, name=name)
                    break
            else:
                heard.append(dict(kind=kind, box=b, by={m: s}, score=s, name=name))
    used = set()
    for h in sorted(heard, key=lambda h: -h['score']):
        near = [(overlap(h['box'], b, h['kind'] == 'flare'), k) for k, (n, b) in enumerate(truth) if coarse(n)]
        same = [(o, k) for o, k in near if coarse(truth[k][0]) == h['kind']]
        best = max(same, default=(0, None))
        if best[0] >= .5:
            used.add(best[1])
            continue
        other = max(((o, k) for o, k in near if coarse(truth[k][0]) != h['kind']), default=(0, None))
        voices = sum(s >= SURE for s in h['by'].values())
        if other[0] >= .6 and voices >= 1 and h['kind'] != 'gate' and coarse(truth[other[1]][0]) != 'gate':
            out.append(dict(ask='is it this?', name=h['kind'], was=truth[other[1]][0], box=list(truth[other[1]][1]), voices=voices))
            used.add(other[1])
        elif voices >= 2 or h['score'] >= .75:
            out.append(dict(ask='is it one?', name=h['kind'], box=h['box'], voices=voices))
    for k, (n, b) in enumerate(truth):
        if coarse(n) and k not in used and not any(h['kind'] == coarse(n) and h['score'] >= FAINT and overlap(h['box'], b, coarse(n) == 'flare') >= .3 for h in heard):
            out.append(dict(ask='is it there?', name=n, box=list(b), voices=0))
    return out


def ask(models, sealed) -> list:
    from exam import load
    _, pools = load(sealed)
    kept = [answers(m, 640, sealed) for m in models]
    book = json.loads(BOOK.read_text()) if BOOK.exists() else []
    known = {(q['set'], q['at'], q['ask'], tuple(round(v, 2) for v in q['box'])) for q in book}
    for where, pool in pools.items():
        for k, (path, truth, _) in enumerate(pool):
            for q in questions([m['boxes'][where][k] for m in kept], truth):
                q.update(set=where, at=short(path), file=str(path), sealed=sealed)
                if (where, q['at'], q['ask'], tuple(round(v, 2) for v in q['box'])) not in known:
                    book.append(q)
    for n, q in enumerate(book):
        q['n'] = n
    BOOK.parent.mkdir(parents=True, exist_ok=True)
    BOOK.write_text(json.dumps(book))
    return book


def crop(q, side=300) -> np.ndarray:
    """The place and as much again around it, the box drawn thin, its number and question above."""
    f = cv2.imread(q['file'])
    h, w = f.shape[:2]
    x0, y0, x1, y1 = (np.array(q['box']) * [w, h, w, h])
    half = max(x1 - x0, y1 - y0, .12 * w) * .95
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
    k = side / (2 * half)
    m = np.array([[k, 0, side / 2 - k * cx], [0, k, side / 2 - k * cy]])
    out = cv2.warpAffine(f, m, (side, side), flags=cv2.INTER_AREA if k < 1 else cv2.INTER_CUBIC, borderValue=(60, 60, 60))
    a, b = (m @ [x0, y0, 1]).astype(int), (m @ [x1, y1, 1]).astype(int)
    cv2.rectangle(out, a.tolist(), b.tolist(), (0, 170, 255), 1)
    head = np.zeros((20, side, 3), np.uint8)
    cv2.putText(head, f'{q["n"]} {q["ask"]} {q["name"]}' + (f' (was {q["was"]})' if 'was' in q else ''), (3, 14), 0, .42, (255, 255, 255), 1, cv2.LINE_AA)
    return np.vstack([head, out])


def sheets(book, folder, across=8, down=5) -> list:
    left = [q for q in book if 'said' not in q]
    left.sort(key=lambda q: (q['ask'], q['name'], q['set'], q['n']))
    out = []
    for i in range(0, len(left), across * down):
        t = [crop(q) for q in left[i:i + across * down]]
        t += [np.zeros_like(t[0])] * (-len(t) % across)
        p = pathlib.Path(folder) / f'audit_{i // (across * down):02d}.png'
        cv2.imwrite(str(p), np.vstack([np.hstack(t[r:r + across]) for r in range(0, len(t), across)]))
        out.append(p)
    return out


def fixed(where: str, path: str, truth: list, book=None):
    """The labels of a picture after what was said of them; None when the picture is to go."""
    book = book if book is not None else (json.loads(BOOK.read_text()) if BOOK.exists() else [])
    for q in book:
        if q['set'] != where or q['at'] != path or 'said' not in q:
            continue
        def it(t, q=q):
            return max(abs(a - b) for a, b in zip(t[1:], q['box'])) < .003
        if q['said'] == 'out':
            return None
        if q['ask'] == 'is it one?' and q['said']:
            # What was there of it goes: half a gate, or one a few pictures late.
            if q['name'] == 'gate':
                truth = [t for t in truth if not (coarse(t[0]) == 'gate' and overlap(t[1:], q['box'], False) > .1)]
            truth = truth + [[q['name'], *(round(float(v), 5) for v in q['box'])]]
        elif q['ask'] == 'is it there?' and not q['said']:
            truth = [t for t in truth if not (it(t) and t[0] == q['name'])]
        elif q['ask'] == 'is it this?' and q['said']:
            truth = [[q['name'], *t[1:]] if it(t) else t for t in truth]
    return truth


def self_test() -> int:
    truth = [('gate', (.1, .1, .5, .6)), ('drum_red', (.7, .2, .72, .8)), ('drum', (.8, .8, .9, .9))]
    a = [['gate', .9, .1, .1, .5, .6], ['flare', .8, .7, .2, .72, .8], ['drum', .7, .2, .8, .3, .9]]
    b = [['gate', .9, .11, .1, .5, .6], ['drum', .6, .2, .8, .3, .9]]
    got = questions([a, b], truth)
    asked = sorted((q['ask'], q['name']) for q in got)
    want = [('is it one?', 'drum'), ('is it there?', 'drum'), ('is it this?', 'flare')]
    for q in got:
        q.update(set='s', at='p', said=q['ask'] != 'is it there?')
    after = sorted(t[0] for t in fixed('s', 'p', [[n, *b] for n, b in truth], got))
    half = fixed('s', 'p', [['gate', .1, .1, .3, .6]], [dict(ask='is it one?', name='gate', box=[.1, .1, .5, .6], set='s', at='p', said=True)])
    gone = fixed('s', 'p', [], [dict(ask='is it there?', name='gate', box=[0, 0, 1, 1], set='s', at='p', said='out')])
    good = asked == want and after == ['drum', 'flare', 'gate'] and half == [['gate', .1, .1, .5, .6]] and gone is None
    print('self-test', 'ok' if good else f'FAIL {asked} {after}')
    return 0 if good else 1


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('models', nargs='*')
    ap.add_argument('--sealed', action='store_true')
    ap.add_argument('--out', default='.')
    ap.add_argument('--say', nargs='+', metavar='N=yes')
    ap.add_argument('--left', action='store_true')
    ap.add_argument('--self-test', action='store_true')
    a = ap.parse_args()
    if a.self_test:
        return self_test()
    if a.say:
        book = json.loads(BOOK.read_text())
        for s in a.say:
            which, word = s.split('=')
            if word not in ('yes', 'no', 'out'):
                ap.error(f'{s}: yes, no or out')
            first, _, last = which.partition('-')
            for n in range(int(first), int(last or first) + 1):
                book[n]['said'] = 'out' if word == 'out' else word == 'yes'
        BOOK.write_text(json.dumps(book))
    book = ask(a.models, a.sealed) if a.models else json.loads(BOOK.read_text())
    print(f'{len(book)} places, {sum("said" not in q for q in book)} still to be looked at')
    if a.models or a.left:
        print('\n'.join(map(str, sheets(book, a.out))))
    return 0


if __name__ == '__main__':
    sys.exit(main())
