#!/usr/bin/env python3
"""The exam: real pictures no model of ours learns from, counted by scene, and frozen.

    training/exam.py                 what is in it, and whether it is still the one that was frozen
    training/exam.py --freeze        after a set or a label was put right: every model is then to be scored again
    training/exam.py --self-test

A film gives a thousand pictures of one moment. Fifty-eight of our "practice_2026" were one scene, and Mirpur's three
hundred were twenty-two: a model could gain by luck on two scenes what looked like progress over hundreds of pictures. So pictures that
look alike are one scene, a scene gives at most `PER_SCENE` of them, and `judge.py` draws scenes, not pictures, when it says
how sure a score is.

Its fingerprint is in `exam.lock`, in git. Scores carry it, and scores of two exams are never set side by side.
Sets marked `sealed` in sets.yaml are for a model that is about to go on the vehicle, and every opening is written down: a test
looked at after every trial is one more thing to fit.
"""
import argparse
import hashlib
import json
import pathlib
import random
import re
import sys

import cv2
import numpy as np
import yaml

from common import DATA, HERE, RUNS, boxes, label_of, pictures

LOCK = HERE / 'exam.lock'
SAME_SCENE = 45          # bits of 256: at 28 one slow film is still many scenes, at 75 a whole pool is one
PER_SCENE, PER_SET = 3, 240


def pictures_of(s) -> list:
    """`(where, picture)`: `where` is its address without this computer's folders."""
    from library_root import library
    root = pathlib.Path(DATA / s['at'] if 'at' in s else library(*s['library'].split('/')))
    return [(str(p.relative_to(root)), p) for w in s.get('within', ['.']) for p in pictures(root / w)
            if not any(re.search(q, str(p.relative_to(root))) for q in s.get('without', []))]


def scenes(prints: np.ndarray, apart: int = SAME_SCENE) -> list:
    """The scene of each picture: those a chain of look-alikes joins are one."""
    n = len(prints)
    group = list(range(n))

    def top(i):
        while group[i] != i:
            group[i] = group[group[i]]
            i = group[i]
        return i
    prints = prints.astype(np.int32)
    for i in range(n):
        for j in np.nonzero((256 - prints[i] @ prints[:i].T) // 2 < apart)[0] if i else ():
            group[top(i)] = top(int(j))
    names = {}
    return [names.setdefault(top(i), len(names)) for i in range(n)]


def build() -> dict:
    """set: {sealed, rows: [{at, scene, truth: [[name, x0, y0, x1, y1]]}]}."""
    from audit import fixed, short
    from pack import fingerprint
    out = {}
    for name, s in yaml.safe_load((HERE / 'sets.yaml').read_text())['judged'].items():
        found = [(at, p) for at, p in pictures_of(s) if not s['names'] or label_of(p).exists()]
        random.Random(1).shuffle(found)
        found = found[:1500]
        read = [(at, p, cv2.imread(str(p), cv2.IMREAD_REDUCED_COLOR_2)) for at, p in found]
        read = [r for r in read if r[2] is not None]
        if not read:
            raise SystemExit(f'{name}: no pictures')
        which = scenes(np.array([fingerprint(f) for _, _, f in read]))
        rows, had = [], {}
        for (at, p, _), k in zip(read, which):
            truth = [[s['names'][c], *(round(float(v), 5) for v in b)] for c, *b in boxes(label_of(p)) if c < len(s['names']) and s['names'][c]]
            truth = fixed(name, short(p), truth)
            if truth is None or had.get(k, 0) >= PER_SCENE:
                continue
            had[k] = had.get(k, 0) + 1
            rows.append(dict(at=at, scene=k, truth=truth))
        # Whole scenes until the set is full, so that a scene is never half in.
        keep = sorted(had, key=lambda k: random.Random(f'{name}{k}').random())
        chosen, kept = [], set()
        for k in keep:
            if len(chosen) >= PER_SET:
                break
            chosen += [r for r in rows if r['scene'] == k]
            kept.add(k)
        out[name] = dict(sealed=bool(s.get('sealed')), had=len(found), rows=sorted(chosen, key=lambda r: r['at']))
    return out


def mark(sets: dict) -> str:
    return hashlib.sha256(json.dumps(sets, sort_keys=True).encode()).hexdigest()[:10]


def load(sealed=False) -> tuple:
    """`(its fingerprint, {set: [(picture, truth, scene)]})`, as it was frozen."""
    lock = yaml.safe_load(LOCK.read_text())
    file = RUNS / 'exams' / f'{lock["exam"]}.json'
    if not file.exists():
        sets = build()
        if mark(sets) != lock['exam']:
            raise SystemExit(f'the pictures or labels of the exam are not those of {lock["exam"]}: training/exam.py --freeze, and score every model again')
        file.parent.mkdir(parents=True, exist_ok=True)
        file.write_text(json.dumps(sets))
    sets = json.loads(file.read_text())
    book = yaml.safe_load((HERE / 'sets.yaml').read_text())['judged']
    out = {}
    for name, s in sets.items():
        if s['sealed'] != sealed:
            continue
        where = dict(pictures_of(book[name]))
        lost = [r['at'] for r in s['rows'] if r['at'] not in where]
        if lost:
            raise SystemExit(f'{name}: {len(lost)} pictures of the exam are gone, {lost[0]} first')
        out[name] = [(where[r['at']], [(t[0], tuple(t[1:])) for t in r['truth']], r['scene']) for r in s['rows']]
    return lock['exam'], out


def lines(sets: dict) -> list:
    return [f'{"sealed " if s["sealed"] else "open   "}{n:16s} {len(s["rows"]):4d} pictures of {len({r["scene"] for r in s["rows"]}):3d} scenes, {sum(len(r["truth"]) for r in s["rows"]):4d} props'
            for n, s in sets.items()]


def self_test() -> int:
    rng = np.random.default_rng(0)
    a, b = (np.where(rng.random(256) > .5, 1, -1) for _ in range(2))
    near = a.copy()
    near[:20] *= -1
    chain = near.copy()
    chain[40:60] *= -1                               # 40 bits from the first, 20 from its neighbour
    bad = []
    if scenes(np.array([a, b, near, chain])) != [0, 1, 0, 0]:
        bad.append('look-alikes are not one scene')
    if scenes(np.array([a, b])) != [0, 1]:
        bad.append('two places are one scene')
    if mark({'x': 1}) == mark({'x': 2}):
        bad.append('a changed exam has the same fingerprint')
    print('self-test', 'ok' if not bad else f'FAIL: {bad}')
    return bool(bad)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--freeze', action='store_true')
    ap.add_argument('--self-test', action='store_true')
    a = ap.parse_args()
    if a.self_test:
        return self_test()
    sets = build()
    print('\n'.join(lines(sets)))
    was = yaml.safe_load(LOCK.read_text())['exam'] if LOCK.exists() else None
    if a.freeze:
        (RUNS / 'exams').mkdir(parents=True, exist_ok=True)
        (RUNS / 'exams' / f'{mark(sets)}.json').write_text(json.dumps(sets))
        LOCK.write_text(f'# The exam every score is of (training/exam.py). Another one here means every model is scored again.\nexam: {mark(sets)}\n')
        print(f'frozen: {mark(sets)}' + (f', was {was}: scores of that one no longer compare' if was and was != mark(sets) else ''))
        return 0
    print(f'{mark(sets)}: ' + ('as frozen' if mark(sets) == was else f'NOT the frozen one, {was}'))
    return mark(sets) != was


if __name__ == '__main__':
    sys.exit(main())
