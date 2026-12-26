#!/usr/bin/env python3
"""A fair comparison, or none: `trials/NAME.yaml` says the question and the arms before anything is trained, and this refuses
what could not answer it.

    training/trial.py family              check it, then train every arm with every seed, and judge them
    training/trial.py family --check      only say whether it would be fair
    training/trial.py family --verdict    what it came to so far
    training/trial.py --self-test         breaks each rule once and sees it refused

Every rule here was broken once, and cost a result (README, "Rules"):
  - the arms differ in one setting, and it is named; two that must move together need `together: why`;
  - nothing is left on `auto`: Ultralytics picks AdamW below 10 000 steps and MuSGD above, without a word;
  - two seeds at the least, the arms taking turns, so that neither has the cooler hour;
  - every arm sees the same pictures, on the same computer, with the same library, for the same number of passes;
  - the last weights are judged, not the "best": those are picked by pictures out of the films it learnt from;
  - what was trained is written down: the pictures' and labels' fingerprint, the library, the commit, the start's fingerprint.
"""
import argparse
import collections
import hashlib
import itertools
import json
import os
import pathlib
import random
import subprocess
import sys

import yaml

from common import DATA, HERE, RUNS

TRIALS = HERE / 'trials'
KNOWN = {'question', 'why', 'pack', 'share', 'seeds', 'same', 'arms', 'together', 'exam'}


def fingerprint(paths) -> str:
    h = hashlib.sha256()
    for p in sorted(paths):
        p = pathlib.Path(p)
        h.update(p.name.encode())
        h.update(p.read_bytes() if p.suffix != '.jpg' else str(p.stat().st_size).encode())
    return h.hexdigest()[:12]


def settings_of(plan: dict, arm: str) -> dict:
    base = yaml.safe_load((HERE / 'recipes.yaml').read_text())['base']
    return {**base, **plan.get('same', {}), **(plan['arms'][arm] or {})}


def faults(plan: dict) -> list:
    """Every reason this trial could not answer its question."""
    out = [f'{k!r} is not a word a trial knows' for k in plan if k not in KNOWN]
    out += [f'it does not say its {k}' for k in ('question', 'pack', 'seeds', 'arms') if not plan.get(k)]
    if out:
        return out
    if len(plan['arms']) < 2:
        out.append('one arm compares with nothing')
    if len(set(plan['seeds'])) < 2:
        out.append('one seed: the difference could be luck, and nobody would know')
    books = {a: settings_of(plan, a) for a in plan['arms']}
    differ = sorted(k for k in set().union(*books.values()) if len({json.dumps(b.get(k), sort_keys=True) for b in books.values()}) > 1)
    if not differ:
        out.append('the arms are the same')
    if len(differ) > 1 and not plan.get('together'):
        out.append(f'the arms differ in {", ".join(differ)}: whichever wins, nobody knows why. Say `together:` and the reason if they must')
    for a, b in books.items():
        out += [f'{a}: {k} is left on auto' for k, v in b.items() if v == 'auto' or (k == 'batch' and (not isinstance(v, int) or v < 1))]
        out += [f'{a}: no {k}' for k in ('optimizer', 'lr0', 'momentum', 'epochs', 'imgsz', 'batch') if k not in b]
        if b.get('patience', 0):
            out.append(f'{a}: patience stops the arms after different numbers of passes')
        if 'seed' in b and 'seed' in plan.get('same', {}) or 'seed' in (plan['arms'][a] or {}):
            out.append(f'{a}: the seeds are the trial\'s to give')
        if not (RUNS / str(b.get('weights'))).exists() and not pathlib.Path(str(b.get('weights'))).exists():
            out.append(f'{a}: no {b.get("weights")} in {RUNS}')
    return out


def chosen(pack: pathlib.Path, share: float) -> list:
    """The same share of every source's pictures, whoever asks."""
    by = collections.defaultdict(list)
    for p in sorted((pack / 'images/train').iterdir()):
        by[p.stem.rsplit('_', 1)[0]].append(p)
    rng = random.Random(0)
    return sorted(itertools.chain.from_iterable(rng.sample(v, max(1, round(len(v) * share))) for v in by.values()))


def data_for(plan: dict, folder: pathlib.Path) -> tuple:
    """`(data.yaml, how many pictures, their and their labels' fingerprint)`."""
    pack = DATA / 'training' / plan['pack']
    some = chosen(pack, float(plan.get('share', 1.0)))
    folder.mkdir(parents=True, exist_ok=True)
    (folder / 'train.txt').write_text('\n'.join(map(str, some)) + '\n')
    watched = sorted((pack / 'images/val').iterdir())
    (folder / 'watch.txt').write_text('\n'.join(map(str, random.Random(0).sample(watched, min(600, len(watched))))) + '\n')
    names = yaml.safe_load((pack / 'data.yaml').read_text())['names']
    (folder / 'data.yaml').write_text(yaml.safe_dump(dict(train=str(folder / 'train.txt'), val=str(folder / 'watch.txt'), names=names)))
    labels = [pack / 'labels/train' / (p.stem + '.txt') for p in some]
    return folder / 'data.yaml', len(some), fingerprint(some)[:6] + fingerprint(labels)[:6]


def turns(plan: dict) -> list:
    """The arms take turns, the other way round for every second seed."""
    arms = list(plan['arms'])
    return [(a, s) for k, s in enumerate(plan['seeds']) for a in (arms if k % 2 == 0 else arms[::-1])]


def told(plan: dict, arm: str, seed: int, data: str) -> dict:
    """All that makes a run what it is. Two runs with the same are the same run."""
    import torch
    import ultralytics
    book = settings_of(plan, arm)
    book['weights'] = str(RUNS / book['weights']) if (RUNS / str(book['weights'])).exists() else str(book['weights'])
    book.pop('why', None)
    commit = subprocess.run(['git', '-C', str(HERE), 'rev-parse', '--short', 'HEAD'], capture_output=True, text=True).stdout.strip()
    return dict(settings={**book, 'seed': seed, 'patience': 0, 'deterministic': True}, data=data, start=fingerprint([book['weights']]),
                library=f'ultralytics {ultralytics.__version__}, torch {torch.__version__}', host=os.uname().nodename,
                card=torch.cuda.get_device_name(0) if torch.cuda.is_available() else 'none', commit=commit)


def run(name: str, plan: dict) -> int:
    from train import at_full_speed, note, train
    data, n, mark = data_for(plan, RUNS / 'trials' / name)
    print(f'{name}: {plan["question"]}\n{len(turns(plan))} runs of {n} pictures, {mark}', flush=True)
    kept = {}
    with at_full_speed():
        for arm, seed in turns(plan):
            it = told(plan, arm, seed, mark)
            for k in ('library', 'host', 'card', 'data'):
                if kept.setdefault(k, it[k]) != it[k]:
                    raise SystemExit(f'{arm} seed {seed}: another {k} than the arms before it: {it[k]}, not {kept[k]}')
            run_name = f'{name}__{arm}__{seed}'
            folder = RUNS / 'runs' / run_name
            state = json.loads((folder / 'run.json').read_text()) if (folder / 'run.json').exists() else {}
            if state.get('told') and {k: v for k, v in state['told'].items() if k != 'commit'} != {k: v for k, v in it.items() if k != 'commit'}:
                raise SystemExit(f'{run_name} was trained as something else: move {folder} away, or name this trial anew')
            for k in ('library', 'host', 'card'):
                if state.get('told'):
                    kept[k] = state['told'][k]
            if state.get('state') not in ('trained', 'judged'):
                folder.mkdir(parents=True, exist_ok=True)
                note(folder, told=it, trial=name, arm=arm, seed=seed, pictures=n)
                book = dict(it['settings'], why=plan['question'])
                train(run_name, book, data, resume=(folder / 'weights/last.pt').exists())
            if state.get('state') != 'judged':
                subprocess.run([sys.executable, str(HERE / 'judge.py'), str(folder / 'weights/last.pt'), '--size', str(it['settings']['imgsz'])], check=True)
                note(folder, state='judged')
    return verdict(name, plan)


def pairs_of(name: str, plan: dict, other: str, first: str) -> list:
    """The two arms' models of each seed. Written out at once: left to be made later, every pair was the last seed's, and seed 0 of two
    trials was never counted (2026-12-26)."""
    return [tuple(str(RUNS / 'runs' / f'{name}__{arm}__{s}' / 'weights/last.pt') for arm in (other, first)) for s in plan['seeds']]


def verdict(name: str, plan: dict) -> int:
    from judge import against
    first, *others = plan['arms']
    for other in others:
        sizes = tuple(int(settings_of(plan, a)['imgsz']) for a in (other, first))
        print(f'{other} against {first}: ' + against(pairs_of(name, plan, other, first), sizes))
    return 0


def self_test() -> int:
    good = dict(question='?', pack='packs/x', seeds=[0, 1], same={}, arms={'a': {'epochs': 3}, 'b': {'epochs': 4}})
    w = {'weights': __file__}
    good['arms'] = {k: {**v, **w} for k, v in good['arms'].items()}
    breaks = {
        'one arm': {'arms': {'a': good['arms']['a']}}, 'one seed': {'seeds': [0]}, 'auto': {'same': {'optimizer': 'auto'}},
        'two differences': {'arms': {'a': {**w, 'epochs': 3, 'batch': 8}, 'b': {**w, 'epochs': 4, 'batch': 9}}},
        'no difference': {'arms': {'a': w, 'b': dict(w)}}, 'patience': {'same': {'patience': 5}}, 'a misspelt word': {'sede': [1]},
        'no start': {'arms': {'a': {'weights': 'nowhere.pt', 'epochs': 3}, 'b': {'weights': 'nowhere.pt', 'epochs': 4}}}, 'a seed of its own': {'same': {'seed': 3}}}
    bad = [k for k, v in breaks.items() if not faults({**good, **v})]
    if faults(good):
        bad.append(f'refused a fair one: {faults(good)}')
    if turns(good) != [('a', 0), ('b', 0), ('b', 1), ('a', 1)]:
        bad.append('the arms do not take turns')
    if [[pathlib.Path(m).parts[-3] for m in p] for p in pairs_of('t', good, 'b', 'a')] != [['t__b__0', 't__a__0'], ['t__b__1', 't__a__1']]:
        bad.append('a seed is not held against itself')
    print('self-test', 'ok' if not bad else f'FAIL: not refused: {bad}')
    return bool(bad)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('trial', nargs='?')
    ap.add_argument('--check', action='store_true')
    ap.add_argument('--verdict', action='store_true')
    ap.add_argument('--self-test', action='store_true')
    a = ap.parse_args()
    if a.self_test:
        return self_test()
    if not a.trial:
        ap.error('name a trial: ' + ', '.join(p.stem for p in sorted(TRIALS.glob('*.yaml'))))
    plan = yaml.safe_load((TRIALS / f'{a.trial}.yaml').read_text())
    wrong = faults(plan)
    if wrong:
        print(f'{a.trial} would not answer its question:\n  ' + '\n  '.join(wrong))
        return 1
    if a.check:
        print(f'{a.trial}: fair. {len(turns(plan))} runs')
        return 0
    return verdict(a.trial, plan) if a.verdict else run(a.trial, plan)


if __name__ == '__main__':
    sys.exit(main())
