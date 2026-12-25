#!/usr/bin/env python3
"""Train detectors one after another, each from a recipe, and judge each on real pools it never saw.

    training/train.py v8n v8s v26n --pack ~/arati_data/training/packs/v1
    training/train.py v8n --pack ... --set epochs=2 --name smoke
    training/train.py v8n --pack ... --resume           # after a power cut

A run is $ARATI_DATA/training/runs/<name>: Ultralytics' own files, and `run.json`, which says what it is
doing now, for the monitor. When it ends, `judge.py` scores it. A name already trained is not trained again.
"""
import argparse
import contextlib
import datetime
import json
import os
import pathlib
import subprocess
import sys
import threading
import time

import yaml

from common import HERE, RUNS

PACE = pathlib.Path('/dev/shm/arati-training/pace')      # arati_sim tools/full_speed.sh cools the laptop while this is fresh


@contextlib.contextmanager
def at_full_speed():
    stop = threading.Event()

    def beat():
        while not stop.wait(2.0):
            with contextlib.suppress(OSError):
                PACE.parent.mkdir(exist_ok=True)
                PACE.write_text('training\n')
    threading.Thread(target=beat, daemon=True).start()
    try:
        yield
    finally:
        stop.set()


def recipe(name: str, changes=()) -> dict:
    book = yaml.safe_load((HERE / 'recipes.yaml').read_text())
    if name not in book or name == 'base':
        raise SystemExit(f'no recipe {name!r}; there are {", ".join(k for k in book if k != "base")}')
    out = {**book['base'], **book[name]}
    for c in changes:
        key, _, value = c.partition('=')
        out[key] = yaml.safe_load(value)
    return out


def note(folder, **what) -> None:
    file = folder / 'run.json'
    old = json.loads(file.read_text()) if file.exists() else {}
    fresh = file.with_suffix('.new')
    fresh.write_text(json.dumps({**old, **what, 'at': time.time()}, indent=1))
    os.replace(fresh, file)


def train(name: str, book: dict, pack: pathlib.Path, resume: bool) -> pathlib.Path:
    from ultralytics import YOLO
    folder = RUNS / 'runs' / name
    best, last = folder / 'weights/best.pt', folder / 'weights/last.pt'
    settings = dict(book)
    why, weights, share = settings.pop('why', ''), settings.pop('weights'), settings.pop('water', 0.0)
    folder.mkdir(parents=True, exist_ok=True)
    note(folder, name=name, why=why, weights=weights, settings=settings, pack=str(pack), state='starting', host=os.uname().nodename)
    began, seen = time.time(), {}

    def on_batch(trainer):
        if seen.get('epoch') != trainer.epoch:
            seen.update(epoch=trainer.epoch, batch=0)
        seen['batch'] += 1
        if time.time() - seen.get('told', 0.0) < 2.0:
            return
        seen['told'] = time.time()
        done = trainer.epoch + seen['batch'] / len(trainer.train_loader)
        note(folder, state='training', epoch=trainer.epoch + 1, epochs=trainer.epochs, done=done / trainer.epochs, spent_s=time.time() - began)

    def on_epoch(trainer):
        spent = time.time() - began
        note(folder, state='training', epoch=trainer.epoch + 1, epochs=trainer.epochs, done=(trainer.epoch + 1) / trainer.epochs,
             spent_s=spent, epoch_s=trainer.epoch_time, metrics={k: float(v) for k, v in trainer.metrics.items()})

    net = YOLO(str(last if resume and last.exists() else weights))
    net.add_callback('on_train_batch_end', on_batch)
    net.add_callback('on_fit_epoch_end', on_epoch)
    how = {}
    if share:
        from water import Water, trainer_with, waters
        how['trainer'] = trainer_with(Water(waters(pack), share))
    try:
        if resume and last.exists():
            net.train(resume=True, **how)
        else:
            net.train(data=str(pack if pack.suffix == '.yaml' else pack / 'data.yaml'), project=str(folder.parent), name=name, exist_ok=True, plots=True, **how, **settings)
    except BaseException as e:
        note(folder, state='failed', why_failed=f'{type(e).__name__}: {e}'[:300])
        raise
    note(folder, state='trained', done=1.0, spent_s=time.time() - began, ended=datetime.datetime.now().isoformat(timespec='seconds'))
    return best


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('recipes', nargs='+')
    ap.add_argument('--pack', required=True, type=pathlib.Path)
    ap.add_argument('--name', help='of the run; the recipe and the pack without it')
    ap.add_argument('--set', nargs='*', default=[], metavar='KEY=VALUE', help='change the recipe, for a trial')
    ap.add_argument('--resume', action='store_true')
    ap.add_argument('--no-judge', action='store_true')
    a = ap.parse_args()
    if a.name and len(a.recipes) > 1:
        ap.error('--name is for one recipe')
    pack = a.pack.expanduser().resolve()
    books = {r: recipe(r, a.set) for r in a.recipes}       # a misspelt one is told before hours of the first
    with at_full_speed():
        for r, book in books.items():
            name = a.name or f'{r}_{pack.name}'
            state = RUNS / 'runs' / name / 'run.json'
            if state.exists() and json.loads(state.read_text()).get('state') in ('trained', 'judged'):
                print(f'{name}: already trained')
                continue
            best = train(name, book, pack, a.resume)
            if not a.no_judge:
                subprocess.run([sys.executable, str(HERE / 'judge.py'), str(best), '--size', str(book['imgsz'])], check=True)
                note(best.parents[1], state='judged')
    return 0


if __name__ == '__main__':
    sys.exit(main())
