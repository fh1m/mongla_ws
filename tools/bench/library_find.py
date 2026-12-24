#!/usr/bin/env python3
"""Find footage, labelled sets and detectors in the underwater library, and copy one here to work on.

The library is on the storage machine and is read over the network, which is fine
for one clip and slow for ten thousand small pictures. So: find, copy, then train
on the copy.

    python3 tools/bench/library_find.py                        what each year holds
    python3 tools/bench/library_find.py --prop flare           sets labelled with a flare
    python3 tools/bench/library_find.py --kind video --year 2025 --where mirpur
    python3 tools/bench/library_find.py --copy 2025/datasets/practice-may/gate_flare_labelled

A copy goes to `datasets/library/` in the data root, and nothing here writes to the
library. Splits: hold out a POOL AND A DAY, never frames, because the same frame can
sit in several sets under several names.
"""
import argparse
import collections
import json
import os
import pathlib
import shutil
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
from library_root import library, library_root  # noqa: E402


def rows() -> list:
    with open(library('index.jsonl')) as fh:
        return [json.loads(line) for line in fh]


def matching(all_rows, prop='', year='', kind='', where='') -> list:
    """`prop` looks at the boxes somebody drew, not at the class list: a set can name
    ten classes and have labelled one."""
    return [r for r in all_rows
            if (not prop or any(prop.lower() in c.lower() for c in r.get('boxes', {})))
            and (not year or r['year'] == year)
            and (not kind or r['kind'] == kind)
            and where.lower() in r['path'].lower()]


def line(r) -> str:
    if r['kind'] == 'video':
        return f"{r['seconds'] / 60:6.1f} min   {r['width']}x{r['height']}   {r['path']}"
    if r['kind'] == 'model':
        return f"{r['bytes'] / 1e6:6.1f} MB    {r['path']}"
    return (f"{r['images']:6d} pictures {r['labels']:6d} labels   {r['path']}"
            + (f"   {', '.join(f'{c} {n}' for c, n in list(r['boxes'].items())[:8])}" if r['boxes'] else ''))


def copy(path: str) -> str:
    from data_root import data_root
    root = pathlib.Path(library_root()).resolve()
    src = (root / path).resolve()
    if root not in src.parents or not src.exists():
        raise SystemExit(f'ERROR: {path!r} is not in the library')
    dst = pathlib.Path(data_root('datasets')) / 'library' / src.relative_to(root)
    if dst.exists():
        raise SystemExit(f'ERROR: {dst} is already here')
    dst.parent.mkdir(parents=True, exist_ok=True)
    part = dst.with_name(dst.name + '.part')       # a stopped copy never looks finished
    if part.exists():
        shutil.rmtree(part) if part.is_dir() else part.unlink()
    shutil.copytree(src, part) if src.is_dir() else shutil.copy2(src, part)
    os.rename(part, dst)
    return str(dst)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--prop', default='', help='sets with boxes drawn round this: gate, flare, bin')
    ap.add_argument('--year', default='')
    ap.add_argument('--kind', default='', choices=['', 'video', 'labelled', 'pictures', 'model'])
    ap.add_argument('--where', default='', help='a word in the path')
    ap.add_argument('--copy', default='', metavar='PATH', help='copy this set or clip here')
    a = ap.parse_args()
    if a.copy:
        print(f'copied to {copy(a.copy)}')
        return 0
    found = matching(rows(), a.prop, a.year, a.kind, a.where)
    if a.prop or a.year or a.kind or a.where:
        for r in found:
            print(f"{r['kind']:<9}{line(r)}")
    else:
        n = collections.Counter((r['year'], r['kind']) for r in found)
        for (y, k), c in sorted(n.items()):
            print(f'{y}  {k:<9}{c:5d}')
    print(f'{len(found)} found')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
