#!/usr/bin/env python3
"""List the blackbox runs and read one: the verdict, then what happened, in order.

    tools/pool/blackbox.py                  # every blackbox under ~/mongla/runs, newest last
    tools/pool/blackbox.py show DIR         # one run: verdict, then the timeline
    tools/pool/blackbox.py show latest      # the newest

A blackbox is what `mission NAME --blackbox` leaves (mongla_planner/blackbox.py):
bag/ and verdict.json. The timeline is read from the bag with rosbag2_py: every change
of armed or mode on /mongla/state, and every /rosout line at WARN and above plus the
mission runner's own INFO lines, each at its time from the start of the run.
Deeper questions go to the bag itself: the bag-dataframe skill (polars) or Lichtblick.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

ROOTS = (Path.home() / 'mongla' / 'runs', Path.home() / 'mongla_runs')
RUNNER = 'mongla_mission_runner'
LEVEL = {10: 'DEBUG', 20: 'INFO', 30: 'WARN', 40: 'ERROR', 50: 'FATAL'}


def find(roots=ROOTS) -> list[Path]:
    """Every blackbox folder, oldest first (the folder name ends in its start time)."""
    found = [p.parent for r in roots if r.is_dir() for p in r.glob('**/blackbox/*/verdict.json')]
    return sorted(found, key=lambda d: d.name.rsplit('-', 2)[-2:])


def size_mb(d: Path) -> float:
    return sum(f.stat().st_size for f in (d / 'bag').glob('*') if f.is_file()) / 1e6


def row(d: Path) -> str:
    try:
        v = json.loads((d / 'verdict.json').read_text())
    except (OSError, ValueError) as exc:
        return f'{d.name:<40} unreadable verdict: {exc}'
    return (f"{v.get('started', '?'):<20} {v.get('mission', '?'):<22} {v.get('outcome', '?'):<10}"
            f"{v.get('duration_s', float('nan')):>7.1f} s {size_mb(d):>7.1f} MB  {d}")


def timeline(events, t0: float) -> list[str]:
    """events: (stamp_s, topic, msg) in bag order -> the lines worth reading."""
    out, last = [], None
    for t, topic, m in events:
        if topic == '/mongla/state':
            now = ('ARMED' if m.armed else 'disarmed', m.mode or '--')
            if now != last:
                depth = '--' if not math.isfinite(m.depth_m) else f'{-m.depth_m:.2f} m'
                out.append(f'{t - t0:7.1f} s  state    {now[0]} {now[1]}  depth {depth}')
                last = now
        elif topic == '/rosout' and (m.level >= 30 or (m.name == RUNNER and m.level >= 20)):
            out.append(f'{t - t0:7.1f} s  {LEVEL.get(m.level, m.level):<5}    '
                       f'{m.name.split(".")[-1]}: {m.msg}')
    return out


def read_bag(bag: Path):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id='mcap'),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    wanted = [t for t in ('/mongla/state', '/rosout') if t in types]
    reader.set_filter(rosbag2_py.StorageFilter(topics=wanted))
    cls = {t: get_message(types[t]) for t in wanted}
    while reader.has_next():
        topic, data, stamp = reader.read_next()
        yield stamp / 1e9, topic, deserialize_message(data, cls[topic])


def show(d: Path) -> int:
    v = json.loads((d / 'verdict.json').read_text())
    print(f"{v['mission']}  {v['outcome'].upper()}  exit {v['exit_code']}  "
          f"{v['duration_s']} s  started {v['started']}  code {v.get('code') or '?'}")
    if v.get('failure'):
        print(f"  failure: {v['failure']}")
    events = list(read_bag(d / 'bag'))
    if not events:
        print('  the bag has no /mongla/state or /rosout: was the manager running?')
        return 1
    print()
    for line in timeline(events, events[0][0]):
        print(line)
    return 0


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('cmd', nargs='?', choices=('list', 'show'), default='list')
    ap.add_argument('dir', nargs='?', help="a blackbox folder, or 'latest'")
    a = ap.parse_args(argv)
    runs = find()
    if a.cmd == 'list':
        if not runs:
            print('no blackbox runs yet: mission NAME --blackbox, or list it in ~/mongla/deck/blackbox')
        for d in runs:
            print(row(d))
        return 0
    if a.dir in (None, 'latest'):
        if not runs:
            print('no blackbox runs yet', file=sys.stderr)
            return 1
        return show(runs[-1])
    return show(Path(a.dir).expanduser())


if __name__ == '__main__':
    sys.exit(main())
