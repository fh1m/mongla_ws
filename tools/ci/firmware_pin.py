#!/usr/bin/env python3
"""Keep Arati on the firmware it flies with.

tools/bench/control_bench/FIRMWARE_PIN names one commit of Hengla's main, and CI compiles that
commit's controllers and reads its wire constants. A pin nobody moves turns into a test
against last month's vehicle. This says how far behind it is, and moves it.

    python3 tools/ci/firmware_pin.py             # what moved; exits 1 if the firmware did
    python3 tools/ci/firmware_pin.py --update    # point it at Hengla's main

.github/workflows/firmware-pin.yml asks once a day and keeps one issue open while the pin is
behind. Moving it is a pull request, whose checks judge Arati against the new firmware. Hengla's
own CI already flew Arati's main on that commit, so it should be green; if it is not, the two
halves of one change have come apart.
"""
from __future__ import annotations

import argparse
import json
import re
import subprocess
import sys
from pathlib import Path

PIN = Path(__file__).resolve().parents[2] / 'tools/bench/control_bench/FIRMWARE_PIN'
LINE = re.compile(r'^(https://github\.com/Compasless/srot-control-board\.git) ([0-9a-f]{40})$', re.M)


def read(text: str) -> tuple[str, str]:
    found = LINE.findall(text)
    if len(found) != 1:
        raise SystemExit(f'{PIN.name}: expected one line "<Hengla url> <commit>", found {len(found)}')
    return found[0]


def moved(text: str, commit: str) -> str:
    """The pin file with its commit replaced and every other byte kept."""
    if not re.fullmatch(r'[0-9a-f]{40}', commit):
        raise SystemExit(f'not a commit: {commit!r}')
    url, _ = read(text)
    return LINE.sub(f'{url} {commit}', text)


def head(url: str) -> str:
    out = subprocess.run(['git', 'ls-remote', url, 'refs/heads/main'], check=True,
                         capture_output=True, text=True).stdout.split()
    if not out:
        raise SystemExit(f'{url} has no main')
    return out[0]


# What a board or this repository's tests can notice. The rest is documents and CI.
FIRMWARE = ('src/', 'include/', 'shared/', 'lib/', 'platformio.ini', 'partitions_hengla.csv')
TITLE = 'The firmware pin is behind Hengla'


def firmware_files(changed: list[str]) -> list[str]:
    return [f for f in changed if f.startswith(FIRMWARE)]


def gh(*args: str) -> str:
    return subprocess.run(['gh', *args], check=True, capture_output=True, text=True).stdout


def keep_issue(body: str | None) -> None:
    """One open issue while the pin is behind, closed when it is not."""
    found = [i for i in json.loads(gh('issue', 'list', '--state', 'open', '--search', f'"{TITLE}" in:title',
                                      '--json', 'number,title')) if i['title'] == TITLE]
    if body and found:
        gh('issue', 'edit', str(found[0]['number']), '--body', body)
    elif body:
        gh('issue', 'create', '--title', TITLE, '--body', body)
    elif found:
        gh('issue', 'close', str(found[0]['number']), '--comment', "The pin is on Hengla's current firmware.")


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--update', action='store_true', help="write Hengla's main into the pin")
    ap.add_argument('--issue', action='store_true', help='keep the one issue that says so (the daily job)')
    args = ap.parse_args()
    text = PIN.read_text(encoding='utf-8')
    url, pinned = read(text)
    main_ = head(url)
    if pinned == main_:
        print(f"on Hengla's main, {pinned[:8]}")
        if args.issue:
            keep_issue(None)
        return 0
    print(f"pinned at {pinned[:8]}, Hengla's main is {main_[:8]}")
    if args.update:
        PIN.write_text(moved(text, main_), encoding='utf-8')
        return 0
    span = f'{pinned}...{main_}'
    files = firmware_files(gh('api', f'repos/Compasless/srot-control-board/compare/{span}',
                              '-q', '.files[].filename').split('\n'))
    print('\n'.join(files[:40] + ['...'] * (len(files) > 40)) if files else 'only documents and checks moved; the firmware is the same')
    if args.issue:
        keep_issue(f"Arati's checks compile Hengla at `{pinned[:8]}`; its main is `{main_[:8]}` and these "
                   f"firmware files changed ([compare](https://github.com/Compasless/srot-control-board/compare/{span})):\n\n"
                   + '\n'.join(f'- `{f}`' for f in files[:40])
                   + '\n\nRun `python3 tools/ci/firmware_pin.py --update` and open a pull request.' if files else None)
        return 0
    return 1 if files else 0


if __name__ == '__main__':
    sys.exit(main())
