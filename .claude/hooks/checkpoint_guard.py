#!/usr/bin/env python3
"""Stop hook: do not end a turn with work newer than the handoff note.

Long sessions here end on usage limits, expired logins and API errors, and work
left only in the working tree has been lost or redone (the 2026-12-17 usage
review counted at least eight). So when the tree has uncommitted changes and one
of them is newer than `.agent/HANDOFF.md`, the turn is sent back once with the
instruction to commit and push, or to say in the handoff why not. It fires at
most once per stop (`stop_hook_active`), so it can never loop, and it reads only
git status and file times: deterministic and fast.
"""
import json
import os
import subprocess
import sys


def main():
    try:
        event = json.load(sys.stdin)
    except ValueError:
        return 0
    if event.get('stop_hook_active'):
        return 0
    root = os.environ.get('CLAUDE_PROJECT_DIR') or event.get('cwd') or '.'
    try:
        out = subprocess.run(['git', '-C', root, 'status', '--porcelain'],
                             capture_output=True, text=True, timeout=5).stdout
    except (OSError, subprocess.SubprocessError):
        return 0
    changed = [line[3:].split(' -> ')[-1] for line in out.splitlines() if line.strip()]
    if not changed:
        return 0
    handoff = os.path.join(root, '.agent', 'HANDOFF.md')
    since = os.path.getmtime(handoff) if os.path.exists(handoff) else 0.0
    newer = [p for p in changed
             if os.path.exists(os.path.join(root, p))
             and os.path.getmtime(os.path.join(root, p)) > since]
    if not newer:
        return 0
    shown = ', '.join(newer[:5]) + (f' and {len(newer) - 5} more' if len(newer) > 5 else '')
    json.dump({'decision': 'block', 'reason': (
        f'{len(newer)} uncommitted change(s) newer than .agent/HANDOFF.md ({shown}). '
        'Before ending: commit and push them on a branch, or update the handoff with '
        'what they are and why they stay uncommitted. A limit or API error must not '
        'strand them.')}, sys.stdout)
    return 0


if __name__ == '__main__':
    sys.exit(main())
