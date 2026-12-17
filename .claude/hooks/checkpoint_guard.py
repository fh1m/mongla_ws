#!/usr/bin/env python3
"""Stop hook: do not end a turn with work newer than the handoff note.

Long sessions here end on usage limits, expired logins and API errors, and work
left only in the working tree has been lost or redone (the 2026-12-17 usage
review counted at least eight). So when the tree has uncommitted changes and one
of them is newer than `.agent/HANDOFF.md`, the turn is sent back once with the
instruction to commit and push, or to say in the handoff why not. It fires at
most once per stop (`stop_hook_active`), so it can never loop, and it reads only
git status and file times: deterministic and fast.

It also watches the usage snapshot the statusline writes (`sensei-usage.json` in the
Claude config directory). When the 5-hour or 7-day window is at or past 90 % and the
handoff is more than 30 minutes old, the turn goes back once to write it, clean tree
or not: the next limit ends the session with no warning. A snapshot older than 15
minutes is ignored, never read as zero. The idea is from claude-handoff-revive; its
five hooks and own handoff file were not taken.
"""
import json
import os
import subprocess
import sys
import time
from datetime import datetime

USAGE_WARN_PCT = 90
SNAPSHOT_MAX_AGE_S = 15 * 60
HANDOFF_STALE_S = 30 * 60


def usage_pct():
    """The higher of the 5-hour and 7-day used percentages, or None if unknown or stale."""
    cfg = os.environ.get('CLAUDE_CONFIG_DIR') or os.path.expanduser('~/.claude')
    try:
        with open(os.path.join(cfg, 'sensei-usage.json')) as f:
            snap = json.load(f)
        seen = datetime.fromisoformat(snap['updated_at'].replace('Z', '+00:00')).timestamp()
        if time.time() - seen > SNAPSHOT_MAX_AGE_S:
            return None
        vals = [snap[w]['used_percentage'] for w in ('five_hour', 'seven_day')
                if isinstance(snap.get(w), dict) and snap[w].get('used_percentage') is not None]
        return max(vals) if vals else None
    except (OSError, ValueError, KeyError, TypeError):
        return None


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
    handoff = os.path.join(root, '.agent', 'HANDOFF.md')
    since = os.path.getmtime(handoff) if os.path.exists(handoff) else 0.0
    pct = usage_pct()
    if pct is not None and pct >= USAGE_WARN_PCT and time.time() - since > HANDOFF_STALE_S:
        json.dump({'decision': 'block', 'reason': (
            f'Usage is at {pct}% of a window. Write .agent/HANDOFF.md now (commits, '
            'hypotheses, exact commands, next three steps) and push any finished work: '
            'the next limit ends this session without warning.')}, sys.stdout)
        return 0
    if not changed:
        return 0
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
