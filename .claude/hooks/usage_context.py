#!/usr/bin/env python3
"""UserPromptSubmit hook: put the account's usage in front of every plan.

The owner asked (2026-12-17) that usage limits shape every plan and every
suggestion of what to do next. This adds one line of context per prompt from the
statusline's snapshot (`sensei-usage.json` in the Claude config directory): the
5-hour and 7-day used percentages and when each resets. A snapshot older than 15
minutes, or a missing one, is said to be unknown, never read as zero. Reads one
small file; no network, no model call.
"""
import json
import os
import sys
import time
from datetime import datetime

SNAPSHOT_MAX_AGE_S = 15 * 60


def _ts(s):
    return datetime.fromisoformat(s.replace('Z', '+00:00')).timestamp()


def line():
    cfg = os.environ.get('CLAUDE_CONFIG_DIR') or os.path.expanduser('~/.claude')
    try:
        with open(os.path.join(cfg, 'sensei-usage.json')) as f:
            snap = json.load(f)
        age = time.time() - _ts(snap['updated_at'])
    except (OSError, ValueError, KeyError, TypeError):
        return 'Usage: unknown (no statusline snapshot). Plan as if a limit is near.'
    if age > SNAPSHOT_MAX_AGE_S:
        return f'Usage: unknown (snapshot {age / 60:.0f} min old). Plan as if a limit is near.'
    parts = []
    for key, name in (('five_hour', '5h'), ('seven_day', '7d')):
        w = snap.get(key) or {}
        pct = w.get('used_percentage')
        if pct is None:
            parts.append(f'{name} unknown')
            continue
        reset = ''
        if w.get('resets_at'):
            try:
                left_h = (_ts(w['resets_at']) - time.time()) / 3600
                reset = f', resets in {left_h:.1f} h'
            except ValueError:
                pass
        parts.append(f'{name} {pct}% used{reset}')
    return ('Usage: ' + '; '.join(parts) + '. Size the plan to what is left, say so when '
            'it constrains the work, and offer a cheaper option.')


if __name__ == '__main__':
    try:
        json.load(sys.stdin)
    except ValueError:
        pass
    json.dump({'hookSpecificOutput': {'hookEventName': 'UserPromptSubmit',
                                      'additionalContext': line()}}, sys.stdout)
