#!/usr/bin/env python3
"""UserPromptSubmit hook: name the workflow skill a prompt calls for.

The owner asked (2026-12-17) that /ab, /perf-swarm and the other workflow skills run
where they help even when the prompt does not name them. Skills already trigger on
their descriptions; this makes it dependable with a fixed keyword table, so a prompt
about speed meets /perf-swarm and a prompt about a failure meets systematic-debugging.
Pure regex over the prompt text: deterministic, no model call, silent when nothing
matches.
"""
import json
import re
import sys

ROUTES = (
    (r'\b(faster|speed ?up|slow|latency|throughput|optimi[sz]|fps|hz\b|perf)', 'perf-swarm (several ideas) or ab (one change)'),
    (r'\b(helps?|hurts?|better than|worse than|improve[sd]?|a/?b\b|compare)', 'ab'),
    (r'\b(bug|fails?|failing|failure|broken|crash|error|wrong|regress|flaky|jerk|bounce|drift)', 'systematic-debugging'),
    (r'\b(audit|review (the|every|all)|every (file|line))', 'audit'),
    (r'\b(prove|falsif|does it (really )?work|verify)', 'prove'),
    (r'\b(gain|pid|tun(e|ing)|depth hold|heading hold|overshoot|oscillat|saturat|mixer|allocat)', 'control-tuning'),
    (r'\b(train|dataset|label|yolo|model swap|hef|hailo compile)', 'train-model (and the yolo-* skills, local only)'),
    (r'\b(pool day|in[- ]water|preflight|bringup)', 'pool-day'),
    (r'\b(tlog|rosbag|bag\b|mcap|flight log|run data)', 'bagel-triaging-robot-logs, then srot_replay --review'),
    (r'\b(property|invariant|roundtrip|encode|decode|parser|serial)', 'property-based-testing'),
    (r'\b(mutation|mutant|tests? (catch|good enough))', 'mutation-testing'),
    (r'\b(esp32|firmware|hengla|freertos|platformio)', 'esp32-expert (with the firmware repo rules)'),
    (r'\b(research|sota|state of the art|find (the )?best|survey)', 'evidence-research'),
    (r'\b(new mission|mission for)', 'new-mission'),
    (r'\b(add (a )?(verb|command))', 'add-command'),
    (r'\b(finish|done|ship|wrap up|land)', 'go, then verification-before-completion'),
)


def route(prompt):
    text = prompt.lower()
    if text.lstrip().startswith('/'):
        return []                     # the user named a skill already
    if '<task-notification>' in text or text.lstrip().startswith('[system notification'):
        return []                     # a background event, not the user asking
    hits = []
    for pat, skill in ROUTES:
        if re.search(pat, text) and skill not in hits:
            hits.append(skill)
    return hits[:3]


if __name__ == '__main__':
    try:
        prompt = json.load(sys.stdin).get('prompt', '') or ''
    except (ValueError, AttributeError):
        prompt = ''
    hits = route(prompt)
    if hits:
        json.dump({'hookSpecificOutput': {'hookEventName': 'UserPromptSubmit', 'additionalContext': (
            'Skills this prompt calls for (use them even though it does not name them, '
            'unless they do not fit): ' + '; '.join(hits) + '.')}}, sys.stdout)
