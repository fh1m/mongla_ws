"""Validated control-only mission files shared with the Bondor operator workflow."""

import json
import math

_MOVE = {
    'forward': 'move_forward', 'backward': 'move_back',
    'left': 'move_left', 'right': 'move_right',
}


def _number(step, key, low, high, *, positive=False):
    value = step.get(key)
    if (type(value) not in (int, float) or not low <= value <= high
            or not math.isfinite(value) or (positive and value == 0)):
        raise ValueError(f'{key} must be a number in {low}..{high}'
                         + (' excluding zero' if positive else ''))
    return float(value)


def parse(text):
    """Check the entire file before an operator can arm or execute a step."""
    data = json.loads(text)
    if (type(data) is not dict or set(data) != {'version', 'steps'}
            or type(data['version']) is not int or data['version'] != 1
            or type(data['steps']) is not list or not 1 <= len(data['steps']) <= 32):
        raise ValueError('expected version 1 and 1–32 mission steps')
    for i, step in enumerate(data['steps'], 1):
        try:
            if type(step) is not dict or not isinstance(step.get('op'), str):
                raise ValueError('expected an operation object')
            op = step['op']
            if op in _MOVE and set(step) == {'op', 'seconds', 'thrust'}:
                # Mongla's translation and pause verbs use the board's 60 s
                # default timeout. Leave room for the translation brake phase.
                _number(step, 'seconds', .1, 55)
                _number(step, 'thrust', 0, 1, positive=True)
            elif op == 'wait' and set(step) == {'op', 'seconds'}:
                _number(step, 'seconds', .1, 55)
            elif op == 'yaw' and set(step) == {'op', 'degrees'}:
                _number(step, 'degrees', -360, 360, positive=True)
            elif op == 'depth' and set(step) == {'op', 'meters'}:
                _number(step, 'meters', 0, 10)
            else:
                raise ValueError('unsupported operation or incorrect fields')
        except ValueError as exc:
            raise ValueError(f'step {i}: {exc}') from exc
    return data['steps']


def run_steps(mongla, steps, log, *, countdown=0):
    if countdown:
        mongla.countdown(countdown)
    if not getattr(mongla.arm(), 'success', False):
        raise RuntimeError('timed mission arm was not confirmed')
    try:
        _run_armed(mongla, steps, log)
    finally:
        # A step that fails at depth must not end in a disarm at depth: the
        # runner's own cleanup is stop and disarm, which cuts the thrusters.
        if any(s['op'] == 'depth' for s in steps):
            mongla.surface()


def _run_armed(mongla, steps, log):
    for i, step in enumerate(steps, 1):
        op = step['op']
        log(f'Timed mission {i}/{len(steps)} · {op}')
        if op in _MOVE:
            result = getattr(mongla, _MOVE[op])(step['seconds'], gain=100 * step['thrust'])
        elif op == 'wait':
            result = mongla.pause(step['seconds'])
        elif op == 'yaw':
            degrees = step['degrees']
            turn = mongla.yaw_left if degrees < 0 else mongla.yaw_right
            result = turn(abs(degrees))
        else:
            result = mongla.set_depth(-step['meters'])
        if not getattr(result, 'success', False):
            raise RuntimeError(f'step {i} ({op}) failed: {getattr(result, "message", "no confirmation")}')
