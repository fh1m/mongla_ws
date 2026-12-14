"""Run a mission's code with no vehicle: print every command it would send, in order.

`mission NAME --dry-run`. No ROS, no manager, nothing sent. The mission runs
through the real DSL, so a misspelt verb or a wrong argument fails here exactly
as it would in the water, and the order is checked for the mistakes that cost a
run: a move before arm, a move after surface, no surface, no disarm, a dive
past the mission's own MAX_DEPTH_M.

It proves the file is well formed. It does not prove the vehicle can do it.
"""
from types import SimpleNamespace

from mongla_control import COMMANDS

# Every verb the board refuses while disarmed, or that takes a surfaced hull
# back down. `stop` is not here: it is sent disarmed by design.
MOTION = {'move_forward', 'move_back', 'move_left', 'move_right', 'yaw_left',
          'yaw_right', 'turn', 'set_depth', 'pause', 'style_roll',
          'drive', 'go_to', 'vision_align', 'vision_move'}
_TIMED = {'move_forward', 'move_back', 'move_left', 'move_right', 'pause', 'drive'}


class NeedsVehicle(Exception):
    """The mission asked for a camera, a topic or a parameter: no dry run past here."""


class _NoNode:
    """A node that subscribes to nothing. Anything that needs an answer says so."""

    def __getattr__(self, name):
        if name.startswith('create_'):
            return lambda *_a, **_k: None
        raise NeedsVehicle(name)


class _Client:
    """The client's contract (known verbs, known fields), with nothing behind it."""

    last_goal_id = ''

    def __init__(self):
        self.sent = []
        self.node = _NoNode()

    def send(self, cmd, **fields):
        if cmd not in COMMANDS:
            raise ValueError(f"unknown command '{cmd}'")
        given = {k: v for k, v in fields.items() if v is not None}
        known = set(COMMANDS[cmd]['fields'])
        bad = sorted(set(given) - known)
        if bad:
            raise TypeError(f'{cmd}: no field {", ".join(bad)} (it takes {", ".join(sorted(known))})')
        missing = [f for f in COMMANDS[cmd].get('required', ()) if f not in given]
        if missing:
            raise TypeError(f'{cmd}: {", ".join(missing)} must be given')
        self.sent.append((cmd, given))
        return SimpleNamespace(success=True, message='dry run', final_value=0.0, error_value=0.0)

    def __getattr__(self, name):
        if name in COMMANDS:
            return lambda **f: self.send(name, **f)
        raise AttributeError(f'mongla has no command {name!r}')


def problems(sent, max_depth=None):
    """What is wrong with this order of commands, in words; [] when nothing is."""
    out, names = [], [c for c, _ in sent]
    armed = surfaced = False
    for cmd, f in sent:
        if cmd == 'arm':
            armed = True
        elif cmd == 'disarm':
            armed = False
        elif cmd == 'surface':
            surfaced = True
        elif cmd in MOTION:
            if not armed:
                out.append(f'{cmd} while disarmed: the board refuses it')
            if surfaced:
                out.append(f'{cmd} after surface: it would take the vehicle down again')
        if cmd == 'set_depth' and float(f['target']) > 0:
            out.append(f'set_depth {float(f["target"]):g}: depth is negative below the surface')
        if cmd == 'set_depth' and max_depth and -float(f['target']) > max_depth:
            out.append(f'set_depth {float(f["target"]):g} is deeper than MAX_DEPTH_M {max_depth:g}')
    if 'arm' in names and 'surface' not in names:
        out.append('it never calls surface')
    if armed:
        out.append('it ends armed: call disarm last')
    return out


def run(name, fn, *, countdown=None, out=print) -> int:
    """Print the plan; 0 when it is well formed, 1 when it is not."""
    from .mongla_dsl import MonglaMission
    from .preflight import mission_const
    log = SimpleNamespace(**{k: (lambda *_a, **_k: None) for k in
                             ('debug', 'info', 'warn', 'warning', 'error')})
    client = _Client()
    mongla = MonglaMission(client, log)
    waits = []
    mongla.countdown = lambda s=10, **_k: waits.append(float(s if countdown is None else countdown))
    failed = ''
    out(f'DRY RUN of "{name}": nothing is sent to the vehicle.')
    try:
        fn(mongla, lambda *_a: None)
    except NeedsVehicle as exc:
        failed = f'it uses the cameras or a live node ({exc}): a dry run stops there'
    except Exception as exc:                           # noqa: BLE001 -- reported, exits 1
        cause = exc
        while cause.__context__ is not None:           # the first error, not the cleanup's
            cause = cause.__context__
        failed = (f'it uses the cameras or a live node: a dry run stops there ({cause})'
                  if isinstance(cause, NeedsVehicle) or 'NoneType' in str(cause)
                  else f'{type(cause).__name__}: {cause}')
    if waits:
        out(f'   -  countdown {waits[0]:g} s, tether out'
            if waits[0] else '   -  no countdown: the tether stays on')
    total = 0.0
    for i, (cmd, f) in enumerate(client.sent, 1):
        out(f'  {i:2d}. {cmd:<14s} ' + '  '.join(f'{k}={v:g}' if isinstance(v, (int, float))
                                                  else f'{k}={v}' for k, v in f.items()))
        total += float(f.get('duration') or 0) if cmd in _TIMED else 0.0
    out(f'  {len(client.sent)} commands, {total:g} s of timed steps, plus dive, turns and climb.')
    bad = ([failed] if failed else []) + problems(client.sent, mission_const(fn, 'MAX_DEPTH_M'))
    for b in bad:
        out(f'  ERROR: {b}')
    if not bad:
        out('  ok    the file is well formed')
    return 1 if bad else 0
