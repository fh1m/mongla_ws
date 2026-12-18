#!/usr/bin/env python3
"""mission -- argparse runner that dispatches into missions/<name>.run.

Usage:
    ros2 run mongla_planner mission <name>            # run a mission
    ros2 run mongla_planner mission --list            # list known missions
    ros2 run mongla_planner mission <name> --dry-run  # print its commands, send nothing
    ros2 run mongla_planner mission <name> --countdown 30   # tether window, 0 = none
    ros2 run mongla_planner mission --new mine --from pool_route   # copy to the deck

Every mission module under `mongla_planner.missions` exposes a
`run(mongla, log)` function where `mongla` is the `MonglaMission` DSL
wrapper. Drop a new `.py` file in that folder, expose `run`, and the
runner picks it up automatically -- no registry edit required.

The wrapper falls through to the raw `MonglaClient` for any attribute
it doesn't define (`__getattr__`) and still logs the one-line outcome,
so older missions that called `client.send('move_forward', ...)` keep
working unchanged.

This runner owns the rclpy lifecycle: init, build the client + DSL,
hand them to the mission's `run()`, then shutdown -- regardless of
whether the mission succeeded, raised, or was Ctrl+C'd. A mission failure or
an unconfirmed shutdown exits non-zero; only a confirmed disarm detaches the
manager's mission watchdog.
"""

import argparse
from pathlib import Path
import sys
import threading

import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions

from .client      import MonglaClient
from .mongla_dsl  import MonglaMission
from .missions    import deck_dir, discover
from . import blackbox, timed_mission

# Missions that dive in real water refuse to start without a depth floor: the
# competition runs, the control-only water stages, and the untethered out-and-back.
# Any other mission that states MAX_DEPTH_M is held to the same rule (preflight.run),
# so a deck copy under a new name keeps its guard.
DEPTH_GUARD_REQUIRED = ('sauvc_', 'wet_', 'out_and_back')


_ABORT_BANNER = """\
\033[1;31m
╔══════════════════════════════════════════════════════════════╗
║              ██  MISSION ABORT  ██                           ║
║                                                              ║
║   Ctrl-C received — cancelling, stopping thrusters, disarming.║
╚══════════════════════════════════════════════════════════════╝\033[0m"""

# NOT "Mongla will surface". This used to print a three-second "Surfacing
# in 3 ... 2 ... 1 ... done" countdown that waited on nothing and measured
# nothing, under a line promising the hull would rise on positive buoyancy. The
# net buoyancy of this hull has never been measured (CLAUDE.md §1: no material is
# assigned to any CAD part, so mass cannot be computed), and nothing on this path
# commands the board's SURFACE mode -- deliberately: an operator who hits Ctrl-C
# beside the pool wants the thrusters OFF, not driving the hull upward. So the
# terminal says what was done, and what it cannot know.
_AFTER_ABORT = """\
\033[33m  ▸ Thrusters commanded off. The hull rises only if it is positively
    buoyant, which has not been measured. Watch it; recover it by hand.\033[0m
\033[33m  ▸ Stand clear of the pool.\033[0m"""


def _try_step(label: str, fn, *, require_success: bool = False) -> bool:
    """Run fn(); print a colored result line. Returns True on success.

    A verb that RETURNS a refusal is a failure too. `disarm()` hands back the
    board's result rather than raising, so printing [OK] for "no exception"
    told the operator a disarm had taken when the board had refused it.
    """
    try:
        res = fn()
    except Exception as exc:
        print(f'  {label:<24s} \033[33m[--]\033[0m  ({exc!r})', file=sys.stderr)
        return False
    if (res is False or getattr(res, 'success', True) is False
            or (require_success and getattr(res, 'success', None) is not True)):
        msg = getattr(res, 'message', '') or 'no success confirmation'
        print(f'  {label:<24s} \033[31m[NO]\033[0m  ({msg})', file=sys.stderr)
        return False
    print(f'  {label:<24s} \033[32m[OK]\033[0m', file=sys.stderr)
    return True


def _safe_shutdown(mongla) -> bool:
    """Attempt stop and disarm, returning whether disarm was confirmed.

    Each step is isolated so a failed stop still attempts disarm. An absent or
    refused disarm result must keep the manager's watchdog attached.
    """
    _try_step('stop thrusters',       lambda: mongla.stop())
    return _try_step('disarm', lambda: mongla.disarm(), require_success=True)


def _abort_sequence(mongla, log, mission_name: str) -> bool:
    """Best-effort safety stop after KeyboardInterrupt.

    Order: cancel in-flight goal → stop → disarm.  Each step is isolated
    so a failure on stop() does not prevent attempting disarm().
    The manager's own EMERGENCY STOP banner fires independently via its
    own SIGINT handler; this banner is for the mission terminal.
    """
    print(_ABORT_BANNER, file=sys.stderr)

    # Cancel any goal the action client sent and is still waiting on. (Bounded;
    # usually already done by client.send()'s own Ctrl-C handler. The prior form
    # dereferenced `mongla._client` -> the rclpy ActionClient, never the
    # MonglaClient that holds the goal handle, so it was a silent no-op.)
    _try_step('cancel active goal', lambda: mongla.client.cancel_active())

    disarmed = _safe_shutdown(mongla)
    if disarmed:
        print(_AFTER_ABORT, file=sys.stderr)
    else:
        print('WARNING: Disarm is not confirmed. The manager watchdog remains '
              'attached for recovery; watch the vehicle.', file=sys.stderr)
    log.warn(f'mission "{mission_name}" aborted by user')
    return disarmed


def _build_parser(known):
    parser = argparse.ArgumentParser(prog='mission')
    parser.add_argument(
        'name', nargs='?',
        help=f'mission to run. Known: {sorted(known)}')
    parser.add_argument(
        '--list', action='store_true', help='list known missions and exit')
    parser.add_argument('--file', type=Path, help='run a version 1 timed-move JSON file')
    parser.add_argument('--check', action='store_true', help='validate --file and exit before connecting')
    parser.add_argument('--countdown', type=int, default=None,
                        help='disarmed tether removal window in seconds (0..120) for this run; '
                             '0 = none, for a tethered run. Default: the mission\'s own')
    parser.add_argument('--dry-run', action='store_true',
                        help='print every command the mission would send, check their order, '
                             'and send nothing (needs no vehicle)')
    parser.add_argument('--new', metavar='NAME',
                        help='copy a mission to the deck as NAME, to edit without a build')
    parser.add_argument('--from', dest='source', metavar='MISSION', default='pool_route',
                        help='the mission --new copies (default: pool_route)')
    parser.add_argument('--blackbox', action='store_true',
                        help='record this run alone into <run dir>/blackbox/ with a verdict '
                             '(also on for every mission named in ~/mongla/deck/blackbox)')
    parser.add_argument(
        '--allow-no-height', action='store_true',
        help='start even though flow has no floor (a bench run): every '
             'velocity interval is refused and localization drifts on the IMU')
    return parser


class MissionKeepAlive:
    """`/mongla/mission_alive` at 2 Hz while a mission runs (issue #13).

    The manager watches it: a mission that attached and then went silent for
    MISSION_SILENT_S with the vehicle armed is treated as DEAD -- abort, brake,
    SURFACE. A thread, not a timer, because the runner only spins inside verb
    waits and a long synchronous stretch must not read as death. `stop()` sends
    a clean detach only after the caller confirms disarm; otherwise silence
    leaves the manager responsible for recovery.
    """

    PERIOD_S = 0.5

    def __init__(self, node, name: str):
        from std_msgs.msg import String
        self._String = String
        self._pub = node.create_publisher(String, '/mongla/mission_alive', 10)
        self._name = str(name)
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True,
                                        name='mission_keepalive')

    def start(self):
        # A short mission can finish before the first periodic tick. Attach
        # immediately so an unconfirmed cleanup still has a watchdog owner.
        self._beat(self._name)
        self._thread.start()
        return self

    def _beat(self, data: str) -> None:
        try:
            self._pub.publish(self._String(data=data))
        except Exception:                          # noqa: BLE001 -- context gone
            pass

    def _run(self) -> None:
        while not self._stop.wait(self.PERIOD_S):
            self._beat(self._name)

    def stop(self, *, disarmed: bool) -> None:
        self._stop.set()
        self._thread.join(timeout=1.0)
        if disarmed:
            for _ in range(3):                    # best effort: a clean detach
                self._beat('')


class MissionText:
    """The mission as text, and where in it the vehicle is, for Batighor.

    An operator reading a map needs the plan beside it: which line of the
    mission sent the verb the manager runs now. The whole file is published
    once (helpers in it are part of the plan), and every verb sent publishes
    the line of that file it came from: the innermost frame in the file, so a
    task chained from another module reads as the line that called it.
    Best-effort, like the task topic: a report never stops a mission.
    """

    def __init__(self, node, name: str, fn):
        import inspect
        import json
        from rclpy.qos import DurabilityPolicy, QoSProfile
        from std_msgs.msg import String
        self._json, self._String = json, String
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._line = node.create_publisher(String, '/mongla/mission/line', latched)
        src = node.create_publisher(String, '/mongla/mission/source', latched)
        self.file = inspect.getsourcefile(fn) or ''
        try:
            with open(self.file) as f:
                text = f.read()
            first = inspect.getsourcelines(fn)[1]
        except (OSError, TypeError):
            text, first = '', 0
        src.publish(String(data=json.dumps(
            {'name': name, 'file': self.file, 'first_line': first, 'text': text})))

    def where(self, frame=None) -> int:
        """The line of the mission's file in the call stack, innermost; 0 if none."""
        import sys
        f = frame or sys._getframe(1)
        while f is not None:
            if f.f_code.co_filename == self.file:
                return f.f_lineno
            f = f.f_back
        return 0

    def on_send(self, cmd: str) -> None:
        try:
            import sys
            line = self.where(sys._getframe(1))
            if line:
                self._line.publish(self._String(data=self._json.dumps(
                    {'line': line, 'cmd': cmd})))
        except Exception:                          # noqa: BLE001 -- never stops a mission
            pass


def new_mission(name: str, source: str, missions) -> Path:
    """Copy mission `source` to the deck as `name`; never over an existing file."""
    import inspect
    if not (name.isidentifier() and name.islower()) or name.startswith('_'):
        raise ValueError(f'{name!r}: use lower-case letters, digits and _, starting with a letter')
    if source not in missions:
        raise ValueError(f'no mission {source!r} to copy. Known: {sorted(missions)}')
    target = deck_dir() / f'{name}.py'
    target.parent.mkdir(parents=True, exist_ok=True)
    text = Path(inspect.getsourcefile(missions[source])).read_text(encoding='utf-8')
    with open(target, 'x', encoding='utf-8') as f:      # 'x': refuse to overwrite
        f.write(text)
    return target


def counts_down(fn) -> bool:
    """Does the mission's own file open a tether window?"""
    import inspect
    try:
        return 'mongla.countdown(' in Path(inspect.getsourcefile(fn)).read_text(encoding='utf-8')
    except (OSError, TypeError):
        return False


def failure_chain(exc: BaseException) -> str:
    """Every error in the chain, the first cause first.

    A mission that ends in `finally: surface()` replaces its own error with the
    surface's when that raises too, and the operator then reads why the surface
    failed and never why the stage stopped. Python keeps the earlier one on
    `__context__` (or `__cause__`); this prints the whole chain.
    """
    chain, seen = [], set()
    e = exc
    while e is not None and id(e) not in seen:
        seen.add(id(e))
        chain.append(f'{type(e).__name__}: {e}')
        e = e.__cause__ or e.__context__
    return ' -> then '.join(reversed(chain))


def main(args=None):
    missions = discover()
    parser = _build_parser(missions)
    parsed = parser.parse_args(args)
    steps = None
    if parsed.countdown is not None and not 0 <= parsed.countdown <= 120:
        parser.error('--countdown is 0 to 120 seconds')
    if parsed.new:
        try:
            print(f'wrote {new_mission(parsed.new, parsed.source, missions)}')
        except (OSError, ValueError) as exc:
            parser.error(str(exc))
        print(f'edit it, then: ros2 run mongla_planner mission {parsed.new} --dry-run')
        return
    if parsed.file:
        if parsed.name or parsed.list or parsed.allow_no_height or parsed.dry_run:
            parser.error('--file accepts --check and --countdown (0–120 seconds)')
        try:
            steps = timed_mission.parse(parsed.file.read_text(encoding='utf-8-sig'))
        except (OSError, ValueError) as exc:
            parser.error(str(exc))
        if parsed.check:
            print(f'{parsed.file}: {len(steps)} valid timed steps')
            return
        parsed.name = parsed.file.name
    elif parsed.check:
        parser.error('--check requires --file; for a mission use --dry-run')

    if parsed.list or not parsed.name:
        for name in sorted(missions):
            print(name)
        sys.exit(0 if parsed.list else 2)

    if steps is None and parsed.name not in missions:
        print(f"Unknown mission '{parsed.name}'. Known: {sorted(missions)}",
              file=sys.stderr)
        sys.exit(2)

    if parsed.countdown and steps is None and not counts_down(missions[parsed.name]):
        parser.error(f'{parsed.name} has no mongla.countdown(...) line before arm, so '
                     '--countdown would do nothing. Add one.')
    if parsed.dry_run:
        from . import dry_run
        sys.exit(dry_run.run(parsed.name, missions[parsed.name], countdown=parsed.countdown))

    # NO rclpy SIGINT handler. rclpy's default one SHUTS THE CONTEXT DOWN on
    # Ctrl-C, so the abort path below cannot publish a cancel, stop or
    # disarm -- measured: `publisher's context is invalid`. Python's own
    # handler still raises KeyboardInterrupt; the context stays usable.
    box = None
    if blackbox.wanted(parsed.name, parsed.blackbox):
        try:
            box = blackbox.Blackbox(parsed.name).start()
            print(f'blackbox: recording to {box.dir}')
        except OSError as exc:
            print(f'WARNING: blackbox did not start ({exc}); the mission runs unrecorded',
                  file=sys.stderr)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node   = Node('mongla_mission_runner')
    log    = node.get_logger()
    client = MonglaClient(node)
    mongla = MonglaMission(client, log)
    mongla.countdown_s = parsed.countdown
    # Mission scripts call log('message') — wrap logger as a plain callable.
    log_fn = lambda msg: log.info(str(msg))

    exit_code = 0
    keepalive = None
    disarmed = False
    failure = ''
    try:
        client.wait_for_connection(timeout=15.0)
        keepalive = MissionKeepAlive(node, parsed.name).start()
        from . import preflight
        if steps is None:
            client.on_send = MissionText(node, parsed.name, missions[parsed.name]).on_send
            preflight.run(mongla, node, log, missions[parsed.name],
                          allow_no_height=parsed.allow_no_height,
                          require_depth_guard=parsed.name.startswith(DEPTH_GUARD_REQUIRED))
        else:
            preflight.timed_depth_guard(node, log, steps)
        log.info(f'=== mission "{parsed.name}" -- start ===')
        if steps is None:
            missions[parsed.name](mongla, log_fn)
        else:
            timed_mission.run_steps(mongla, steps, log_fn, countdown=parsed.countdown or 0)
        # Disarm on the SUCCESS path too (DSL-M2). A directly-runnable chunk
        # (task_bin / task_gate / task_slalom / task_return) only restores its
        # camera on exit -- run STANDALONE it would otherwise finish ARMED. Doing
        # it here makes the runner a UNIFORM safety net for EVERY mission however it
        # ends: missions that already disarm themselves (task_full_2026, demos) are
        # unaffected (disarm is idempotent + bounded by the client deadline). End of
        # run = disarmed, always. Chunks CHAINED inside a full run call each other
        # directly (not via the runner), so they are not disarmed between chunks.
        disarmed = _safe_shutdown(mongla)
        if disarmed:
            log.info(f'=== mission "{parsed.name}" -- complete OK ===')
        else:
            exit_code = 1
            log.error(f'mission "{parsed.name}" ended without a confirmed disarm; '
                      'manager watchdog remains attached for recovery')
    except KeyboardInterrupt:
        disarmed = _abort_sequence(mongla, log, parsed.name)
        exit_code = 130
    except Exception as exc:
        failure = failure_chain(exc)
        log.error(f'mission "{parsed.name}" FAILED: {failure}')
        # A mission that raised mid-flight leaves the sub ARMED (and possibly with
        # a heading lock streaming Ch4). Best-effort release+stop+disarm here so an
        # unhandled exception never ends with thrusters live or the lock driving
        # (the manager's emergency stop is the backstop, not the primary). This
        # runner backstop covers EVERY mission uniformly, so individual missions
        # need not each wrap their body in try/finally for safety.
        disarmed = _safe_shutdown(mongla)
        exit_code = 1
    finally:
        # AFTER the shutdown / abort sequences above: the manager must not see a
        # clean detach until the runner has already stopped and disarmed.
        if keepalive is not None:
            keepalive.stop(disarmed=disarmed)
        mongla.log_scoreboard(json_path='auto', mission=parsed.name)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        if box is not None:
            print(f'blackbox: {box.stop(exit_code, disarmed, failure)}')

    sys.exit(exit_code)


if __name__ == '__main__':
    main()
