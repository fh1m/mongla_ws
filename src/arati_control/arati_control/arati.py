#!/usr/bin/env python3
"""Arati -- one method per verb.

Every public method is a verb in `commands.COMMANDS` (and so a `Move.Goal.cmd`
value); the action server dispatches by name. Adding a verb is a row in
`commands.py` and a method here.

Two kinds of verb, and where each runs:

  * BOARD verbs -- move_*, yaw_*, turn, set_depth, stop, pause, style_roll.
    One `SROT_MOVE` to the board, which runs and brakes the motion in its own
    500 Hz loop. The host only waits, relays progress, and brakes on cancel.
    `surface` puts the board in its SURFACE mode.
  * HOST verbs -- arm, disarm, set_mode, head, fire, motor_test,
    mission_reset, calibrate_depth, calc_distance, vision_align, vision_move.
    A loop or a single message from here.

Every method returns a `Move.Result`. Every verb runs under `self.lock`, so one
runs at a time; `stop`, `surface` and `disarm` are let through the action
server's busy gate and signal abort first, so a running loop exits and frees
the lock within one tick.
"""

import math
import threading
import time
from contextlib import contextmanager

from arati_interfaces.action import Move

from .vision_verbs import VisionVerbs
from .localization_verbs import LocalizationVerbs
from .travel_verb import TravelVerb
from .around_verb import AroundVerb
from .drive_verb import DriveVerb
from .fc.base      import FireResult, FIRE_NOT_READY, FIRE_THRUSTER_FAULT, FIRE_DENIED
from .fc.base      import SUCCEEDED, FAILED, ABORTED
from .errors       import MovementError, NotArmedError
from . import line
from .channel import channel_number
from .seen import Teller
from .fc.srot_motion import SEEN_NO_MORE
from .motion_writers import make_writers, _interruptible_sleep


# Verbs that may run while disarmed. Every other verb refuses: the board drops
# motion demands while disarmed, so a motion verb would report success and
# move nothing.
_UNARM_SAFE = frozenset({'arm', 'stop', 'pause', 'set_mode', 'mission_reset', 'calibrate_depth',
                         'calc_distance', 'locate', 'start_at', 'travel', 'around'})

# Board verbs and the axis each one moves, for calc_distance's projection.
_BOARD_AXIS = {
    'move_forward': 'axial', 'move_back': 'axial',
    'move_left': 'lateral', 'move_right': 'lateral',
    'yaw_left': None, 'yaw_right': None, 'turn': None, 'set_depth': None,
    'stop': None, 'pause': None, 'style_roll': None,
}

# Verbs whose result reports the heading after; every other board verb
# reports the depth after.
_HEADING_VERBS = frozenset({'yaw_left', 'yaw_right', 'turn'})
_RELATIVE_TURNS = frozenset({'yaw_left', 'yaw_right'})


def _wrap_deg(d):
    return (d + 180.0) % 360.0 - 180.0


START_AGAIN_S = 3.0        # how long a measured leg is asked for again while the board waits for a camera speed
HOLD_REPORT_GAP_S = 0.35   # PH_V comes at 10 Hz; a longer silence is a hold not reported


def xy_held(reports, duration):
    """(held, why) for a pause: one flow-held point for the whole of it.

    `reports` are (host monotonic s, fc.hold_report dict) from the pause, in
    order. Held means reports cover the pause with no gap over
    HOLD_REPORT_GAP_S, every one HOLDING the same anchor, with no
    reacquisition: a re-taken point is a new origin, and the hull may be
    anywhere relative to the old one.
    """
    if not reports:
        return False, 'no flow hold reported (depth and heading only)'
    # The board in POS_HOLD reports that hold until the pause begins and again once
    # it ends: those are not the pause, and the span below still has to cover it.
    ours = [i for i, (_, r) in enumerate(reports) if r['kind'] == 'hold_move']
    if ours:
        reports = reports[ours[0]:ours[-1] + 1]
    kinds = {r['kind'] for _, r in reports}
    if kinds != {'hold_move'}:
        # A pause runs the board's HOLD move; a pos_hold or unknown kind is the
        # pilot's mode or a partial record, not this invocation (#811).
        return False, f'hold kind {sorted(kinds)}, not the pause\'s hold move'
    first, last = reports[0], reports[-1]
    anchors = {r['anchor'] for _, r in reports}
    if len(anchors) > 1 or last[1]['reacquisitions'] != first[1]['reacquisitions']:
        return False, (f'point re-taken {len(anchors) - 1} time(s), last loss '
                       f'{last[1]["loss"]}')
    bad = [r['state'] for _, r in reports if r['state'] != 'holding']
    if bad:
        return False, f'{len(bad)} report(s) not holding ({bad[-1]})'
    gaps = [b[0] - a[0] for a, b in zip(reports, reports[1:])]
    span = last[0] - first[0]
    if (gaps and max(gaps) > HOLD_REPORT_GAP_S) or span < float(duration) - 2 * HOLD_REPORT_GAP_S:
        return False, f'reports cover {span:.1f} of {float(duration):.1f} s'
    # Reports tick at 10 Hz whether or not the camera does: the point is held
    # only while new camera captures keep correcting it. No stretch of the
    # pause may go longer without one than the board's own camera age limit
    # (FLOW_MAX_AGE_S), measured from the host instant each capture first
    # appeared in a report (#811).
    from arati_control.fc import srot_protocol as sp
    seen, last_cap = [], None
    for t, r in reports:
        c = r.get('capture_board_s')
        if c is None or not math.isfinite(c):
            return False, 'a report without its camera capture time'
        if last_cap is not None and c < last_cap:
            return False, 'the camera capture time went back (board reset)'
        if c != last_cap:
            seen.append(t)
            last_cap = c
    starved = max([b - a for a, b in zip(seen, seen[1:])] + [last[0] - seen[-1], seen[0] - first[0]])
    if starved > sp.FLOW_MAX_AGE_S:
        return False, (f'{len(seen)} camera captures; none for {starved:.2f} s '
                       f'(the board allows {sp.FLOW_MAX_AGE_S:.2f} s)')
    return True, (f'anchor {first[1]["anchor"]}, sigma {last[1]["sigma_m"] * 100:.1f} cm '
                  f'at the end')


def _verb_error(cmd, final, start, target):
    """How far a board verb ended from what it was asked, in `final_value`'s
    units: metres (altitude frame, + is shallower than asked) for `set_depth`,
    degrees for a turn. NaN for a verb with no target, or a reading that is
    absent. It was 0.0 for every verb, so a `set_depth` 11 cm off logged
    `err=+0.000` (pool, 2026-12-15)."""
    try:
        target = float(target)
    except (TypeError, ValueError):
        return math.nan
    if cmd == 'set_depth':
        err = final - target
    elif cmd == 'turn':
        err = _wrap_deg(final - target)
    elif cmd in _RELATIVE_TURNS:
        err = _wrap_deg(final - (start + (target if cmd == 'yaw_right' else -target)))
    else:
        return math.nan
    return err if math.isfinite(err) else math.nan

# A relative turn wider than this is split into equal legs (`_relative_turn`):
# at 180 deg the board cannot tell which way to go. 120 makes 180 two 90s and
# 360 three 120s.
MAX_TURN_LEG_DEG = 120.0

# Depth readings older than this are not "the depth now". 2.0 s catches a real
# freeze with ~8x margin over 4 Hz jitter and never trips on normal telemetry.
_ATTITUDE_STALE_S = 2.0


def _fresh_depth(fc, *, since=None):
    """Finite current depth, with receipt evidence independent of the IMU."""
    sample = fc.get_depth_sample()
    if sample is None:
        return None
    depth, stamp = sample
    if (not math.isfinite(depth) or not math.isfinite(stamp)
            or not 0.0 <= time.monotonic() - stamp <= _ATTITUDE_STALE_S
            or (since is not None and stamp <= since)):
        return None
    return depth


class Arati(VisionVerbs, LocalizationVerbs, TravelVerb, AroundVerb, DriveVerb):
    """Serialised verb facade over the board driver.

    fc                    -- the board driver (`SrotFC`)
    log                   -- anything with .info/.warning/.error
    yaw_source            -- `BoardYaw`, or None to read `fc.get_attitude()`
    vision_state_provider -- camera name -> VisionState (injected by the manager
                             so this package stays rclpy-free)
    distance_provider     -- () -> DistanceState, for calc_distance
    localization_provider -- () -> the newest LocalizationState while fresh, else
                             None; for locate and go_to
    start_declarer        -- hands start_at's pose to localization
    travel_provider       -- () -> flow_path.Travel, the camera's path now; for travel
    around_provider       -- () -> (what stands around, the path now); for around
    payload               -- `SrotPayload`, or None when the payload is disabled
    """

    def __init__(self, fc, log, *, yaw_source=None, vision_state_provider=None,
                 distance_provider=None, payload=None,
                 localization_provider=None, travel_provider=None, around_provider=None,
                 start_declarer=None):
        self.fc                    = fc
        self.log                   = log
        # Reentrant, so a verb can call another scoped verb on the same thread.
        # Commands are still one at a time across threads.
        self.lock                  = threading.RLock()
        self.yaw_source            = yaw_source
        self.vision_state_provider = vision_state_provider
        self._distance_provider    = distance_provider
        self.localization_provider = localization_provider
        self.travel_provider       = travel_provider
        self.around_provider       = around_provider
        self.start_declarer        = start_declarer
        self._payload              = payload
        # calc_distance's projection axis: set by the LAST move_* verb.
        self._distance_axis        = 'axial'
        self.seen                  = Teller()
        # Cooperative abort: set by request_abort(), checked every loop tick,
        # cleared at the start of each verb so each starts fresh.
        self._abort_event          = threading.Event()
        # Counts aborts and is never reset. A payload sequence captures it when
        # scheduled and is cancelled once it moves, so a shot outlives an abort
        # only if no abort happened -- clearing `_abort_event` for the next verb
        # cannot revive it (issue #73).
        self._abort_generation     = 0
        self._abort_lock           = threading.Lock()
        self._command_local        = threading.local()
        # Live vision telemetry: the align/move loop writes the signed
        # from-centre px here each tick; the feedback pump reads it.
        self._vis_x = math.nan
        self._vis_y = math.nan
        self._vis_stamp = 0.0

    # ================================================================== #
    #  Abort and live telemetry                                           #
    # ================================================================== #

    def report_vision(self, x_px, y_px):
        """Loop callback: record the live signed target-from-centre px."""
        import time
        self._vis_x, self._vis_y = float(x_px), float(y_px)
        self._vis_stamp = time.monotonic()

    def vision_telemetry(self, fresh_s=0.5):
        """Latest ``(x_px, y_px)`` if reported within ``fresh_s``, else None."""
        import time
        if (time.monotonic() - self._vis_stamp) <= fresh_s:
            return (self._vis_x, self._vis_y)
        return None

    def request_abort(self):
        """Make every running loop exit at its next tick (called from the
        action server's cancel path, on another thread). Also cancels every
        payload shot not yet dispatched, for good."""
        with self._abort_lock:
            self._abort_generation += 1
            self._abort_event.set()

    @contextmanager
    def command_context(self, *, cancelled, abort_current=None):
        """Bind dispatch to its request, without depending on a ROS goal type.

        Capturing before dispatch closes the cancellation-before-entry race.
        The callable must remain true once that request's cancel is accepted.
        A later command may clear the shared event, but cannot revive this epoch.
        """
        previous = getattr(self._command_local, 'context', None)
        previous_abort = getattr(self._command_local, 'abort_current', None)
        if cancelled():
            raise MovementError('command admission revoked before context entry')
        self._command_local.context = (self._abort_generation, cancelled)
        self._command_local.abort_current = abort_current
        try:
            yield
        finally:
            self._command_local.context = previous
            self._command_local.abort_current = previous_abort

    def _begin_safety(self):
        """Abort under an atomic admission check, then guard each safety write.

        The manager callback holds only its short ownership lock; it performs
        no I/O and never takes the long-running command lock.
        """
        context = getattr(self._command_local, 'context', None)
        cancelled = context[1] if context is not None else (lambda: False)
        signal = getattr(self._command_local, 'abort_current', None)
        if signal is not None:
            if not signal():
                raise MovementError('safety command admission was superseded')
        else:
            if cancelled():
                raise MovementError('safety command admission was cancelled')
            self.request_abort()
        if context is not None:
            self._command_local.context = (self._abort_generation, cancelled)
        return cancelled

    @property
    def _abort_fn(self):
        """The callable loops poll -- True once abort is requested."""
        context = getattr(self._command_local, 'context', None)
        if context is None:
            return self._abort_event.is_set
        generation, cancelled = context
        return lambda: (self._abort_generation != generation
                        or self._abort_event.is_set() or cancelled())

    # ================================================================== #
    #  Board verbs -- one SROT_MOVE each                                  #
    # ================================================================== #

    def _board(self, cmd, on_progress=None, **kwargs):
        """Run one board verb: the board executes and brakes it.

        `on_progress(fraction)` relays the board's progress (the manager turns
        it into action feedback). The abort hook brakes the board on cancel.
        """
        with self._command_scope(cmd):
            axis = _BOARD_AXIS.get(cmd)
            if axis is not None:
                self._distance_axis = axis
            start = self._current_heading() if cmd in _RELATIVE_TURNS else math.nan
            res = self.fc.move(cmd, on_progress=on_progress,
                               abort_fn=self._abort_fn, **kwargs)
            final = (self._current_heading() if cmd in _HEADING_VERBS
                     else self._current_depth())
            return self._make_result(
                res.ok, res.reason, final_value=final,
                error_value=_verb_error(cmd, final, start, kwargs.get('target')),
                code=res.code)

    def move_forward(self, duration, gain=80.0, settle=0.0, on_progress=None):
        return self._board('move_forward', on_progress, duration=duration,
                           gain=gain, settle=settle)

    def move_back(self, duration, gain=80.0, settle=0.0, on_progress=None):
        return self._board('move_back', on_progress, duration=duration,
                           gain=gain, settle=settle)

    def move_left(self, duration, gain=80.0, settle=0.0, on_progress=None):
        return self._board('move_left', on_progress, duration=duration,
                           gain=gain, settle=settle)

    def move_right(self, duration, gain=80.0, settle=0.0, on_progress=None):
        return self._board('move_right', on_progress, duration=duration,
                           gain=gain, settle=settle)

    def move_arc(self, duration, target, gain=25.0, timeout=30.0, on_progress=None):
        """Run the board's native timed arc, with signed yaw rate in deg/s."""
        return self._board('move_arc', on_progress, duration=duration,
                           target=target, gain=gain, timeout=timeout)

    def move_distance(self, target, target_name='surge', speed_mps=0.2, timeout=30.0,
                      turn_deg=0.0, on_progress=None):
        res = self._board_when_fresh('move_distance', on_progress, target=target,
                                     target_name=target_name, speed_mps=speed_mps, timeout=timeout,
                                     turn_deg=turn_deg)
        if not getattr(res, 'success', True):
            res.message = f'{res.message}; {self._flow_diagnosis()}'
        return res

    def _board_when_fresh(self, verb, on_progress, **fields):
        """The board turns a leg down when the newest camera speed is a moment too old. The next one
        comes 70 ms later, so ask again for a while: nothing has moved yet."""
        until = time.monotonic() + START_AGAIN_S
        while True:
            res = self._board(verb, on_progress, **fields)
            if 'fresh velocity)' not in res.message or time.monotonic() > until or self._abort_fn():
                return res
            time.sleep(0.1)

    def go_to_seen(self, target_class, axes='aside', target=0.0, speed_mps=0.3, timeout=30.0,
                   on_progress=None):
        """Fly to where the board keeps `target_class` (`seen.py`). While it runs, that thing is told
        to the board from every picture the wire has room for."""
        self.before_going_to(target_class)
        number = self.seen.number(target_class)
        before, self.seen.wanted = self.seen.wanted, str(target_class).strip().lower()
        try:
            res = self._board_when_fresh('go_to_seen', on_progress, number=number, axes=axes,
                                         target=target, speed_mps=speed_mps, timeout=timeout)
        finally:
            self.seen.wanted = before
        if not res.success and SEEN_NO_MORE in res.message:
            res.message += f'; {self.seen.last_told(target_class)}'
        res.message += self._where_seen(target_class, number)
        return res

    def follow(self, way, speed_mps=0.3, timeout=120.0, target=None, bow='along', avoid=False, on_progress=None):
        """Swim a line of points as one smooth curve (`line.py`; the board does it)."""
        try:
            points, whence = self._line_of(way)
            if target is not None and math.isfinite(target):
                points = [points[0]._replace(depth=float(target)), *(p._replace(depth=math.nan) for p in points[1:])]
            why = line.refused(points)
            if why:
                raise ValueError(why)
        except ValueError as exc:
            return self._make_result(False, f'follow: {exc}', final_value=math.nan)
        long = line.length_m(points)
        self.log.info(f'[LINE ] {whence}: {len(points)} points, {long:.1f} m at {speed_mps:g} m/s, bow {bow}: {line.text(points)}')
        if long / max(float(speed_mps), 0.01) > float(timeout):
            return self._make_result(False, f'follow: {long:.1f} m at {speed_mps:g} m/s take longer than the {timeout:g} s allowed', final_value=math.nan)
        return self._board_when_fresh('follow', on_progress, line=line.items(points), speed_mps=speed_mps, timeout=timeout,
                                      bow=bow, avoid=bool(avoid))

    def _line_of(self, way) -> tuple:
        """`(points from the hull, what it is)` of a name or of points as text."""
        way = str(way).strip()
        if any(c.isdigit() for c in way.partition(',')[0]) and ',' in way:
            return line.parse(way), 'the line given'
        if self.ways_provider is None:
            raise ValueError(f'no map here to find {way!r} on')
        return self.ways_provider(way)

    ways_provider = None        # name -> (points from the hull, where it was found); the manager's map (node_told.py)

    def before_going_to(self, name) -> None:
        """The manager puts its map here (`node_seen._agree_on`): the board is set right before it goes."""

    def _where_seen(self, name, number) -> str:
        """Where the board keeps it, along the heading it HOLDS: the bow itself swings by degrees,
        and 10 degrees at 9 m read 2 m aside for a hull that had just lined up to 3 cm."""
        at = ((self.fc.board_targets() or {}).get('things') or {}).get(number)
        if at is None:
            return ''
        held, swing = getattr(self.fc.telemetry(), 'held_yaw_deg', math.nan), 0.0
        if math.isfinite(held):
            swing = math.radians(self._current_heading() - held)
        ahead = at.ahead_m * math.cos(swing) - at.right_m * math.sin(swing)
        right = at.right_m * math.cos(swing) + at.ahead_m * math.sin(swing)
        return (f'; {name} is {ahead:.2f} m ahead, {right:+.2f} m to the right '
                f'({at.sightings} sightings, the last {at.age_s:.1f} s ago)')

    def _flow_diagnosis(self) -> str:
        """What the board's flow receiver says, for a distance move that failed:
        the leg closes on that flow, so this is usually why (srot #230, #234)."""
        verdict = getattr(self.fc, 'board_velocity_verdict', lambda: '')()
        rec = getattr(self.fc, 'board_velocity_record', lambda: None)()
        if not verdict and rec is None:
            return 'the board says nothing about camera flow: none reached it, or its build does not count'
        out = f'flow at the board: {verdict or "no recent counts"}'
        if rec is not None and rec['receive_age_ms'] is not None:
            out += f', last sample {rec["receive_age_ms"]:.0f} ms old on arrival'
        return out

    def yaw_left(self, target, timeout=30.0, settle=0.0, on_progress=None,
                 *, yaw_rate_deg_s=0.0):
        return self._relative_turn('yaw_left', target, timeout, settle, on_progress,
                                   yaw_rate_deg_s=yaw_rate_deg_s)

    def yaw_right(self, target, timeout=30.0, settle=0.0, on_progress=None,
                 *, yaw_rate_deg_s=0.0):
        return self._relative_turn('yaw_right', target, timeout, settle, on_progress,
                                   yaw_rate_deg_s=yaw_rate_deg_s)

    def _relative_turn(self, verb, target, timeout, settle, on_progress, *, yaw_rate_deg_s=0.0):
        """A relative turn, in legs of at most MAX_TURN_LEG_DEG.

        The board picks a relative turn's direction from the sign of
        `wrapPi(target - yaw)`, which at 180 deg is +pi or -pi by float
        rounding and yaw noise: `yaw_right(180)` went clockwise half the time
        in a float32 simulation of the firmware (measured-bars §68). Past 180
        it goes the other way, and 360 completes at once. Equal legs, each
        well under 180, keep the direction the verb names.

        `timeout` applies to each leg. Only the last leg settles. A leg that
        fails ends the turn and says which leg; an abort between legs is
        honoured, because the next leg's command scope would clear it.
        """
        rate_field = {'yaw_rate_deg_s': yaw_rate_deg_s} if yaw_rate_deg_s != 0.0 else {}
        try:
            total = float(target)
        except (TypeError, ValueError):
            total = math.nan
        if not math.isfinite(total) or abs(total) <= MAX_TURN_LEG_DEG or abs(total) > 360.0:
            # One leg, or a bad target the verb table refuses with its own reason.
            return self._board(verb, on_progress, target=target,
                               timeout=timeout, settle=settle, **rate_field)
        with self._command_scope(verb):
            return self._relative_turn_legs(verb, total, timeout, settle, on_progress, **rate_field)

    def _relative_turn_legs(self, verb, total, timeout, settle, on_progress, **rate_field):
        # One immutable owner and command lock cover ALL legs. A newer command
        # cannot clear cancellation between two individually scoped board moves.
        n = math.ceil(abs(total) / MAX_TURN_LEG_DEG)
        start = self._current_heading()
        res = None
        for k in range(n):
            if self._abort_fn():
                return self._make_result(False, f'{verb} {total:+.0f} deg: aborted '
                                                f'after leg {k}/{n}', code=ABORTED)
            prog = None if on_progress is None else \
                (lambda f, k=k: on_progress((k + f) / n))
            res = self._board(verb, prog, target=total / n, timeout=timeout,
                              settle=settle if k == n - 1 else 0.0, **rate_field)
            if not res.success:
                res.message = f'{verb} {total:+.0f} deg, leg {k + 1}/{n}: {res.message}'
                return res
        # Each leg is measured from where the last one stopped, so their errors
        # add; the turn's error is against the heading it started from.
        res.error_value = _verb_error(verb, res.final_value, start, total)
        return res

    def turn(self, target, timeout=30.0, settle=0.0, on_progress=None,
                 *, yaw_rate_deg_s=0.0):
        rate_field = {'yaw_rate_deg_s': yaw_rate_deg_s} if yaw_rate_deg_s != 0.0 else {}
        return self._board('turn', on_progress, target=target,
                           timeout=timeout, settle=settle, **rate_field)

    def set_depth(self, target, timeout=0.0, settle=0.0, on_progress=None):
        res = self._board('set_depth', on_progress, target=target,
                          timeout=timeout, settle=settle)
        # The goal a later DEPTH_HOLD entry is compared against: the board holds
        # where it is on entry, never this (vision_verbs._depth_hold_entry_note).
        self.fc.depth_goal_alt = float(target) if getattr(res, 'success', False) else None
        return res

    def stop(self, on_progress=None):
        # A stop is a safety verb: shots still queued from the last align are
        # cancelled even when nothing was running for the gate to abort.
        self._begin_safety()
        # STOP invalidates other work, but is itself the newly admitted safety
        # operation. Rebase only this thread; old captured predicates stay dead.
        context = getattr(self._command_local, 'context', None)
        if context is not None:
            self._command_local.context = (self._abort_generation, context[1])
        return self._board('stop', on_progress)

    def pause(self, duration=2.0, require_xy=False, on_progress=None):
        """Hold for `duration` s. The board's timed hold can lose the point on
        flow, keep depth and heading and still end on time, so the result also
        says whether one point lasted throughout (fc.hold_reports_since): the
        same anchor in every report, none in NO_FLOW, reports with no gap.
        `require_xy` makes anything less a failure."""
        import time
        t0 = time.monotonic()
        res = self._board('pause', on_progress, duration=duration)
        since = getattr(self.fc, 'hold_reports_since', None)
        held, why = xy_held(since(t0) if since is not None else [], duration)
        res.message = f'{res.message}; xy {"held" if held else "NOT held"}: {why}'
        if require_xy and res.success and not held:
            res.success = False
        return res

    def style_roll(self, flips=1, timeout=20.0, on_progress=None):
        return self._board('style_roll', on_progress, flips=flips, timeout=timeout)

    def surface(self, timeout=60.0, wait=True):
        """Emergency surface: brake, then the board's SURFACE mode, then wait
        (up to `timeout` s) until the depth reads within SURFACED_M of zero.

        SURFACE is the board's own ascend-and-hold failsafe state -- the depth
        PID to 0 m, or an open-loop ascent when there is no depth sensor -- and
        the ONE mode the board never blocks for a missing barometer. Braked
        first: SURFACE alone does not abort a running movement primitive.

        It WAITS because a caller's next step is usually `disarm`, and a
        surface that returned the instant the mode took left the vehicle at
        depth: the disarm then cut thrust and buoyancy did the rest, slowly.
        `wait=False` is for the watchdog, which must not block its timer.

        Not under `self.lock`, and the abort is LEFT SET: SURFACE *is* the
        abort. The action server signals abort when surface arrives during
        another verb; clearing it here would let a vision loop keep driving
        and a queued shot still fire after the operator said "surface". The
        next verb clears it at its own entry. So the wait does not poll the
        abort flag -- it is bounded by `timeout` alone.
        """
        self.fc.depth_goal_alt = None   # a surfaced or disarmed hull has no depth goal
        import time
        cancelled = self._begin_safety()
        self.fc.stop_motion(abort_fn=cancelled)
        ok, reason = self.fc.set_mode('SURFACE', abort_fn=cancelled)
        if not ok:
            self.log.error(f'[ACT  ] surface FAILED: {reason}')
            return self._make_result(False, f'surface: could not engage SURFACE -- {reason}')
        if not wait:
            return self._make_result(True, 'surface: SURFACE engaged (not waiting)')
        deadline = time.monotonic() + max(0.0, float(timeout))
        depth = _fresh_depth(self.fc)
        while time.monotonic() < deadline:
            if cancelled():
                return self._make_result(False, 'surface: superseded while waiting')
            depth = _fresh_depth(self.fc)
            if depth is not None and depth >= -self.SURFACED_M:
                depth = self._to_the_top(depth, deadline, cancelled)
                return self._make_result(True, f'surface: at {depth:+.2f} m',
                                         final_value=depth)
            time.sleep(0.2)
        seen = 'depth unreadable' if depth is None else f'still at {depth:+.2f} m'
        self.log.warning(f'[ACT  ] surface: SURFACE engaged but {seen} after '
                         f'{float(timeout):.0f} s')
        # SURFACE is engaged and the board keeps ascending -- but the surface was
        # not SEEN, so this is not a success (safety rule 6: never claim a verb
        # worked without seeing the value it produced). It used to return True
        # here, and a mission's next step -- usually disarm, or "we are up, open
        # the hatch" -- ran on a hull still at depth. Nothing is undone by
        # failing: the board stays in SURFACE. (Cloud audit, 2026-11-07.)
        return self._make_result(
            False, f'surface: SURFACE engaged, but {seen} after '
                   f'{float(timeout):.0f} s -- the board is still ascending',
            final_value=math.nan if depth is None else depth)

    def _to_the_top(self, depth, deadline, cancelled) -> float:
        """Near the surface and still rising: wait until it rises no further, `TOP_S` at the most. What comes next is a disarm, and
        a run ends when the hull BREAKS the surface: cut off 6 cm under it, a heavy hull hung there and the run was never over
        (simulated, 2026-12-26). The board goes on up, and then holds it there."""
        best, since, end = depth, time.monotonic(), min(deadline, time.monotonic() + self.TOP_S)
        while time.monotonic() < end and time.monotonic() - since < self.NO_HIGHER_S and not cancelled():
            time.sleep(0.1)
            depth = _fresh_depth(self.fc)
            if depth is None:
                break
            if depth > best + 0.005:
                best, since = depth, time.monotonic()
        return best

    TOP_S, NO_HIGHER_S = 5.0, 1.0
    # Depth within this of zero counts as surfaced. Measured: zeroed at the float
    # line, the floating hull reads -0.01 to -0.04 m (2026-12-15) and -0.004 to
    # -0.007 m (2026-12-18), so 6 cm clears it with the 2 cm noise. The old 0.20
    # was a guess: on 2026-12-18 surface() returned at -0.17 to -0.18 m, the
    # mission disarmed, and the heavy hull sank (srot-integration.md, Third water).
    SURFACED_M = 0.06

    # ================================================================== #
    #  Arm / disarm / mode                                                #
    # ================================================================== #

    def arm(self, timeout=15.0):
        # A prior verb must finish its cancellation/neutral cleanup before
        # rearming. A new arm must never clear that verb's cancellation flag.
        with self._command_scope('arm'):
            accepted, reason = self.fc.arm(timeout, abort=self._abort_fn)
            return self._make_result(accepted, f'arm: {reason}')

    def disarm(self, timeout=20.0):
        """Signals abort first. Without it a `vision_align` kept streaming
        MANUAL_CONTROL into a board that would re-arm under it, and a queued
        shot still left the tube -- the one thing a disarm must prevent."""
        self.fc.depth_goal_alt = None   # a surfaced or disarmed hull has no depth goal
        cancelled = self._begin_safety()
        accepted, reason = self.fc.disarm(timeout, abort_fn=cancelled)
        return self._make_result(accepted, f'disarm: {reason}')

    def set_mode(self, target_name, timeout=8.0):
        if str(target_name).upper() == 'SURFACE':
            cancelled = self._begin_safety()
            accepted, reason = self.fc.set_mode(target_name, timeout, abort_fn=cancelled)
        else:
            with self._command_scope('set_mode'):
                accepted, reason = self.fc.set_mode(target_name, timeout,
                                                     abort_fn=self._abort_fn)
        return self._make_result(accepted, f'set_mode {target_name}: {reason}')

    # ================================================================== #
    #  Thrusters and payload                                              #
    # ================================================================== #

    def motor_test(self, target: float = 1.0, gain: float = 20.0,
                   duration: float = 2.0):
        """Spin ONE thruster, by index 1..8, at `gain` percent (negative =
        reverse) for `duration` s.

        This turns a thruster. Props off or the vehicle restrained, and a
        human on the kill switch. Refused outside MANUAL.

        It is the primitive under every per-thruster question: the thrust
        curve, which thruster is dead (an ESC frame count proves nothing --
        958 frames read 0 rpm with nothing attached), and whether a motor turns
        the way the mixer believes.

        The safety mechanism is the board's: the override expires when keep-alives
        stop. `SrotFC.motor_test` additionally disarms and requires confirmation
        on every admitted exit; expiry alone leaves the board armed.
        """
        try:
            motor = channel_number(target, low=1, high=8, name='motor')
        except ValueError as exc:
            return self._make_result(False, f'motor_test: {exc}')
        # Only MANUAL leaves every other output still. A mode that holds
        # attitude or depth runs its loops the moment the board is armed, so
        # a tilted hull on the bench turns other thrusters beside the one
        # under test and the test cannot say which output drives which.
        mode = self.fc.get_mode()
        if mode != 'MANUAL':
            return self._make_result(
                False, f'motor_test: the board is in {mode}, where its own '
                'loops turn other thrusters; set_mode MANUAL first')
        with self._command_scope('motor_test'):
            ok, reason = self.fc.motor_test(motor, float(gain), float(duration),
                                            abort_fn=self._abort_fn)
            return self._make_result(ok, f'motor_test: {reason}',
                                     final_value=float(motor))

    def fire(self, fire_channel: float):
        """Activate BOARD channel `fire_channel` (1..16) -- `DO_SET_SERVO
        param1`, the same n as `SERVO{n}_ROLE`. There is no host-side map:
        whether the channel is a payload switch or the on-board arm is read
        from the board, and a channel it calls PWM/arm is refused.

        The outcome code lands in `final_value`, so a mission can tell "fired"
        from "that channel is the arm" from "the link is down".
        """
        try:
            ch = channel_number(fire_channel)
        except ValueError as exc:
            return self._make_result(False, f'fire: {exc}', final_value=float(FIRE_DENIED))
        with self._command_scope('fire'):
            res = self._fire_payload(ch)
        label = self._payload.label(ch) if self._payload is not None else ''
        who = f'ch={ch}' + (f' ({label})' if label else '')
        return self._make_result(res.ok, f'fire: {who} {res.code_name}: {res.reason}',
                                 final_value=float(res.code))

    def _thruster_fault(self):
        """The reason to REFUSE a shot, or None to allow it.

        Refuse only on a known-bad thruster. `thruster_health()` returns None
        -- UNKNOWN -- whenever the board has not announced presence, which is
        every disarmed session. Refusing on UNKNOWN would make `fire()` a silent
        no-op at competition. UNKNOWN is logged loudly and allowed through; a
        torpedo that might miss beats one that never leaves the tube. A
        thruster that reported and then STOPPED, or turns the wrong way, means
        the hull cannot hold a firing solution: that is what this refuses.
        """
        try:
            ok_flag, reason = self.fc.thruster_health()
        except Exception as exc:          # a probe fault is not a hull fault
            self.log.warning(f'[FIRE ] thruster health unreadable ({exc}) -- allowing')
            return None
        if ok_flag is False:
            return reason
        if ok_flag is None:
            self.log.warning(f'[FIRE ] thruster health UNKNOWN -- firing anyway: {reason}')
        return None

    def _fire_payload(self, channel: int, *, abort_fn=None) -> FireResult:
        """Raw payload fire, no command scope -- for use inside vision verbs.
        Always a FireResult, so every caller can say WHY a shot did not happen."""
        fault = self._thruster_fault()
        if fault is not None:
            self.log.error(f'[FIRE ] REFUSED ch={channel} -- {fault}')
            return FireResult(FIRE_THRUSTER_FAULT, int(channel), fault)
        if not self.payload_ready:
            self.log.warning(f'[FIRE ] payload not ready ch={channel}')
            return FireResult(FIRE_NOT_READY, int(channel),
                              'payload disabled or link down')
        return self._payload.fire(channel, abort_fn=abort_fn or self._abort_fn)

    @property
    def payload_ready(self) -> bool:
        return self._payload is not None and self._payload.is_ready

    # ================================================================== #
    #  Reads                                                              #
    # ================================================================== #

    def _current_heading(self):
        """Heading in degrees, or NaN when there is no fresh one.

        Absence is NaN, never 0.0: 0.0 is north, and a mission that branches on
        a heading would act on it.
        """
        if self.yaw_source is not None:
            heading = self.yaw_source.read_yaw()
        else:
            attitude = self.fc.get_attitude()
            heading = attitude['yaw'] if attitude else None
        return math.nan if heading is None else float(heading)

    def head(self):
        """The heading now, in `final_value`, and the one the board is holding, in the
        message. Moves nothing. Fails, with NaN, when the board has given no fresh heading."""
        with self._command_scope('head'):
            heading = self._current_heading()
            if math.isnan(heading):
                return self._make_result(False, 'heading unavailable (no fresh attitude)',
                                         final_value=heading)
            held = self.fc.telemetry().held_yaw_deg
            told = f', holding {held:.1f}°' if math.isfinite(held) else ''
            return self._make_result(True, f'heading={heading:.1f}°{told}',
                                     final_value=heading, error_value=0.0)

    # ================================================================== #
    #  Mission state, depth zero, distance                                #
    # ================================================================== #

    def mission_reset(self):
        """Clear cross-goal state: the abort flag, any streamed demand, and
        re-zero the barometer if disarmed at the surface. First line of every
        mission."""
        with self._command_scope('mission_reset'):
            self._abort_event.clear()
            self._writers().neutral()
            self.log.info('[CMD  ] mission_reset -- abort cleared, demand neutral')
            # Best-effort: a failed re-zero logs loudly but must never break
            # the reset itself, so it does not raise here.
            try:
                self._run_baro_calibration(settle_s=2.5, strict=False)
            except Exception as exc:   # noqa: BLE001 -- reset must always complete
                self.log.warning(f'[BARO ] mission_reset calibration skipped: {exc!r}')
            # A run that ended in surface() leaves the board in SURFACE, where
            # every SROT_MOVE is refused, so the next mission would stop at its
            # first move. Starting a mission while DISARMED is the deliberate
            # exit that refusal asks for; armed in SURFACE (a failsafe, or a
            # surface mid-run) is never left here.
            if not self.fc.is_armed() and self.fc.get_mode() == 'SURFACE':
                # A leak also surfaces the board. The board refuses to arm into
                # one (arming.cpp), and this never leaves SURFACE while the host
                # reads it wet either.
                leak_state = getattr(self.fc, 'leak_state', None)
                if leak_state is not None and leak_state()[1] is True:
                    self.log.error('[MODE ] mission_reset: board in SURFACE with a LEAK '
                                   '-- staying in SURFACE')
                    return self._make_result(
                        False, 'mission_reset: LEAK -- the board stays in SURFACE')
                ok, why = self.fc.set_mode('STABILIZE', 8.0, abort_fn=self._abort_fn)
                if not ok:
                    self.log.error(f'[MODE ] mission_reset could not leave SURFACE: {why}')
                    return self._make_result(
                        False, f'mission_reset: board stays in SURFACE ({why}); every '
                               f'move will be refused')
                self.log.warning('[MODE ] mission_reset left SURFACE for STABILIZE (disarmed)')
                return self._make_result(True, 'mission_reset: completed, left SURFACE '
                                               'for STABILIZE')
            return self._make_result(True, 'mission_reset: completed')

    def calibrate_depth(self, settle_s=2.5):
        """Re-zero the barometer at the surface so depth reads 0 before a dive.

        The depth reading drifts +0.01..0.1 m between power-on and dive
        (temperature, weather). Sequence, each step checked: disarmed ->
        fresh pre-depth near the surface -> MAV_CMD_PREFLIGHT_CALIBRATION ->
        settle -> fresh post-depth near 0.
        """
        with self._command_scope('calibrate_depth'):
            return self._run_baro_calibration(settle_s=settle_s, strict=True)

    # Pre-cal depth beyond the surface bound means "not surfaced, or a baro
    # fault" -- normal drift is 0.01..0.1 m -- so it is refused rather than
    # zeroed at a bad reference (set_depth would then drive to the wrong
    # depth). Post-cal must land within the tolerance or the re-zero failed.
    _BARO_SURFACE_BOUND_M = 0.30
    _BARO_ZERO_TOL_M      = 0.05

    def _run_baro_calibration(self, *, settle_s, strict):
        """`strict` fails on any problem (the standalone verb); non-strict logs
        and returns (mission_reset must never break)."""
        # Unknown/stale disarm is not evidence that a reference reset is safe.
        armed = self.fc.armed_state()
        if armed is not False:
            why = 'armed' if armed else 'arm state unknown'
            self.log.warning(f'[BARO ] skip depth calibration -- {why}; '
                             'requires a fresh DISARMED heartbeat')
            return self._make_result(not strict, f'calibrate_depth: skipped ({why})')

        pre = _fresh_depth(self.fc)
        if pre is None:
            self.log.warning('[BARO ] skip -- no fresh depth reading')
            return self._make_result(not strict, 'calibrate_depth: no depth telemetry')
        if abs(pre) > self._BARO_SURFACE_BOUND_M:
            self.log.warning(
                f'[BARO ] REFUSE depth calibration -- pre-cal depth {pre:+.2f}m '
                f'exceeds surface bound {self._BARO_SURFACE_BOUND_M:.2f}m '
                f'(not surfaced or baro fault). NOT re-zeroing.')
            return self._make_result(
                not strict, 'calibrate_depth: not at surface', final_value=pre)

        self.log.info(f'[BARO ] depth re-zero: pre={pre:+.3f}m -- calibrating')
        if self._abort_fn() or self.fc.armed_state() is not False:
            return self._make_result(not strict,
                                     'calibrate_depth: cancelled or no longer confirmed disarmed')
        ok, reason = self.fc.calibrate_barometer()
        accepted_at = time.monotonic()
        if not ok:
            self.log.warning(f'[BARO ] calibration command failed: {reason}')
            return self._make_result(not strict,
                                     f'calibrate_depth: cmd {reason}', final_value=pre)

        _interruptible_sleep(max(0.0, settle_s), self._abort_fn)

        post = _fresh_depth(self.fc, since=accepted_at)
        if post is None:
            self.log.warning('[BARO ] post-cal depth unavailable -- cannot verify')
            return self._make_result(not strict,
                                     'calibrate_depth: unverified', final_value=pre)
        verified = abs(post) <= self._BARO_ZERO_TOL_M
        tag = 'OK' if verified else 'FAILED (post not ~0)'
        # Two call sites: rclpy refuses one line that changes severity.
        if verified:
            self.log.info(
                f'[BARO ] depth re-zero: pre={pre:+.3f}m -> post={post:+.3f}m  {tag}')
        else:
            self.log.warning(
                f'[BARO ] depth re-zero: pre={pre:+.3f}m -> post={post:+.3f}m  {tag}')
        return self._make_result(verified or not strict,
                                 f'calibrate_depth: {tag}', final_value=post)

    def calc_distance(self, phase='start'):
        """Downward optical-flow distance bracket.

        `phase='start'` latches the projection axis (from the last move_*
        verb) and resets the accumulator; `'stop'` freezes it and returns the
        metres in `final_value`. `stop` reports a FAILURE when the estimator
        is not publishing -- never a phantom 0 m.
        """
        with self._command_scope('calc_distance'):
            prov = self._distance_provider
            state = prov() if callable(prov) else prov
            if state is None:
                return self._make_result(
                    False, 'calc_distance: no distance node (flow:=false, or flow_node died)',
                    final_value=math.nan)
            if str(phase or 'start').strip().lower() == 'start':
                ok, msg = state.start(lateral=(self._distance_axis == 'lateral'))
                self.log.info(f'[DIST ] calc_distance start ({self._distance_axis}): {msg}')
                return self._make_result(bool(ok), f'calc_distance: {msg}', final_value=0.0)
            ok, msg, dist = state.stop()
            self.log.info(f'[DIST ] calc_distance stop: {dist:+.3f}m ({msg})')
            return self._make_result(bool(ok), f'calc_distance: {msg}',
                                     final_value=float(dist))

    # ================================================================== #
    #  Internals                                                          #
    # ================================================================== #

    def _writers(self):
        return make_writers(self.fc)

    @contextmanager
    def _command_scope(self, verb):
        """One verb at a time, a clean abort slate, and the disarmed gate."""
        with self.lock:
            previous = getattr(self._command_local, 'context', None)
            if previous is None:
                self._command_local.context = (self._abort_generation, lambda: False)
            generation, cancelled = self._command_local.context
            try:
                if generation != self._abort_generation or cancelled():
                    raise MovementError(f'{verb}: aborted before command entry')
                self._abort_event.clear()
                if verb not in _UNARM_SAFE:
                    armed = self.fc.armed_state()
                    if armed is None:
                        # The last heartbeat's armed bit says nothing about a
                        # board that has gone quiet; the verb would only time out.
                        raise NotArmedError(f'{verb}: no heartbeat from the board, so '
                                            f'armed or not is unknown -- check the link')
                    if not armed:
                        raise NotArmedError(f'{verb}: AUV is disarmed -- call arm() first')
                yield
            finally:
                self._command_local.context = previous

    def _send_neutral_and_settle(self, settle_time=0.6):
        """Zero the demand and let the hull settle (inside a verb)."""
        self._writers().neutral()
        _interruptible_sleep(settle_time, self._abort_fn)

    def _current_depth(self):
        attitude = self.fc.get_attitude()
        return float(attitude['depth']) if attitude else math.nan

    def _make_result(self, success, message, final_value=None, error_value=math.nan,
                     end_x_px=math.nan, end_y_px=math.nan,
                     fill_frac=0.0, elapsed_s=0.0, code=None):
        """A `Move.Result`; `final_value` defaults to the depth now (NaN when
        there is none -- absence is never 0.0, which is the surface).

        `error_value` is NaN unless the verb measured how far it ended from what
        it was asked: a 0.0 here read as "on target" for every host verb.

        `code` says how it ended (`fc.base`: SUCCEEDED .. ABORTED). A board
        move passes the board's own; everything else is SUCCEEDED or FAILED by
        `success`, which is all a host verb knows about itself."""
        result = Move.Result()
        result.success     = bool(success)
        result.code        = int(code if code is not None
                                 else (SUCCEEDED if success else FAILED))
        result.message     = str(message)
        result.final_value = float(
            final_value if final_value is not None else self._current_depth())
        result.error_value = float(error_value)
        result.end_x_px    = float(end_x_px)
        result.end_y_px    = float(end_y_px)
        result.fill_frac   = float(fill_frac)
        result.elapsed_s   = float(elapsed_s)
        return result
