"""Before a mission moves: does the velocity sensor have a floor, and is there a depth floor?

Two settings decide whether a run is safe and whether it can navigate, and
both used to be warnings the operator could scroll past:

  * Flow's height. Without the floor's depth (a course's `pool:`, or
    `pool_depth_m`), flow refuses every interval and localization drifts on
    the IMU alone. The run looks healthy and has no velocity. The runner now
    gives flow the course's floor first, then REFUSES to start while flow
    still has none, unless the operator says `--allow-no-height` (a bench run
    with no floor).
  * The depth floor (`shield_max_depth_m`, the course's `pool:`). Unset,
    nothing below the mission stops a dive past the pool. It stays a warning, because the deck may be
    a bench, but it is printed at every mission start until it is set.

The course is the mission's own `COURSE` if it names one, else the deck's
`course:` (in `~/arati/deck/bringup.yaml`). The decisions are pure functions
here; `run()` does the ROS half.
"""
from __future__ import annotations

import math
import sys
import time

# Flow states in which a run can measure velocity. 'survey, no position' scales
# on the middle of the surveyed floor with its spread in the covariance, until
# localization anchors to the pool.
HEIGHT_OK = ('tiles', 'dive', 'survey', 'survey, no position', 'pool_depth')


def height_decision(source, allow_no_height: bool) -> tuple[bool, str]:
    """(may start, what to say). `source` is flow's latched height source, or
    None when no flow node answered (flow:=false, or not up)."""
    if source is None:
        return True, ('WARNING: no flow node answered: this run has no velocity '
                      'sensor, and localization drifts on the IMU alone')
    if source in HEIGHT_OK:
        return True, f'ok flow height from {source}'
    if allow_no_height:
        return True, ('WARNING: flow has no floor and --allow-no-height was given: '
                      'every velocity interval will be refused this run')
    return False, ('ERROR: flow has no floor, so it would refuse every interval and '
                   'the run would navigate on the IMU alone. Name the venue\'s course '
                   '(course: in ~/arati/deck/bringup.yaml, or COURSE in the mission) '
                   'whose pool: gives depth_m or floor: points, or launch with '
                   'pool_depth_m:=<m>. A bench run with no floor: --allow-no-height.')


# A metric mission (METRIC = True: legs closed on measured distance) needs the
# camera's flow reaching the board, not only a height: a constant height passes
# the check above and still sends no control sample.
#
# The question is the board's own (#809): over the window, does the age of its
# newest camera sample ever reach the receiver's limit (FLOW_MAX_AGE_S, 0.4 s),
# past which a measured leg ends LOST_VELOCITY? That age, just before each new
# sample arrives, is (arrival of the next) - (capture of the last). A count of
# echoes answered a weaker question: 20 in 2 s was more than the producer can
# emit (one per >= 120 ms interval: at most 17), and 20 old captures in a burst
# would have passed it. The window is long enough to hold seven of the board's
# age limits, so one hiccup in the producer's schedule shows.
CONTROL_FLOW_WINDOW_S = 3.0


def _board_age_limit():
    from arati_control.fc import srot_protocol as sp
    return sp.FLOW_MAX_AGE_S


def control_flow_decision(status, samples, t_start: float, t_end: float) -> tuple[bool, str]:
    """(ok, line) for a metric mission.

    `status` is the uplink's latched status; `samples` the (capture_s,
    arrival_s) of each /arati/velocity_uplink echo heard in [t_start, t_end],
    on the host wall clock, in arrival order.
    """
    if not status or not str(status).startswith('sending camera flow'):
        return False, (f'ERROR: metric mission, but the velocity uplink says {status!r}: '
                       'the board would close every leg on no camera flow. Bring the '
                       'flow node up over a textured floor and check '
                       '/arati/velocity_uplink/status.')
    if 'the board is accepting' not in str(status):
        return False, (f'ERROR: metric mission, but the uplink says {status!r}: samples '
                       'are sent, and the board does not say it accepts them (VEL_OK '
                       'growing). Check /arati/velocity_uplink/status and the board\'s '
                       'VEL_REJ.')
    limit = _board_age_limit()
    distinct, dup = [], 0
    for cap, arr in samples:
        if distinct and cap <= distinct[-1][0]:
            dup += 1                       # the same or an older capture: no new evidence
            continue
        distinct.append((cap, arr))
    if not distinct:
        return False, (f'ERROR: metric mission, but no flow sample reached the board in '
                       f'{t_end - t_start:.0f} s.')
    worst, where = distinct[0][1] - t_start, 'before the first sample'
    for (c0, _), (_, a1) in zip(distinct, distinct[1:]):
        if a1 - c0 > worst:
            worst, where = a1 - c0, f'at {c0 - t_start:.1f} s'
    if t_end - distinct[-1][0] > worst:
        worst, where = t_end - distinct[-1][0], 'at the end of the window'
    extra = f', {dup} repeated' if dup else ''
    if worst >= limit:
        return False, (f'ERROR: metric mission, but the board\'s camera sample would reach '
                       f'{worst:.2f} s old {where} (its limit is {limit:.2f} s; '
                       f'{len(distinct)} distinct samples in {t_end - t_start:.0f} s{extra}): '
                       'a measured leg would end LOST_VELOCITY.')
    return True, (f'ok control flow: {len(distinct)} distinct samples in '
                  f'{t_end - t_start:.0f} s, the board\'s sample never older than '
                  f'{worst:.2f} s ({where}; limit {limit:.2f} s){extra}')


def _flow_samples(node, seconds: float):
    """(capture_s, arrival_s) of each /arati/velocity_uplink echo, and the window."""
    import rclpy
    from geometry_msgs.msg import TwistWithCovarianceStamped
    got = []

    def on(m):
        got.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, time.time()))

    sub = node.create_subscription(TwistWithCovarianceStamped, '/arati/velocity_uplink', on, 50)
    t0 = time.time()
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.02)
    node.destroy_subscription(sub)
    return got, t0, time.time()


def shield_warning(floor_m) -> str:
    """'' when a depth floor is set, else the line to print at every start."""
    try:
        f = float(floor_m)
    except (TypeError, ValueError, OverflowError):
        f = 0.0
    if math.isfinite(f) and f > 0.0:
        return ''
    return ('WARNING: no depth floor. shield_max_depth_m is unset, so nothing below '
            'the mission stops a dive past the pool. Set pool: shield_max_depth_m '
            'in the venue\'s course, ~/arati/deck/courses/<name>.yaml.')


def mission_const(mission_fn, name: str):
    """A constant of the mission's own file, or None.

    Read from the function's globals: a mission loaded by path (the deck, the
    source tree) is not in `sys.modules`, and looking there skipped its
    MAX_DEPTH_M without a word.
    """
    mod = sys.modules.get(getattr(mission_fn, '__module__', ''), None)
    if hasattr(mod, name):
        return getattr(mod, name)
    return getattr(mission_fn, '__globals__', {}).get(name)


def mission_depth_bound(mission_fn):
    """The mission module's `MAX_DEPTH_M` (positive metres), else None."""
    try:
        b = float(mission_const(mission_fn, 'MAX_DEPTH_M'))
    except (TypeError, ValueError, OverflowError):
        return None
    return b if math.isfinite(b) and b > 0.0 else None


# The worst overshoot of six dives in water (measured-bars 124). A depth floor closer than
# this to a mission's own depth surfaces the hull in the middle of it.
SHIELD_MARGIN_M = 0.12


def refuse_a_shallow_shield(limit: float, mission_fn) -> None:
    """Raise when the depth floor would end the mission at the depth it dives to.

    `DIVES_TO_M` is the deepest `set_depth` of a mission, positive metres. A dry run cannot
    read it off a mission that uses the cameras.
    """
    dives = mission_const(mission_fn, 'DIVES_TO_M')
    if dives is not None and limit < float(dives) + SHIELD_MARGIN_M - 1e-6:
        raise RuntimeError(
            f'preflight refused: this mission dives to {float(dives):.2f} m and '
            f'shield_max_depth_m is {limit:.2f} m, so the manager would surface the vehicle '
            f'part way. It needs {float(dives) + SHIELD_MARGIN_M:.2f} m or more: a dive '
            f'overshoots by up to {SHIELD_MARGIN_M:.2f} m.')


def course_for(mission_fn) -> str:
    """The mission module's `COURSE`, else the deck's `course:`, else ''."""
    c = mission_const(mission_fn, 'COURSE')
    if isinstance(c, str) and c.strip():
        return c.strip()
    return deck_course()


def deck_course() -> str:
    """`course:` from the deck file, or ''."""
    try:
        import yaml
        from arati_runtime.launch_defaults import config_path
        path = config_path()
        if path is None:
            return ''
        raw = yaml.safe_load(path.read_text()) or {}
        c = raw.get('course')
        return str(c).strip() if c else ''
    except Exception:                                    # noqa: BLE001
        return ''


def _latched_string(node, topic: str, timeout: float, *, good=()):
    """Last value on a latched String topic within `timeout`, or None.

    Returns early on a value in `good`. Flow re-publishes its height source
    once a second on change, so right after `use_course` the latched value
    can still be the old one; listening to the end of `timeout` catches the
    new one.
    """
    import rclpy
    from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
    from std_msgs.msg import String
    got = []
    sub = node.create_subscription(
        String, topic, lambda m: got.append(m.data),
        QoSProfile(depth=1, reliability=QoSReliabilityPolicy.RELIABLE,
                   durability=QoSDurabilityPolicy.TRANSIENT_LOCAL))
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline and not (got and got[-1] in good):
        rclpy.spin_once(node, timeout_sec=0.05)
    node.destroy_subscription(sub)
    return got[-1] if got else None


def _manager_param(node, name: str, timeout: float = 2.0):
    import rclpy
    from rcl_interfaces.srv import GetParameters
    cli = node.create_client(GetParameters, '/arati_manager/get_parameters')
    try:
        if not cli.wait_for_service(timeout_sec=timeout):
            return None
        fut = cli.call_async(GetParameters.Request(names=[name]))
        rclpy.spin_until_future_complete(node, fut, timeout_sec=timeout)
        res = fut.result()
        if res is None or not res.values:
            return None
        return res.values[0].double_value
    finally:
        node.destroy_client(cli)


def timed_depth_guard(node, log, steps):
    """Control-only files use the manager depth guard without requiring optical flow."""
    deepest = max((s['meters'] for s in steps if s['op'] == 'depth'), default=0)
    limit = _manager_param(node, 'shield_max_depth_m')
    warning = shield_warning(limit)
    if warning:
        if deepest > 0:
            raise RuntimeError('Timed mission dive refused. ' + warning)
        log.warning(warning)
    elif deepest > float(limit):
        raise RuntimeError(f'Timed mission depth {deepest:g} m exceeds the manager guard {limit:g} m')


def run(arati, node, log, mission_fn, *, allow_no_height: bool,
        require_depth_guard: bool = False) -> None:
    """Give flow the course's floor, then refuse a run flow cannot scale."""
    limit = _manager_param(node, 'shield_max_depth_m')
    warn = shield_warning(limit)
    if not warn:
        # A limit that is set is not one that fits: a floor surveyed for a
        # deeper pool still lets the hull past this mission's water (#605).
        bound = mission_depth_bound(mission_fn)
        if bound is not None and float(limit) > bound:
            raise RuntimeError(
                f'preflight refused: shield_max_depth_m {float(limit):.2f} m is deeper '
                f'than this mission allows ({bound:.2f} m, its MAX_DEPTH_M). Set the '
                f'venue\'s surveyed limit for this lane.')
        refuse_a_shallow_shield(float(limit), mission_fn)
        log.info(f'[PRE  ] depth floor {float(limit):.2f} m (manager shield_max_depth_m'
                 + (f'; mission allows {bound:.2f} m)' if bound is not None else ')'))
    if warn:
        if require_depth_guard or mission_depth_bound(mission_fn) is not None:
            raise RuntimeError(
                'preflight refused: the manager did not report an active '
                'finite positive shield_max_depth_m. Set and verify the surveyed '
                'test-lane limit before running. Flow height is not a depth guard.')
        log.warning(warn)
    course = course_for(mission_fn)
    if course:
        arati.use_course(course)
    else:
        log.info('[PRE  ] no course named (mission COURSE or the deck\'s course:)')
    src = _latched_string(node, '/arati/flow/height_source', 2.5, good=HEIGHT_OK)
    ok, msg = height_decision(src, allow_no_height)
    # Two call sites: rclpy refuses one line that changes severity.
    if msg.startswith('ok'):
        log.info(f'[PRE  ] {msg}')
    elif ok:
        log.warning(f'[PRE  ] {msg}')
    else:
        log.error(f'[PRE  ] {msg}')
    if not ok:
        raise RuntimeError(msg)
    if mission_const(mission_fn, 'METRIC'):
        status = _latched_string(node, '/arati/velocity_uplink/status', 2.5)
        samples, t0, t1 = _flow_samples(node, CONTROL_FLOW_WINDOW_S)
        ok, msg = control_flow_decision(status, samples, t0, t1)
        # Two call sites: rclpy refuses one line that changes severity.
        if ok:
            log.info(f'[PRE  ] {msg}')
        else:
            log.error(f'[PRE  ] {msg}')
        if not ok:
            raise RuntimeError(msg)
