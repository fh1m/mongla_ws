"""One place that decides which rclpy executor a Mongla node spins on.

rclpy's default executor rebuilds a wait set for every callback it delivers.
The events executor (Jazzy's `rclpy.experimental.EventsExecutor`, C++
underneath) is told by the middleware when something is ready. Measured on
Kutum with `tools/bench/executor_cost.py` (measured-bars 73): 0.037 ms of CPU
per callback against 0.251 ms for the default and 0.534 ms for the
multi-threaded one, and a publish-to-callback p99 of 0.07 ms against 0.35 ms.

It is single-threaded, so it fits a node whose callbacks return quickly. The
manager stays on the multi-threaded executor: its action callbacks block for
the length of a move while the telemetry and health timers keep running.

`MONGLA_EXECUTOR` chooses: `events` (the default), or `classic` for the
executor each node used before. Humble has no events executor, so a dev box
gets the classic one and says so once.

It lives in `mongla_runtime`, which imports nothing from Mongla, so every
node package can depend on it without a cycle.
"""
from __future__ import annotations

import os

ENV = 'MONGLA_EXECUTOR'
CHOICES = ('events', 'classic')


def choice(env=None) -> str:
    """The executor asked for; a value that is not a choice is refused."""
    value = (os.environ if env is None else env).get(ENV, 'events').strip().lower()
    if value not in CHOICES:
        raise ValueError(f'{ENV}={value!r}: expected one of {", ".join(CHOICES)}')
    return value


def make_executor(logger=None, classic=None, env=None):
    """The executor to spin on, and its name.

    `classic` builds the executor the caller used before (default: the
    single-threaded one). It is returned when `MONGLA_EXECUTOR=classic`, and
    when this rclpy has no events executor.
    """
    from rclpy.executors import SingleThreadedExecutor
    classic = classic or SingleThreadedExecutor
    if choice(env) == 'classic':
        return classic(), 'classic'
    try:
        from rclpy.experimental import EventsExecutor
    except ImportError:
        if logger is not None:
            logger.info('[EXEC ] this rclpy has no events executor (Humble); '
                        'spinning on the classic one')
        return classic(), 'classic'
    return EventsExecutor(), 'events'


def spin(*nodes, classic=None) -> None:
    """`rclpy.spin`, on the chosen executor, for one node or several."""
    ex, name = make_executor(nodes[0].get_logger(), classic)
    try:
        # Setup is inside the executor's lifetime: a node that fails to
        # register still gets the executor shut down (issue #366).
        for n in nodes:
            ex.add_node(n)
        nodes[0].get_logger().info(f'[EXEC ] spinning on the {name} executor')
        spin_executor(ex)
    finally:
        ex.shutdown()


def spin_executor(ex) -> None:
    """`ex.spin()`, where a Ctrl-C is a stop and every other failure still raises.

    Jazzy's SIGINT handler shuts the context down under the spinning executor.
    Usually that surfaces as ExternalShutdownException, but caught while the
    executor builds its wait set it is an RCLError ("the given context is not
    valid"): on Kutum the manager exited 1 that way after a clean disarm, and
    the launch reported it died. Either is a stop once the context is down; an
    exit 1 invites a restart. A failure while the context is still up is a
    real fault and is raised.

    Every node also declares here whether the tether kills it, because this is
    the one call no process skips: the manager and the two-camera detector
    build their own executor and never pass through `spin()` (BUGS.md B-155).
    """
    from rclpy.executors import ExternalShutdownException
    from .tether import declare
    for n in getattr(ex, 'get_nodes', list)():
        declare(n)
    try:
        ex.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        return
    except Exception:
        import rclpy
        if rclpy.ok(context=getattr(ex, 'context', None)):
            raise


def deaf_to_ctrl_c() -> None:
    """Ignore further SIGINT while a node tears down.

    A Ctrl-C in a terminal reaches every process twice: the terminal signals
    the whole process group, and `ros2 launch` forwards its own. The first
    stops the spin; the second landed inside `destroy_node()` and raised
    KeyboardInterrupt there, part-way through releasing what the node holds
    (on Kutum, 2026-11-19, inside the Hailo VDevice's `__exit__`), and the
    node exited -2, which the launch reports as a death. Call it first in the
    `finally` that tears down. The launch still escalates to SIGTERM and
    SIGKILL if a teardown hangs, so nothing can outlive a stop.
    """
    import signal
    import threading
    if threading.current_thread() is threading.main_thread():
        signal.signal(signal.SIGINT, signal.SIG_IGN)
