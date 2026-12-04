"""A Ctrl-C is a stop in every form Jazzy raises it, and nothing else is (#533).

Jazzy's SIGINT handler shuts the context down under the spinning executor. On
Kutum (2026-12-03, bringup on the bench board) the manager disarmed cleanly and
then exited 1 on `RCLError: failed to initialize wait set: the given context is
not valid`, because only ExternalShutdownException was treated as a stop.
"""
import threading

import pytest
import rclpy
from rclpy.context import Context
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor

from mongla_runtime.spin import spin_executor


class _Ex:
    def __init__(self, context, raises):
        self.context, self._raises = context, raises

    def spin(self):
        raise self._raises


@pytest.fixture
def ctx():
    c = Context()
    rclpy.init(context=c)
    yield c
    if c.ok():
        rclpy.shutdown(context=c)


def test_any_failure_after_the_context_went_down_is_a_stop(ctx):
    rclpy.shutdown(context=ctx)
    # The form seen on Kutum: rclpy raises RCLError, a RuntimeError subclass.
    spin_executor(_Ex(ctx, RuntimeError('the given context is not valid')))


@pytest.mark.parametrize('exc', [KeyboardInterrupt(), ExternalShutdownException()])
def test_the_two_named_forms_are_stops_even_before_shutdown_lands(ctx, exc):
    spin_executor(_Ex(ctx, exc))


def test_a_failure_while_the_context_is_up_is_a_fault(ctx):
    with pytest.raises(RuntimeError, match='real fault'):
        spin_executor(_Ex(ctx, RuntimeError('real fault')))


def test_a_real_executor_whose_context_is_shut_down_mid_spin_returns(ctx):
    node = rclpy.create_node('ctrl_c_probe', context=ctx)
    ex = SingleThreadedExecutor(context=ctx)
    ex.add_node(node)
    stopper = threading.Timer(0.3, lambda: rclpy.shutdown(context=ctx))
    stopper.start()
    done = threading.Event()

    def run():
        spin_executor(ex)
        done.set()
    t = threading.Thread(target=run, daemon=True)
    t.start()
    t.join(5.0)
    stopper.cancel()
    assert done.is_set(), 'spin_executor raised or hung after the context went down'
    ex.shutdown()
    node.destroy_node()
