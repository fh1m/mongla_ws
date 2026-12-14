"""`tether_bound`: which processes stop when the tether is pulled."""
import pytest

from mongla_runtime.tether import tether_bound

SSH = {'SSH_CONNECTION': '10.0.0.2 5000 10.0.0.3 22'}


@pytest.mark.parametrize('env,tty,ign,bound', [
    (SSH, True, False, True),                          # bare interactive ssh
    ({}, True, False, False),                          # local console / systemd
    ({**SSH, 'TMUX': '/tmp/tmux-1/default,1,0'}, True, False, False),
    ({**SSH, 'STY': '123.pts-0.kutum'}, True, False, False),
    (SSH, False, False, False),                        # setsid: no terminal
    (SSH, True, True, False),                          # nohup
])
def test_tether_bound(env, tty, ign, bound):
    why = tether_bound(env, has_tty=tty, sighup_ignored=ign)
    assert bool(why) is bound
    if bound:
        assert 'tmux' in why


def test_every_spinning_node_answers_whether_the_tether_kills_it(monkeypatch):
    """The manager builds its own executor, so a declaration made only in
    `spin()` never reached it: countdown() asked, got no answer, and the one
    process whose death ends the run went unchecked (BUGS.md B-155)."""
    rclpy = pytest.importorskip('rclpy')
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node
    from mongla_runtime import tether
    from mongla_runtime.spin import spin_executor
    monkeypatch.setattr(tether, 'tether_bound', lambda *a, **k: 'a bare ssh session')
    ctx = rclpy.Context()
    rclpy.init(context=ctx)
    nodes = [Node('mongla_manager', context=ctx), Node('second', context=ctx)]
    ex = MultiThreadedExecutor(context=ctx)
    try:
        for n in nodes:
            ex.add_node(n)
        monkeypatch.setattr(ex, 'spin', lambda: None)
        spin_executor(ex)
        for n in nodes:
            assert n.has_parameter(tether.PARAM), f'{n.get_name()} never declared it'
            assert n.get_parameter(tether.PARAM).value == 'a bare ssh session'
    finally:
        ex.shutdown()
        for n in nodes:
            n.destroy_node()
        rclpy.shutdown(context=ctx)
