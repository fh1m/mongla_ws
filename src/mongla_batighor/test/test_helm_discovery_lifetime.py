"""Helm's mission discovery is owned: it reports while the node lives, and
nothing it finishes afterwards reaches a destroyed node (#567).

Each case runs a real HelmNode under a real rclpy context. The list command is
a small script whose finish is held on a file, so the schedule is the test's.
"""
import json
import sys
import threading
import time

import pytest
import rclpy

import mongla_batighor.helm as helm_mod
from mongla_batighor.helm import HelmNode


def _script(tmp_path, body):
    p = tmp_path / 'list.py'
    p.write_text('import pathlib, sys, time\n' + body)
    return [sys.executable, str(p)]


def _wait_file(path):
    return f'while not pathlib.Path({str(path)!r}).exists():\n    time.sleep(0.02)\n'


@pytest.fixture
def ros():
    rclpy.init()
    yield
    if rclpy.ok():
        rclpy.shutdown()


def _helm(tmp_path, monkeypatch, cmd, **consts):
    monkeypatch.setattr(helm_mod, 'LIST_CMD', cmd)
    for k, v in consts.items():
        monkeypatch.setattr(helm_mod, k, v)
    node = HelmNode(log_path=tmp_path / 'helm.log')
    said = []
    real = node._log

    def log(**entry):
        said.append((node._closing.is_set(), entry.get('event', '')))
        real(**entry)
    node._log = log
    return node, said


def _until(cond, s=10.0):
    end = time.monotonic() + s
    while time.monotonic() < end and not cond():
        time.sleep(0.02)
    return cond()


def test_a_delayed_list_arrives(tmp_path, monkeypatch, ros):
    go = tmp_path / 'go'
    node, said = _helm(tmp_path, monkeypatch,
                       _script(tmp_path, _wait_file(go) + 'print("gate_run\\nflare")\n'))
    go.touch()
    assert _until(lambda: node.missions == ['flare', 'gate_run'])
    assert said == []
    node.destroy_node()


def test_a_failing_list_is_reported_while_the_node_lives(tmp_path, monkeypatch, ros):
    node, said = _helm(tmp_path, monkeypatch,
                       _script(tmp_path, 'sys.stderr.write("no runner"); sys.exit(3)\n'))
    assert _until(lambda: said)
    assert said[0][0] is False and 'exit 3' in said[0][1] and 'no runner' in said[0][1]
    node.destroy_node()


def test_a_list_that_hangs_times_out_and_says_so(tmp_path, monkeypatch, ros):
    node, said = _helm(tmp_path, monkeypatch, _script(tmp_path, 'time.sleep(60)\n'),
                       LIST_TIMEOUT_S=0.3)
    assert _until(lambda: said)
    assert 'TimeoutExpired' in said[0][1]
    assert node._list_proc.poll() is not None, 'the hung process was left running'
    node.destroy_node()


def test_destroying_during_discovery_stops_it_promptly(tmp_path, monkeypatch, ros):
    node, said = _helm(tmp_path, monkeypatch, _script(tmp_path, 'time.sleep(60)\n'))
    assert _until(lambda: node._list_proc is not None)
    t0 = time.monotonic()
    node.destroy_node()
    assert time.monotonic() - t0 < 3.0
    assert not node._list_thread.is_alive()
    assert node._list_proc.poll() is not None
    assert said == [], 'a killed list must not be reported on a destroyed node'


def test_a_failure_released_after_destruction_never_publishes(tmp_path, monkeypatch, ros):
    # The process outlives destroy_node's kill only if it already exited; hold
    # it on the barrier, destroy, then let it fail: nothing may be logged.
    go = tmp_path / 'go'
    node, said = _helm(tmp_path, monkeypatch,
                       _script(tmp_path, _wait_file(go) + 'sys.exit(4)\n'))
    assert _until(lambda: node._list_proc is not None)
    errors = []
    hook = threading.excepthook
    threading.excepthook = lambda a: errors.append(a.exc_value)
    try:
        node.destroy_node()
        go.touch()
        time.sleep(0.3)
    finally:
        threading.excepthook = hook
    assert said == [] and errors == []
    assert json.loads(json.dumps(node.missions)) == []
