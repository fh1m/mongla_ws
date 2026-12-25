"""A process that dies mid-run comes back three times, then stays down.

Owner policy (2026-11-10), implemented once in `launch_respawn`: restart after
a delay, at most `MAX_RESTARTS` times; never restart a process that exited 0
or one that is stopping because launch itself is shutting down.

These run real processes under a real `LaunchService`, each appending a line to
a file when it starts, so the count is what launch actually did.
"""
from __future__ import annotations

import threading
from pathlib import Path

from launch import LaunchDescription, LaunchDescriptionSource, LaunchService
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, GroupAction,
                            IncludeLaunchDescription, Shutdown, TimerAction)
from launch.substitutions import LaunchConfiguration

from arati_runtime import launch_respawn
from arati_runtime.launch_respawn import respawning


def _starts(tmp_path: Path, exit_code: int, *, sleep_s: float = 0.0,
            max_restarts: int = 3, extra=()) -> int:
    log = tmp_path / 'starts'
    script = f'echo x >> {log}; sleep {sleep_s}; exit {exit_code}'

    def make():
        return ExecuteProcess(cmd=['sh', '-c', script], output='log')

    ls = LaunchService()
    ls.include_launch_description(LaunchDescription(
        [*respawning(make, 'the test process', max_restarts=max_restarts,
                     delay_s=0.05), *extra]))
    # Launch ends on its own once nothing is left running.
    guard = threading.Timer(20.0, ls.shutdown)
    guard.start()
    try:
        ls.run()
    finally:
        guard.cancel()
    return len(log.read_text().splitlines()) if log.exists() else 0


def test_a_crashing_process_runs_once_plus_three_restarts(tmp_path):
    assert launch_respawn.MAX_RESTARTS == 3
    assert _starts(tmp_path, exit_code=3) == 1 + 3


def test_the_limit_is_the_argument_not_a_hidden_constant(tmp_path):
    assert _starts(tmp_path, exit_code=1, max_restarts=1) == 2


def test_a_clean_exit_is_never_restarted(tmp_path):
    assert _starts(tmp_path, exit_code=0) == 1


def test_shutting_launch_down_restarts_nothing(tmp_path):
    # The process would crash, but launch is shut down while it runs: Ctrl-C
    # must stop the stack, not start a second copy of it.
    stop = TimerAction(period=0.5, actions=[Shutdown(reason='operator stop')])
    assert _starts(tmp_path, exit_code=3, sleep_s=5.0, extra=(stop,)) == 1


def test_an_included_files_own_argument_is_still_there_on_the_restart(tmp_path):
    """A Batighor node crashed, its restart asked for `bag_clock`, and launch stopped the manager (B-201)."""
    log, other = tmp_path / 'starts', tmp_path / 'other'

    def make():
        return ExecuteProcess(cmd=['sh', '-c', ['echo ', LaunchConfiguration('only_there'), f' >> {log}; exit 1']],
                              output='log')

    inner = IncludeLaunchDescription(LaunchDescriptionSource(LaunchDescription(
        [DeclareLaunchArgument('only_there', default_value='kept'), *respawning(make, 'a viewer', delay_s=0.05)])))
    manager = ExecuteProcess(cmd=['sh', '-c', f'sleep 2; echo alive > {other}'], output='log')
    ls = LaunchService()
    ls.include_launch_description(LaunchDescription([GroupAction([inner]), manager]))
    guard = threading.Timer(20.0, ls.shutdown)
    guard.start()
    try:
        assert ls.run() == 0
    finally:
        guard.cancel()
    assert log.read_text().split() == ['kept'] * 4
    assert other.exists(), 'the rest of the stack must outlive it'


def test_a_node_restarts_under_a_deck_file_that_sets_node_parameters(tmp_path):
    """The deck's `nodes:` reach every node by a list of files. The restart was handed that list as one string, looked for the file
    "/", and launch stopped the manager: one bad model name took the whole stack down (simulated, 2026-12-26)."""
    from unittest import mock

    from launch_ros.actions import Node, SetParametersFromFile
    log, other, deck, node = (tmp_path / n for n in ('starts', 'other', 'nodes.yaml', 'node'))
    deck.write_text('{}\n')
    node.write_text(f'#!/bin/sh\necho "$@" >> {log}\nexit 1\n')
    node.chmod(0o755)

    def make():
        return Node(package='arati_runtime', executable='node', output='log')
    manager = ExecuteProcess(cmd=['sh', '-c', f'sleep 2; echo alive > {other}'], output='log')
    ls = LaunchService()
    with mock.patch('launch_ros.substitutions.executable_in_package.ExecutableInPackage.perform', lambda *_: str(node)):
        ls.include_launch_description(LaunchDescription([
            SetParametersFromFile(str(deck)), *respawning(make, 'a node', delay_s=0.05), manager]))
        guard = threading.Timer(20.0, ls.shutdown)
        guard.start()
        try:
            assert ls.run() == 0
        finally:
            guard.cancel()
    rows = log.read_text().splitlines()
    assert len(rows) == 4 and all(str(deck) in row for row in rows)
    assert other.exists(), 'the rest of the stack must outlive it'
