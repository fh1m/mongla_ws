"""Every launch switch, and every pair of them, renders into a real node list.

`command_lint` proves a doc's `name:=value` is a DECLARED argument. That is not
the same as the launch working: a condition can raise on an unexpected string,
an OpaqueFunction can index a missing key, and two switches can each work alone
and fail together. None of that shows until someone types the line on the day.

So this walks the launch description the way `ros2 launch` does -- arguments,
conditions, groups, includes, opaque functions -- under every value of every
boolean switch and every choice, singly and in pairs, and stops at each Node:
it resolves the node's substitutions (name, executable, parameters) and records
it, but never starts a process. A combination that raises, or that produces no
`auv_manager_node`, fails here instead of on the deck.
"""
from __future__ import annotations

import itertools
import pathlib
import sys

import pytest
from launch import LaunchContext
from launch.actions import ExecuteProcess
from launch.launch_description_sources import get_launch_description_from_python_launch_file

ROOT = pathlib.Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'tools'))
from launch_render import BRINGUP, render, source_tree, switches  # noqa: E402


@pytest.fixture(autouse=True)
def _source_tree():
    """Resolve packages to src/, not install/ (see tools/launch_render.py).

    Injection-verified: deleting the flow node's condition in
    vision_pi.launch.py passed against install/ and fails here.
    """
    with source_tree():
        yield


def _switches():
    with source_tree():
        return switches()


SWITCHES = _switches()
SINGLES = [{k: v} for k, vals in SWITCHES.items() for v in vals]
PAIRS = [{a: va, b: vb}
         for a, b in itertools.combinations(sorted(SWITCHES), 2)
         for va in SWITCHES[a] for vb in SWITCHES[b]]


def test_the_switch_table_is_not_empty():
    # If argument parsing changed shape, everything below would pass vacuously.
    assert len(SWITCHES) >= 15, sorted(SWITCHES)


@pytest.mark.parametrize('args', [{}] + SINGLES,
                         ids=lambda a: ','.join(f'{k}={v}' for k, v in a.items()) or 'defaults')
def test_each_switch_alone_renders_and_starts_the_manager(args):
    nodes = render(args)
    assert 'arati_manager/start' in nodes, nodes


def test_every_pair_of_switches_renders():
    broken = []
    for args in PAIRS:
        try:
            render(args)
        except Exception as exc:  # noqa: BLE001 -- collect them all, report once
            broken.append(f'{args}: {type(exc).__name__}: {exc}')
    assert not broken, f'{len(broken)} of {len(PAIRS)} pairs fail:\n' + '\n'.join(broken[:20])


@pytest.mark.parametrize('args, executable', [
    ({'vision': 'true'}, 'arati_vision/detector_dual_node'),
    ({'vision': 'true', 'viewer': 'true'}, 'arati_vision/vision_display'),
    ({'localization': 'true'}, 'arati_localization/localization_node'),
])
def test_a_switch_starts_what_it_names(args, executable):
    """A switch that renders but starts nothing is the failure this repo keeps
    finding: a capability in no launch path."""
    assert executable in render(args)


@pytest.mark.parametrize('args, executable', [
    ({'vision': 'false'}, 'arati_vision/detector_dual_node'),
    ({'localization': 'false'}, 'arati_localization/localization_node'),
])
def test_a_switch_turned_off_starts_nothing(args, executable):
    assert executable not in render(args)


@pytest.mark.parametrize('flow', ['true', 'false'])
def test_the_flow_switch_reaches_the_vision_process(flow):
    """Flow runs inside the downward camera's process, so the switch is a
    parameter of that process, not an executable of its own."""
    procs = [p for n, p in render({'vision': 'true', 'flow': flow}, params=True)
             if n == 'arati_vision/detector_dual_node']
    assert procs, 'vision:=true started no vision process'
    assert all(p.get('flow') is (flow == 'true') for p in procs), \
        [p.get('flow') for p in procs]
    assert 'arati_vision/flow_node' not in render({'vision': 'true', 'flow': flow})


@pytest.mark.parametrize('args, cameras', [
    ({}, {'forward', 'downward'}),                  # the bottom camera's floor speed waits for no detector
    ({'dwn_detect': 'true'}, {None}),               # two detectors: one process, one open of the chip
    ({'split': 'false'}, {None}),
    ({'split': 'true', 'dwn_detect': 'true'}, {'forward', 'downward'}),
])
def test_each_camera_has_a_process_unless_both_detect(args, cameras):
    procs = [p for n, p in render({'vision': 'true', **args}, params=True)
             if n == 'arati_vision/detector_dual_node']
    assert {p.get('cameras') for p in procs} == cameras and len(procs) == len(cameras)


def _loaded_bringup():
    import importlib.util
    spec = importlib.util.spec_from_file_location('bringup_launch', BRINGUP)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


@pytest.mark.parametrize('cfg, named', [
    ({'vision': 'false', 'replay': 'true'}, 'replay:=true'),
    ({'vision': 'false', 'viewer': 'true'}, 'viewer:=true'),
    ({'vision': 'false', 'lock_class': 'gate'}, 'lock_class:=gate'),
])
def test_a_vision_only_switch_without_vision_is_named(cfg, named):
    """`viewer:=true` with vision off starts nothing; the launch says so."""
    assert named in _loaded_bringup().vision_only_ignored(cfg)


def test_with_vision_on_nothing_is_flagged():
    assert _loaded_bringup().vision_only_ignored(
        {'vision': 'true', 'viewer': 'true', 'lock_class': 'gate'}) == []


def test_flow_on_by_default_does_not_warn_a_bench_launch():
    """Flow is on by default; `vision:=false` must not then warn about a
    switch nobody typed."""
    assert _loaded_bringup().vision_only_ignored(
        {'vision': 'false', 'flow': 'true'}) == []


def test_the_warning_is_in_the_rendered_launch():
    """And it is wired: rendering `viewer:=true` with vision off emits the LogInfo."""
    from launch.actions import LogInfo
    ctx = LaunchContext()
    ctx.launch_configurations.update({'vision': 'false', 'viewer': 'true'})
    seen = []

    def walk(entities):
        for e in entities or ():
            cond = getattr(e, 'condition', None)
            if cond is not None and not cond.evaluate(ctx):
                continue
            if isinstance(e, ExecuteProcess):
                continue
            if isinstance(e, LogInfo):
                seen.append(''.join(getattr(m, 'text', str(m)) for m in e.msg))
                continue
            walk(e.visit(ctx))
    walk([get_launch_description_from_python_launch_file(str(BRINGUP))])
    assert any('viewer:=true has no effect' in m for m in seen), seen
