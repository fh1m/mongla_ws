import json
from pathlib import Path
import runpy
from types import SimpleNamespace

import pytest

# This module's validation and command ordering can run on a machine without ROS.
timed_mission = SimpleNamespace(**runpy.run_path(str(
    Path(__file__).resolve().parents[1] / 'mongla_planner' / 'timed_mission.py')))


def file(*steps):
    return json.dumps({'version': 1, 'steps': steps})


class Driver:
    def __init__(self, fail=None):
        self.events = []
        self.fail = fail

    def __getattr__(self, name):
        def command(*args, **kwargs):
            self.events.append((name, args, kwargs))
            return SimpleNamespace(success=name != self.fail, message='test refusal')
        return command


def test_control_only_wait_and_signs_in_order():
    steps = timed_mission.parse(file(
        {'op': 'depth', 'meters': 0.3},
        *({'op': op, 'seconds': 2, 'thrust': .2}
          for op in ('forward', 'backward', 'left', 'right')),
        {'op': 'wait', 'seconds': 5},
        {'op': 'yaw', 'degrees': -15},
        {'op': 'yaw', 'degrees': 30},
        {'op': 'depth', 'meters': 0},
    ))
    driver = Driver()
    timed_mission.run_steps(driver, steps, lambda _: None, countdown=15)
    assert driver.events == [
        ('countdown', (15,), {}), ('arm', (), {}),
        ('set_depth', (-.3,), {}),
        *((verb, (2,), {'gain': 20}) for verb in ('move_forward', 'move_back', 'move_left', 'move_right')),
        ('pause', (5,), {}), ('yaw_left', (15,), {}), ('yaw_right', (30,), {}),
        ('set_depth', (0,), {}),
        ('surface', (), {}),
    ]


@pytest.mark.parametrize('step', [
    {'op': 'forward', 'seconds': 2, 'thrust': 0},
    {'op': 'wait', 'seconds': True}, {'op': 'wait', 'seconds': 56},
    {'op': 'depth', 'meters': -.2}, {'op': 'yaw', 'degrees': float('nan')},
    {'op': 'left', 'seconds': 2, 'thrust': .2, 'extra': 1},
    {'op': 'unknown'},
])
def test_invalid_later_step_refuses_entire_plan(step):
    with pytest.raises(ValueError, match='step 2'):
        timed_mission.parse(file({'op': 'wait', 'seconds': 5}, step))


def test_failed_wait_stops_before_next_step():
    driver = Driver(fail='pause')
    steps = timed_mission.parse(file({'op': 'wait', 'seconds': 5}, {'op': 'yaw', 'degrees': 20}))
    with pytest.raises(RuntimeError, match='step 1.*test refusal'):
        timed_mission.run_steps(driver, steps, lambda _: None)
    assert [event[0] for event in driver.events] == ['arm', 'pause']


def test_refused_arm_sends_no_step():
    driver = Driver(fail='arm')
    with pytest.raises(RuntimeError, match='arm was not confirmed'):
        timed_mission.run_steps(driver, [{'op': 'wait', 'seconds': 5}], lambda _: None)
    assert [event[0] for event in driver.events] == ['arm']


def test_a_step_that_fails_at_depth_surfaces_before_the_runner_disarms():
    driver = Driver(fail='move_forward')
    steps = timed_mission.parse(file({'op': 'depth', 'meters': .4},
                                     {'op': 'forward', 'seconds': 2, 'thrust': .3}))
    with pytest.raises(RuntimeError, match='step 2'):
        timed_mission.run_steps(driver, steps, lambda _: None)
    assert [e[0] for e in driver.events] == ['arm', 'set_depth', 'move_forward', 'surface']
