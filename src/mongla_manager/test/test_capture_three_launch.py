"""Render the capture graph's real launch, without launching a camera or DDS."""
from pathlib import Path
import sys

import pytest

pytest.importorskip('launch_ros')

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'tools'))
from launch_render import render, source_tree  # noqa: E402

LAUNCH = ROOT / 'src/mongla_vision/launch/capture_three.launch.py'
ARGS = {'left_device': '/dev/capture-test-left', 'right_device': '/dev/capture-test-right',
        'down_device': '/dev/capture-test-down',
        'front_mode': '640x480@60:MJPG', 'down_mode': '640x480@30:YUYV'}


def test_three_camera_roles_and_modes_reach_camera_nodes(monkeypatch):
    monkeypatch.setenv('MONGLA_BRINGUP', 'none')
    with source_tree():
        nodes = render(ARGS, LAUNCH, params=True)
    assert [executable for executable, _ in nodes] == ['mongla_vision/camera_node'] * 3
    params = [params for _, params in nodes]
    assert [p['name'] for p in params] == ['forward', 'forward_right', 'downward']
    assert [p['device_path'] for p in params] == [ARGS[k] for k in (
        'left_device', 'right_device', 'down_device')]
    assert params[2]['fps'] == 30 and params[2]['fourcc'] == 'YUYV'


def test_launch_without_devices_and_modes_refuses_before_starting(monkeypatch):
    monkeypatch.setenv('MONGLA_BRINGUP', 'none')
    with source_tree(), pytest.raises(RuntimeError, match='explicit /dev/'):
        render({}, LAUNCH)


def test_two_roles_cannot_request_one_camera(monkeypatch):
    monkeypatch.setenv('MONGLA_BRINGUP', 'none')
    with source_tree(), pytest.raises(RuntimeError, match='same camera'):
        render({**ARGS, 'right_device': ARGS['left_device']}, LAUNCH)
