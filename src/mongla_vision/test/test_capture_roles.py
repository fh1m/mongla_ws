"""Three requested physical roles cannot silently collapse to one device."""
import json

import pytest

from mongla_vision import capture_roles as C


def _requests():
    return ({'forward': '/dev/capture-left', 'forward_right': '/dev/capture-right',
             'downward': '/dev/capture-down'},
            {'forward': '1920x1200@120:MJPG', 'forward_right': '1920x1200@120:MJPG',
             'downward': '640x480@60:YUYV'})


@pytest.fixture(autouse=True)
def _no_host_calibration(monkeypatch):
    monkeypatch.setattr(C, 'calibration_for_profile', lambda role: '')
    monkeypatch.setattr(C, '_usb_parent', lambda device: '')


def test_three_explicit_roles_keep_their_device_mode_and_optical_frame():
    plan = C.capture_plan(*_requests())
    assert [p['name'] for p in plan] == list(C.ROLES)
    assert [p['device_path'] for p in plan] == list(_requests()[0].values())
    assert [p['frame_id'] for p in plan] == [r + '_optical' for r in C.ROLES]
    assert (plan[0]['width'], plan[0]['height'], plan[0]['fps']) == (1920, 1200, 120)
    assert plan[2]['fourcc'] == 'YUYV'
    assert all(p['source'] == 'v4l2' and 'profile' not in p for p in plan)


@pytest.mark.parametrize('bad', ['', '0', '/tmp/left'])
def test_no_fallback_device_index(bad):
    devices, modes = _requests()
    devices['forward'] = bad
    with pytest.raises(ValueError, match='explicit /dev/'):
        C.capture_plan(devices, modes)


def test_aliases_of_one_video_endpoint_are_refused_before_any_node_starts(monkeypatch):
    devices, modes = _requests()
    real = C.os.path.realpath
    monkeypatch.setattr(C.os.path, 'realpath', lambda p: '/dev/video0'
                        if p in (devices['forward'], devices['forward_right']) else real(p))
    with pytest.raises(ValueError, match='same camera'):
        C.capture_plan(devices, modes)


def test_two_endpoints_on_one_usb_camera_are_not_two_physical_cameras(monkeypatch):
    monkeypatch.setattr(C, '_usb_parent', lambda device: '/sys/devices/usb1/1-3')
    with pytest.raises(ValueError, match='same camera'):
        C.capture_plan(*_requests())


@pytest.mark.parametrize('bad', ['', '120', '1920x1200@0:MJPG',
                               '1920x1200@120:GREY', '641x480@60:YUYV'])
def test_modes_are_explicit_supported_requests(bad):
    devices, modes = _requests()
    modes['downward'] = bad
    with pytest.raises(ValueError, match='mode|YUYV'):
        C.capture_plan(devices, modes)


def test_calibration_is_resolved_independently_for_each_role(monkeypatch, tmp_path):
    calls, files = [], {}
    for role in C.ROLES:
        path = tmp_path / (role + '.json')
        path.write_text(json.dumps({'applies_to': [role], 'medium': 'air'}))
        files[role] = str(path)

    def lookup(role):
        calls.append(role)
        return files[role]

    monkeypatch.setattr(C, 'calibration_for_profile', lookup)
    plan = C.capture_plan(*_requests())
    assert calls == list(C.ROLES)
    assert [p['calibration'] for p in plan] == list(files.values())


@pytest.mark.parametrize('data', [
    {'applies_to': ['pi_forward']},
    {'applies_to': 'forward'},
    {'applies_to': ['forward'], 'medium': 'water'},
])
def test_a_named_wrong_role_or_wet_lens_is_refused(data, tmp_path):
    path = tmp_path / 'wrong.json'
    path.write_text(json.dumps(data))
    with pytest.raises(ValueError, match='forward: calibration'):
        C.capture_plan(*_requests(), {'forward': str(path)})


def test_a_missing_named_calibration_is_not_an_implicit_size_only_request(tmp_path):
    with pytest.raises(ValueError, match='forward: calibration'):
        C.capture_plan(*_requests(), {'forward': str(tmp_path / 'absent.json')})


def test_a_missing_role_is_refused():
    devices, modes = _requests()
    devices.pop('forward_right')
    with pytest.raises(ValueError, match='exactly these roles'):
        C.capture_plan(devices, modes)
