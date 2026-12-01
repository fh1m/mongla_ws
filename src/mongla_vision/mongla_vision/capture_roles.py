"""Explicit three-camera capture requests, without borrowing old hardware profiles."""
import json
import os
import re
from pathlib import Path

from mongla_vision.calibration.binding import calibration_for_profile

ROLES = ('forward', 'forward_right', 'downward')


def _usb_parent(device):
    """Physical USB attachment path when sysfs exposes it; never VID:PID.

    Two same-model cameras share VID:PID. Conversely, two V4L2 endpoints
    on one USB camera have different /dev paths but are not two cameras.
    """
    p = Path(os.path.realpath('/sys/class/video4linux/' + Path(device).name + '/device'))
    for parent in (p, *p.parents):
        if (parent / 'idVendor').is_file() and (parent / 'idProduct').is_file():
            return str(parent)
    return ''


def capture_plan(devices, modes, calibrations=None):
    """Node parameter records after all roles pass one admission check.

    Modes are requests, not measurements: ``WIDTHxHEIGHT@FPS:MJPG|YUYV``.
    Absent calibration is allowed for capture/calibration work and yields
    size-only CameraInfo. A named calibration must belong to its own role.
    """
    calibrations = calibrations or {}
    if set(devices) != set(ROLES) or set(modes) != set(ROLES):
        raise ValueError(f'capture_three needs exactly these roles: {ROLES}')
    plan, seen = [], {}
    for role in ROLES:
        device = str(devices[role]).strip()
        if not device.startswith('/dev/'):
            raise ValueError(f'{role}: supply an explicit /dev/ device path')
        resolved = os.path.realpath(device)
        attachment = _usb_parent(resolved)
        for key in (resolved, attachment):
            if not key:
                continue
            if key in seen:
                raise ValueError(f'{role} and {seen[key]} name the same camera: {key}')
            seen[key] = role

        mode = re.fullmatch(r'([1-9][0-9]*)x([1-9][0-9]*)@([1-9][0-9]*):(MJPG|YUYV)',
                            str(modes[role]).strip())
        if mode is None:
            raise ValueError(f'{role}: supply mode WIDTHxHEIGHT@FPS:MJPG or :YUYV '
                             'from the device mode inventory')
        width, height, fps = map(int, mode.group(1, 2, 3))
        fourcc = mode.group(4)
        if fourcc == 'YUYV' and width % 2:
            raise ValueError(f'{role}: YUYV needs an even pixel width')

        calibration = str(calibrations.get(role) or '').strip() or calibration_for_profile(role)
        if calibration:
            calibration = os.path.expanduser(calibration)
            try:
                with open(calibration) as stream:
                    cal = json.load(stream)
                applies = cal.get('applies_to') or []
                if not isinstance(applies, list) or (applies and role not in applies):
                    raise ValueError(f'applies_to {applies!r} does not name {role}')
                if cal.get('medium', 'air') != 'air':
                    raise ValueError('CameraInfo needs the air lens; a wet stereo fit '
                                     'belongs to its separate refractive geometry path')
            except (OSError, ValueError, AttributeError) as exc:
                raise ValueError(f'{role}: calibration {calibration!r}: {exc}') from exc

        plan.append({'source': 'v4l2', 'name': role, 'frame_id': role + '_optical',
                     'device_path': device, 'width': width, 'height': height,
                     'fps': fps, 'fourcc': fourcc, 'calibration': calibration})
    return plan
