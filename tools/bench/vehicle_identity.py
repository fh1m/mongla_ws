#!/usr/bin/env python3
"""Collect passive local identity evidence on Kutum without opening serial ports.

    python3 tools/bench/vehicle_identity.py --output /tmp/vehicle-identity.json \
        --camera forward=/dev/v4l/by-id/LEFT --camera forward_right=/dev/v4l/by-id/RIGHT \
        --camera downward=/dev/v4l/by-id/DOWN --board /dev/serial/by-id/BOARD

Device paths are explicit. No discovery candidate is promoted to an installed
role. This records OS, USB/V4L2 and deployed-source observations; a board/ESC
firmware identity, electrical timing or a full-load mission result needs its
own measurement. No arming, parameter writes, camera mode writes or flashing.
"""
from __future__ import annotations

import argparse
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import platform
import shutil
import stat
import subprocess
import time

ROOT = Path(__file__).resolve().parents[2]
ROLES = ('forward', 'forward_right', 'downward')


def command(arguments: list[str], *, timeout: float = 8.0) -> dict:
    """Record unavailable/failed/timed-out probes instead of inventing a value."""
    if shutil.which(arguments[0]) is None:
        return {'command': arguments, 'status': 'unavailable'}
    started = time.monotonic()
    try:
        result = subprocess.run(arguments, text=True, capture_output=True,
                                timeout=timeout, check=False)
        return {'command': arguments, 'status': 'observed' if result.returncode == 0 else 'failed',
                'exit_code': result.returncode, 'elapsed_s': time.monotonic() - started,
                'stdout': result.stdout[:131072], 'stderr': result.stderr[:16384],
                'truncated': len(result.stdout) > 131072 or len(result.stderr) > 16384}
    except subprocess.TimeoutExpired:
        return {'command': arguments, 'status': 'timed_out',
                'elapsed_s': time.monotonic() - started}
    except OSError as exc:
        return {'command': arguments, 'status': 'failed', 'error': str(exc)}


def file_observation(path: Path, *, contents: bool = True) -> dict:
    try:
        data = path.read_bytes()
    except OSError as exc:
        return {'path': str(path), 'status': 'unavailable', 'error': str(exc)}
    record = {'path': str(path), 'status': 'observed', 'bytes': len(data),
              'sha256': hashlib.sha256(data).hexdigest()}
    if contents:
        record['text'] = data[:16384].decode(errors='replace').rstrip('\x00\n')
        record['truncated'] = len(data) > 16384
    return record


def camera_roles(values: list[str]) -> dict[str, str]:
    roles = {}
    for value in values:
        role, separator, device = value.partition('=')
        if not separator or role not in ROLES or not device:
            raise ValueError('camera must be ROLE=/dev/path for a declared role')
        if role in roles:
            raise ValueError(f'duplicate role: {role}')
        path = Path(device)
        if not path.is_absolute() or not path.is_relative_to('/dev'):
            raise ValueError('camera path must be an explicit absolute /dev path')
        roles[role] = str(path)
    resolved = [str(Path(device).resolve()) for device in roles.values()]
    if len(set(resolved)) != len(resolved):
        raise ValueError('two camera roles resolve to the same device')
    return roles


def device_observation(device: str, *, camera: bool) -> dict:
    path = Path(device)
    record = {'requested_path': device, 'resolved_path': str(path.resolve())}
    try:
        metadata = path.stat()
        if not stat.S_ISCHR(metadata.st_mode):
            return {**record, 'status': 'not_a_character_device'}
    except OSError as exc:
        return {**record, 'status': 'unavailable', 'error': str(exc)}
    record['status'] = 'observed_device_node'
    record['udev'] = command(['udevadm', 'info', '--query=property', '--name', device])
    if camera:
        record['v4l2_reported_state'] = command(['v4l2-ctl', '--device', device, '--all'])
        record['v4l2_advertised_modes'] = command(
            ['v4l2-ctl', '--device', device, '--list-formats-ext'])
        record['mode_limit'] = 'advertised/reported modes are not measured delivered fps or exposure'
    else:
        record['firmware_identity'] = 'unverified: serial port was not opened'
    return record


def collect(roles: dict[str, str], board: str | None, calibrations: list[Path]) -> dict:
    started = time.monotonic()
    report = {
        'schema': 'mongla.passive-identity.v1',
        'recorded_utc': datetime.now(timezone.utc).isoformat(),
        'observation_scope': 'local host OS and explicitly supplied device paths',
        'hardware_qualified': False,
        'host': {'machine': platform.machine(), 'kernel': platform.release(),
                 'python': platform.python_version()},
        'system': [file_observation(Path(p)) for p in
                   ('/etc/os-release', '/proc/device-tree/model',
                    '/sys/firmware/devicetree/base/serial-number')],
        'source': {
            'collector_sha256': hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
            'head': command(['git', '-C', str(ROOT), 'rev-parse', 'HEAD']),
            'tracked_changes': command(['git', '-C', str(ROOT), 'status', '--porcelain',
                                        '--untracked-files=no']),
        },
        'topology': {
            'usb': command(['lsusb', '-t']),
            'pci': command(['lspci', '-nnk']),
            'hailo_scan': command(['hailortcli', 'scan']),
            'raspberry_pi_throttling': command(['vcgencmd', 'get_throttled']),
        },
        'cameras': {role: device_observation(roles[role], camera=True)
                    if role in roles else {'status': 'not_supplied'} for role in ROLES},
        'board': device_observation(board, camera=False) if board else {'status': 'not_supplied'},
        'calibrations': [file_observation(p, contents=False) for p in calibrations],
        'unverified': [
            'operator confirmation that these paths belong to the assembled final vehicle',
            'camera sensor/firmware identities when absent from device reports',
            'board/Pico/second-board and seven installed ESC firmware readbacks/configuration',
            'electrical trigger levels, exposure skew and shared trigger sequence',
            'complete mission graph with Hailo and sustained full-load capture-to-decision age',
            'MCU WCET, scheduling jitter, electrical and physical stop response',
            'signed thrust/reversal, power transients, buoyancy/inertia and water trajectories',
        ],
    }
    report['elapsed_s'] = time.monotonic() - started
    return report


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--camera', action='append', default=[], metavar='ROLE=/dev/path')
    parser.add_argument('--board', help='explicit board /dev path; identity lookup only')
    parser.add_argument('--calibration', type=Path, action='append', default=[])
    args = parser.parse_args()
    try:
        roles = camera_roles(args.camera)
        if args.board and not (Path(args.board).is_absolute()
                               and Path(args.board).is_relative_to('/dev')):
            raise ValueError('board must be an explicit absolute /dev path')
    except ValueError as exc:
        parser.error(str(exc))
    report = collect(roles, args.board, args.calibration)
    # Exclusive create keeps a later run from replacing earlier identity evidence.
    with args.output.open('x') as output:
        json.dump(report, output, indent=2, allow_nan=False)
        output.write('\n')
    print(f'Recorded passive identity observations: {args.output}')
    print('Qualification remains open; see the explicit unverified list.')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
