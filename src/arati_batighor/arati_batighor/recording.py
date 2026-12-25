"""Recordings started from Batighor's Recording tab, and the missions that keep a blackbox.

operate.py owns this (op=record): a browser cannot start a process. One recording at a
time from here, beside the session bag `arati-up` always keeps. Each goes into the
run folder as rec-<profile>-<HHMMSS>/, in its own process group, and stops with SIGINT
so rosbag2 closes the file with its index.

    profile      what it records
    everything   every topic, raw images left out (the blackbox's set, RECORD_ARGS)
    telemetry    the vehicle and the board: state, safety, IMU, demand, ESC, link, verbs
    training     the telemetry, the detections and the cameras' own pictures at 5 Hz: for training/from_run.py
    vision       every /arati/vision topic and the detections, JPEG not raw
    custom       a topic regex the operator types

    format       zstd_fast (default) | zstd_small | fastwrite | none: MCAP presets;
                 sqlite3: the older .db3, for tools that read nothing else

The blackbox list is ~/arati/deck/blackbox (arati_planner/blackbox.py), so a tick
here applies to every way a mission starts: this tab, the Mission tab, a shell.
"""
from __future__ import annotations

import os
import re
import shutil
import signal
import subprocess
import time
from pathlib import Path

from arati_runtime.recording import RECORD_ARGS, blackbox_list as deck_list

TELEMETRY = (r'^/arati/(state|safety|imu|imu_rates|demand|command_frame|esc_rpm|esc_temp|'
             r'board_link|thruster_pack|held_heading|around|doing|move_report|mission_alive|mission/(line|source|task)|'
             r'move/_action/(feedback|status))$|^/(rosout|diagnostics)$')
# What `training/from_run.py` turns into pictures with everything known at each: the cameras' own full pictures at 5 Hz, not the 30
# a viewer gets, so it is light enough to run beside a mission (the whole set slowed the floor reader of a busy computer to 0.33 s).
TRAINING = (TELEMETRY[:-len(r')$|^/(rosout|diagnostics)$')] + r')|board_velocity|'
            r'vision/[^/]+/(preview/compressed|detections|tracks|camera_info|control_velocity|floor_height))$|^/rosout$').replace(
                r'move/_action/(feedback|status))|', r'move/_action/(feedback|status)|')
PROFILES = {
    'everything': list(RECORD_ARGS[:-2]),
    'telemetry': ['--include-hidden-topics', '--regex', TELEMETRY],
    'training': ['--include-hidden-topics', '--regex', TRAINING],
    'vision': ['--exclude-topic-types', 'sensor_msgs/msg/Image', '--regex', r'^/arati/vision/'],
}
PRESETS = ('zstd_fast', 'zstd_small', 'fastwrite', 'none')
FORMATS = PRESETS + ('sqlite3',)
MIN_FREE_GB = 1.0           # refuse below this: a full card stops the stack's own bag too
STOP_WAIT_S = 10.0


class Refused(ValueError):
    """A request the operator can fix; its text is the reply."""


def command(profile: str, fmt: str, regex: str, out: Path) -> list:
    if profile == 'custom':
        if not regex.strip():
            raise Refused('custom needs a topic regex, for example ^/arati/(state|imu)$')
        try:
            re.compile(regex)
        except re.error as exc:
            raise Refused(f'that regex does not compile: {exc}') from None
        args = ['--include-hidden-topics', '--regex', regex]
    elif profile in PROFILES:
        args = list(PROFILES[profile])
    else:
        raise Refused(f'no profile {profile!r}: {", ".join([*PROFILES, "custom"])}')
    if fmt not in FORMATS:
        raise Refused(f'no format {fmt!r}: {", ".join(FORMATS)}')
    store = ['-s', 'sqlite3'] if fmt == 'sqlite3' else ['-s', 'mcap'] + (
        [] if fmt == 'none' else ['--storage-preset-profile', fmt])
    return ['ros2', 'bag', 'record', *store, *args, '-o', str(out)]


def run_dir() -> Path:
    """The session's folder (arati-up sets ARATI_RUN_DIR), else today's under ~/arati/runs."""
    env = os.environ.get('ARATI_RUN_DIR', '').strip()
    return Path(env).expanduser() if env else Path.home() / 'arati' / 'runs' / time.strftime('%Y%m%d')


def du_mb(path: Path) -> float:
    total = 0
    for root, _, names in os.walk(path):
        for n in names:
            try:
                total += os.path.getsize(os.path.join(root, n))
            except OSError:
                pass
    return round(total / 1e6, 2)


def blackbox_list(path: Path | None = None) -> list:
    path = path or deck_list()
    try:
        lines = path.read_text(encoding='utf-8').splitlines()
    except OSError:
        return []
    return sorted({ln.split('#', 1)[0].strip() for ln in lines} - {''})


def set_blackbox(mission: str, on: bool, path: Path | None = None) -> list:
    """Add or drop one name; comments and every other line stay as the operator wrote them."""
    if not re.fullmatch(r'[A-Za-z0-9_]+', mission or ''):
        raise Refused(f'{mission!r} is not a mission name')
    path = path or deck_list()
    try:
        lines = path.read_text(encoding='utf-8').splitlines()
    except OSError:
        lines = ['# missions that record a blackbox on every run (arati_planner/blackbox.py)']
    keep = [ln for ln in lines if ln.split('#', 1)[0].strip() != mission]
    if on:
        keep.append(mission)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text('\n'.join(keep) + '\n', encoding='utf-8')
    return blackbox_list(path)


class Recorder:
    def __init__(self, popen=subprocess.Popen):
        self._popen = popen
        self.proc = None
        self.info = None        # what the tab shows while it runs
        self.last = None        # the one before, once it stopped

    def running(self) -> bool:
        return self.proc is not None and self.proc.poll() is None

    def start(self, who: str, profile: str, fmt: str, regex: str = '') -> str:
        if self.running():
            raise Refused(f"{self.info['profile']} is recording to {self.info['path']}: stop it first")
        root = run_dir()
        root.mkdir(parents=True, exist_ok=True)
        free = shutil.disk_usage(root).free / 1e9
        if free < MIN_FREE_GB:
            raise Refused(f'{free:.1f} GB free under {root}: under {MIN_FREE_GB} GB, nothing new records')
        out = root / f"rec-{profile}-{time.strftime('%H%M%S')}"
        cmd = command(profile, fmt, regex, out)
        with open(root / f'{out.name}.log', 'w') as log:
            self.proc = self._popen(cmd, stdout=log, stderr=subprocess.STDOUT,
                                    stdin=subprocess.DEVNULL, start_new_session=True)
        self.info = {'who': who, 'profile': profile, 'format': fmt, 'regex': regex,
                     'path': str(out), 'since': time.time()}
        return f'recording {profile} ({fmt}) to {out}'

    def stop(self) -> str:
        if not self.running():
            return 'nothing is recording from here'
        try:
            os.killpg(self.proc.pid, signal.SIGINT)
            self.proc.wait(timeout=STOP_WAIT_S)
        except subprocess.TimeoutExpired:
            os.killpg(self.proc.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        return self.ended()

    def ended(self) -> str:
        """Called once the process is gone, by stop() or by operate.py's tick."""
        info, self.proc, self.info = self.info, None, None
        if info is None:
            return ''
        self.last = {**info, 'ended': time.time(), 'size_mb': du_mb(Path(info['path']))}
        return f"{info['profile']} stopped: {self.last['size_mb']} MB in {info['path']}"

    def state(self) -> dict:
        now = None
        if self.running():
            # Whole seconds and tenths of a MB: operate_state is published when it changes.
            now = {**self.info, 'for_s': int(time.time() - self.info['since']),
                   'size_mb': round(du_mb(Path(self.info['path'])), 1)}
        root = run_dir()
        try:
            free = round(shutil.disk_usage(root if root.exists() else Path.home()).free / 1e9, 1)
        except OSError:
            free = None
        return {'now': now, 'last': self.last, 'run_dir': str(root), 'free_gb': free,
                'blackbox': blackbox_list(), 'profiles': [*PROFILES, 'custom'],
                'formats': list(FORMATS)}
