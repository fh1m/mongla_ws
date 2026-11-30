"""Execute unmodified CameraNode methods without ROS/device side effects.

No live ROS, DDS, USB or hardware. The AST loader selects production method
bodies unchanged; camera source read/health, profile, binding and timestamp
conversion are imported from the source checkout. Hardware readers and message
constructors are in-memory doubles. This distinguishes method execution from
actual-node construction or a hardware claim.
"""
from __future__ import annotations

import ast
import json
import os
from pathlib import Path
import sys
import threading
import time
from types import SimpleNamespace as NS
import types
from unittest.mock import patch

import numpy as np

ROOT = Path.cwd()
sys.path.insert(0, str(ROOT / 'src/mongla_vision'))
# Only the constant used by the real pure reopen policy; no runtime is started.
rt = types.ModuleType('mongla_runtime')
rt.__path__ = [str(ROOT / 'src/mongla_runtime/mongla_runtime')]
sys.modules['mongla_runtime'] = rt
respawn = types.ModuleType('mongla_runtime.launch_respawn')
respawn_tree = ast.parse((ROOT / 'src/mongla_runtime/mongla_runtime/launch_respawn.py').read_text())
respawn.MAX_RESTARTS = next(ast.literal_eval(n.value) for n in respawn_tree.body
                          if isinstance(n, ast.Assign)
                          and any(isinstance(t, ast.Name) and t.id == 'MAX_RESTARTS' for t in n.targets))
sys.modules['mongla_runtime.launch_respawn'] = respawn

from mongla_vision.cameras.v4l2_mailbox import V4L2MailboxCamera
from mongla_vision.cameras.camera import FrameMeta
from mongla_vision.cameras.reopen import CameraWatch, ABSENT, GAVE_UP, REOPEN
from mongla_vision.config import get_profile, CAMERA_PROFILES
from mongla_vision.calibration import binding
from mongla_vision.stamps import capture_monotonic


class Log:
    def __init__(self): self.lines = []
    def info(self, s): self.lines.append(s)
    warning = warn = debug = error = info


class StampTime:
    def __init__(self, seconds, nanoseconds):
        self.seconds, self.nanoseconds = seconds, nanoseconds
    def to_msg(self):
        assert -(2**31) <= self.seconds < 2**31  # builtin_interfaces/Time.sec
        return NS(sec=self.seconds, nanosec=self.nanoseconds)


def load_methods():
    source = ROOT / 'src/mongla_vision/mongla_vision/camera_node.py'
    tree = ast.parse(source.read_text())
    cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'CameraNode')
    selected = {'_build_camera', '_asked_controls', '_calibration_pairing',
                '_load_calibration', '_fill_calibration', '_capture_loop',
                '_watch_camera', '_reopen', '_time_to_next_slot', '_make_header'}
    body = [n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name in selected]
    module = ast.Module(body=[ast.ImportFrom(module='__future__', names=[ast.alias(name='annotations')], level=0)] + body, type_ignores=[])
    ast.fix_missing_locations(module)
    ns = dict(os=os, time=time, get_profile=get_profile, CAMERA_PROFILES=CAMERA_PROFILES,
              calibration_for_profile=binding.calibration_for_profile, CameraWatch=CameraWatch,
              ABSENT=ABSENT, GAVE_UP=GAVE_UP, REOPEN=REOPEN, Time=StampTime,
              Header=lambda: NS(), __name__='mongla_vision.camera_node', __package__='mongla_vision')
    exec(compile(module, str(source), 'exec'), ns)
    return type('ProductionMethods', (), {n: ns[n] for n in selected}), ns


Methods, module = load_methods()


def calibration_case(device_path):
    params = dict(profile='pi_forward', device=2, device_path=device_path,
                  source='', calibration='', name='', fps=0, controls='',
                  exposure_us=0, width=640, height=480)
    node = Methods()
    log = Log()
    node.get_parameter = lambda n: NS(value=params[n])
    node.get_logger = lambda: log
    opened, queried = [], []
    def build(profile, **_kwargs):
        device = profile.get('device_path', profile.get('device'))
        opened.append(device)
        return NS(info=lambda: {'device': device})
    module['make_camera_from_profile'] = build
    def usb_id(device):
        queried.append(device)
        return ('1d6c', '0103') if device == '/dev/mongla_cam_forward' else ('0c45', '636d')
    with patch.object(binding, 'device_usb_id', side_effect=usb_id):
        node._cam = node._build_camera()
        node._calib = node._load_calibration()
    print(json.dumps({'probe': 'camera_calibration_device_override', 'explicit_device_path': device_path,
                      'opened': opened, 'usb_identity_checked': queried,
                      'loaded_fx': None if node._calib is None else node._calib['K'][0],
                      'warned_different_camera': any('Not used' in l for l in log.lines)}))


def invalid_clock_case():
    # A source explicitly declares its timestamp clock non-monotonic, yet has
    # valid image bytes. The real source read and health methods both execute.
    camera = V4L2MailboxCamera.__new__(V4L2MailboxCamera)
    camera._idx = 0
    camera._w, camera._h = 8, 8
    camera._stop = threading.Event()
    camera._served = -1
    camera._clock_monotonic = False
    camera._consec_fail = camera._decode_fail = 0
    camera._last_ok = 1000.0
    camera._fourcc = 'MJPG'
    camera._decoder = lambda _: np.zeros((8, 8, 3), np.uint8)
    # No capture timestamp (0) on the unsupported clock; the synthesized ROS
    # header remains in the real signed-32-bit seconds range.
    camera._slot = (b'image', 0.0, 1, 1000.0)
    camera.info = lambda: {'device': '/dev/null'}
    node = Methods()
    node._cam = camera
    node._cam_name = 'forward'
    node._frame_id = 'forward_cam'
    node._cam_lock = threading.Lock()
    node._min_period = 0.0
    node._last_pub = 0.0
    node._WATCH_PERIOD_S = 0.5
    node._IDLE_WAIT_S = 0.001
    log = Log()
    node.get_logger = lambda: log
    accepted, published = [], []
    node._sink = NS(wants_frame=lambda: True, submit_frame=lambda frame, h: accepted.append(h))
    node._publish = lambda frame, meta: published.append(meta)
    running = iter([True, False])
    module['rclpy'] = NS(ok=lambda: next(running, False))
    with patch.object(time, 'monotonic', return_value=1000.0), patch.object(time, 'time', return_value=1700000000.0):
        health = camera.is_healthy()
        node._capture_loop()
        instant, why = capture_monotonic(accepted[0])
        age = time.monotonic() - instant
    print(json.dumps({'probe': 'unhealthy_camera_clock_still_submitted', 'source_healthy': health,
                      'composed_frames_accepted': len(accepted), 'topic_publish_calls': len(published),
                      'downstream_age_s': age, 'fallback_reason': why,
                      'frame_header_sec': accepted[0].stamp.sec}))


if __name__ == '__main__':
    calibration_case('')
    calibration_case('/dev/video2')
    invalid_clock_case()
