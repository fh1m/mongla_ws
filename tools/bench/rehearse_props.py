"""Props for the rehearsal: what a detector would report of things whose place is known.

`rehearse_board.py --prop` lays one flat on the drawn floor for the downward camera;
`--gate` stands one up for the forward camera. Each box is drawn through that camera's
shipped lens and flat port, so a prop off to the side is bent as in water, and it
goes out stamped at capture and DETECT_S late, as the detector's does. The detector
itself is not rehearsed: a prop in the picture is always found. A bump flare is seen as
`detection/flares.py` sees one: from FLARE_M off, its width told from its height, every FLARE_S.

When the sticks go quiet, at the end of `vision_align`, `vision_move`, `go_to` or
`drive`, it prints where the lens truly is from each prop. When the hull runs into something
upright and thinner than THIN_M it prints HIT and where on the bow.
"""
from __future__ import annotations

import json
import math
import time
import uuid
from pathlib import Path

import numpy as np

WIDTH, HEIGHT = 640, 360
RATE_HZ = 20.0
DETECT_S = 0.04               # capture to box: measured-bars 3 has 18 ms on the chip alone
MIN_PX = 10                   # what a detector still finds, a coin toss there (measured-bars, 'The detector's floor')
FLARE_M = 4.0                 # every drawn flare was found and named to here (measured-bars 159)
FLARE_S = 0.15                # a picture's search for them: 0.08 s on the dev PC, Kutum's not measured
CONFIG = Path(__file__).resolve().parents[2] / 'src/arati_vision/config/calibration'


def lens_rays(calibration: Path, width=WIDTH, height=HEIGHT):
    """`(right, up)`: the slope in water of the ray through each raw pixel."""
    from arati_vision.optics import rectifier_for
    cal = json.loads(calibration.read_text())
    K = np.diag([width / cal['image_width'], height / cal['image_height'], 1.0]) \
        @ np.asarray(cal['camera_matrix'])
    rect, K_rect, _ = rectifier_for(K, 'water', cal['distortion_coefficients'])
    u, v = np.meshgrid(np.arange(width, dtype=float), np.arange(height, dtype=float))
    flat = rect.rectify(np.stack([u.ravel(), v.ravel()], 1)).reshape(height, width, 2)
    return (((flat[..., 0] - K_rect[0, 2]) / K_rect[0, 0]).astype(np.float32),
            (-(flat[..., 1] - K_rect[1, 2]) / K_rect[1, 1]).astype(np.float32))


def box(mask, wide=MIN_PX):
    """The pixel box `(x0, y0, x1, y1)` round a mask, or None when too little is in view."""
    rows, cols = np.flatnonzero(mask.any(1)), np.flatnonzero(mask.any(0))
    if len(rows) < MIN_PX or len(cols) < wide:
        return None
    return float(cols[0]), float(rows[0]), float(cols[-1] + 1), float(rows[-1] + 1)


def from_lens(prop, lens, heading):
    """(ahead, right) of a prop from the lens, in the hull's axes. `prop` is (ahead, right)
    of the start, `lens` is (right, ahead) as `lens_place` gives it."""
    ahead, right = prop[0] - lens[1], prop[1] - lens[0]
    s, c = math.sin(heading), math.cos(heading)
    return ahead * c + right * s, right * c - ahead * s


def floor_box(rays, prop, size, lens, heading, height_m):
    """A square of `size` metres on the floor, bow at the top of the picture."""
    ahead, right = from_lens(prop, lens, heading)
    return box((np.abs(rays[1] * height_m - ahead) < size / 2)
               & (np.abs(rays[0] * height_m - right) < size / 2))


def upright_box(rays, prop, width, tall, up_m, lens, heading, wide=MIN_PX):
    """A board standing square to the lens, its middle `up_m` above it."""
    ahead, right = from_lens(prop, lens, heading)
    if ahead < 0.1:
        return None
    return box((np.abs(rays[0] * ahead - right) < width / 2)
               & (np.abs(rays[1] * ahead - up_m) < tall / 2), wide)


def flare_box(rays, prop, width, tall, up_m, lens, heading):
    """What the search for thin poles says of one: as wide as its height tells, unless cut off."""
    if math.hypot(*from_lens(prop, lens, heading)) > FLARE_M:
        return None
    b = upright_box(rays, prop, width, tall, up_m, lens, heading, wide=1)
    if b is None or b[1] <= 0 or b[3] >= HEIGHT:
        return b
    mid, half = (b[0] + b[2]) / 2, (b[3] - b[1]) * width / tall / 2
    return mid - half, b[1], mid + half, b[3]


HULL_M = (0.702, 0.320, 0.171)      # long, wide across the roll pods, tall: hull_geometry.yaml
THIN_M = 0.3                        # a pole is run into; a gate is passed through


def hits(gate, hull, yaw, depth_m) -> bool:
    """Whether the hull's box is on a pole `(name, ahead, right, width, height, depth)`."""
    _, ahead, right, width, tall, mid = gate
    x, y = from_lens((ahead, right), hull, yaw)
    long, wide, high = HULL_M
    return bool(width < THIN_M and abs(x) < (long + width) / 2 and abs(y) < (wide + width) / 2
                and abs(mid + depth_m) < (high + tall) / 2)


class Detector:
    """`/arati_detector_<camera>` as a mission meets it: started paused as the vehicle's launch
    does, switched by `active_model`, narrowed by `classes`, a new generation on each."""

    def __init__(self, name):
        import rclpy
        from arati_interfaces.msg import DetectionFrame
        from arati_vision import qos
        from rclpy.parameter import Parameter
        from sensor_msgs.msg import CameraInfo
        path = CONFIG / f'pi_{name}_1280x720.json'
        cal = json.loads(path.read_text())
        self.name, self.rays = name, lens_rays(path)
        self.producer, self.generation, self.last = str(uuid.uuid4()), 1, 0.0
        self.set = {'paused': True, 'active_model': 'rehearsal', 'classes': ''}
        self.node = rclpy.create_node(
            f'arati_detector_{name}', allow_undeclared_parameters=True,
            parameter_overrides=[Parameter(k, value=v) for k, v in self.set.items()],
            automatically_declare_parameters_from_overrides=True)
        self.node.add_on_set_parameters_callback(self._changed)
        ns = f'/arati/vision/{name}'
        K = np.diag([WIDTH / cal['image_width'], HEIGHT / cal['image_height'], 1.0]) \
            @ np.asarray(cal['camera_matrix'])
        self.info = self.node.create_publisher(CameraInfo, f'{ns}/camera_info', qos.CAMERA_INFO)
        self.lens = CameraInfo(
            width=WIDTH, height=HEIGHT, distortion_model='plumb_bob',
            d=[float(x) for x in cal['distortion_coefficients']], k=[float(x) for x in K.ravel()])
        self.pub = self.node.create_publisher(DetectionFrame, f'{ns}/detections', qos.DETECTIONS)

    def _changed(self, params):
        from rcl_interfaces.msg import SetParametersResult
        for p in params:
            if p.name in self.set and self.set[p.name] != p.value:
                self.set[p.name] = p.value
                self.generation += p.name != 'paused'
        return SetParametersResult(successful=True)

    def publish(self, boxes, stamp):
        from arati_vision.detection import flares
        from arati_vision.detection.detector import Detection
        from arati_vision.detection.messages import detections_to_frame
        from std_msgs.msg import Header
        self.info.publish(self.lens)        # with every frame, as the camera node does
        wanted = [c.strip() for c in self.set['classes'].split(',') if c.strip()]
        if self.set['paused'] or (flares.wanted(wanted) and stamp - self.last < FLARE_S):
            return
        self.last = stamp
        head = Header(frame_id=self.name)
        head.stamp.sec, head.stamp.nanosec = int(stamp), int(stamp % 1 * 1e9)
        self.pub.publish(detections_to_frame(
            [Detection(class_id=0, class_name=n, score=0.9, xyxy=b) for n, b in boxes
             if b and (not wanted or n in wanted)],
            head, producer_id=self.producer, generation=self.generation,
            model_identity=self.set['active_model']))


def show(board, pool_m, props, gates, lens, place, stop, see_m=math.inf) -> None:
    """Publish what each camera's detector would, until `stop`. `place(pos, yaw, lens)` is where
    a lens is over the floor: the downward one is at `lens`, the forward where `frames.yaml` says.
    The water shows the forward camera nothing further than `see_m`."""
    import threading

    from arati_localization import frames
    from arati_vision.detection.flares import NAMES
    from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
    down, ahead_cam = Detector('downward'), Detector('forward')
    spin = SingleThreadedExecutor()
    for d in (down, ahead_cam):
        spin.add_node(d.node)

    def answer():
        try:
            spin.spin()
        except ExternalShutdownException:
            pass                                    # Ctrl-C took the context first
    threading.Thread(target=answer, daemon=True).start()
    nose = (frames.load().forward_cam or (0.0, 0.0))[:2]
    steering, on = False, set()
    while not stop.is_set():
        due, stamp = time.monotonic() + 1.0 / RATE_HZ, time.time()
        *hull, yaw = board.pose()
        under, eye, depth = place(hull, yaw, lens), place(hull, yaw, nose), board.depth_m
        now_on = {g[0] for g in gates if hits(g, hull, yaw, depth)}
        for g in gates:
            if g[0] in now_on - on:
                x, y = from_lens(g[1:3], hull, yaw)
                print(f'HIT {g[0]}: {y:+.3f} m right of the middle, {x:+.3f} m ahead of it',
                      flush=True)
        on = now_on
        below = [(n, floor_box(down.rays, (a, r), size, under, yaw, max(0.1, pool_m + depth)))
                 for n, a, r, size in props]
        front = [(n, (flare_box if n in NAMES else upright_box)(ahead_cam.rays, (a, r), w, h, -at - depth, eye, yaw))
                 for n, a, r, w, h, at in gates
                 if math.hypot(*from_lens((a, r), eye, yaw)) <= see_m]
        stop.wait(DETECT_S)
        down.publish(below, stamp)
        ahead_cam.publish(front, stamp)
        now_steering = board.steered()
        if steering and not now_steering:
            for whose, some, at in (('lens', props, under), ('hull', gates, hull)):
                for n, a, r, *_ in some:
                    x, y = from_lens((a, r), at, yaw)
                    print(f'PROP {n}: {x:+.3f} m ahead, {y:+.3f} m right of the {whose}', flush=True)
        steering = now_steering
        stop.wait(max(0.0, due - time.monotonic()))
