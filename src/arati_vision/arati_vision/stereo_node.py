"""The forward pair: a measured range for what the detector found, beside the range its box's size gives.

  in    left_topic, right_topic            sensor_msgs/CompressedImage, both stamped with their exposure
        /arati/vision/forward/detections   arati_interfaces/DetectionFrame, of the left eye
  out   /arati/vision/forward/ranged       arati_interfaces/DetectionFrame: those boxes that two eyes could place, `results[0].pose` holding
                                           the horizontal range in `position.z` and its variance in `covariance[14]`

Without a calibration of the pair it does not start: a range from two eyes whose turn nobody measured is a plausible number.
Two pictures are a pair when their stamps say one instant (`SAME_S`). On the vehicle that is Durbin's to prove
(`.claude/context/perception/four-cameras.md` section 7); in the simulator it is so.
"""
from __future__ import annotations

import time
from collections import OrderedDict

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage

from arati_interfaces.msg import DetectionFrame
from arati_vision import qos
from arati_vision.stereo_range import Pair

SAME_S = 0.002              # a quarter of the time between two pictures at 120 a second
KEPT = 40                   # pictures of each eye, still packed: 0.6 s at 60 a second, more than a detector is late


def seconds(msg) -> float:
    return msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec


class StereoNode(Node):
    def __init__(self, **kw):
        super().__init__('arati_stereo', **kw)
        said = str(self.declare_parameter('calibration', '').value).strip()
        medium = str(self.declare_parameter('medium', 'water').value)
        if not said:
            raise ValueError('stereo needs `calibration`: the file of the pair, measured in air')
        self.pair = Pair.load(said, medium)
        self.every = 1.0 / float(self.declare_parameter('rate_hz', 10.0).value)
        ns = '/arati/vision/forward'
        left = str(self.declare_parameter('left_topic', f'{ns}/stream/compressed').value)
        right = str(self.declare_parameter('right_topic', '/arati/vision/forward_right/stream/compressed').value)
        self.eyes = OrderedDict(), OrderedDict()
        for topic, kept in zip((left, right), self.eyes):
            self.create_subscription(CompressedImage, topic, lambda m, kept=kept: self.keep(kept, m), qos.IMAGE)
        self.create_subscription(DetectionFrame, f'{ns}/detections', self.found, qos.DETECTIONS)
        self.out = self.create_publisher(DetectionFrame, f'{ns}/ranged', qos.DETECTIONS)
        self.last, self.count = -1e9, dict.fromkeys(('asked', 'no pair', 'boxes', 'placed'), 0)
        self.create_timer(5.0, self.say)
        self.get_logger().info(f'[STEREO] eyes {100 * self.pair.baseline:.1f} cm apart, calibration {said} off by {self.pair.off_px} px, {medium}')

    @staticmethod
    def keep(kept, msg) -> None:
        kept[seconds(msg)] = msg.data
        while len(kept) > KEPT:
            kept.popitem(last=False)

    def picture(self, eye, when):
        near = min(self.eyes[eye], key=lambda t: abs(t - when), default=None)
        if near is None or abs(near - when) > SAME_S:
            return None
        return cv2.imdecode(np.frombuffer(self.eyes[eye][near], np.uint8), cv2.IMREAD_GRAYSCALE)

    def found(self, msg) -> None:
        now = time.monotonic()
        if not msg.observed or not msg.detections or now - self.last < self.every:
            return
        self.last = now
        self.count['asked'] += 1
        two = [self.picture(eye, seconds(msg)) for eye in (0, 1)]
        if any(p is None for p in two):
            self.count['no pair'] += 1
            return
        level = self.pair.level(*two)
        out = DetectionFrame(header=msg.header, producer_id=msg.producer_id, generation=msg.generation,
                             model_identity=msg.model_identity, observed=True)
        for d in msg.detections:
            self.count['boxes'] += 1
            c = getattr(d.bbox.center, 'position', d.bbox.center)
            got = self.pair.range(*level, (c.x, c.y, d.bbox.size_x, d.bbox.size_y)) if d.results else None
            if got is None:
                continue
            self.count['placed'] += 1
            d.results[0].pose.pose.position.z = got[0]
            d.results[0].pose.covariance[14] = got[1] ** 2
            out.detections.append(d)
        self.out.publish(out)

    def say(self) -> None:
        c, self.count = self.count, dict.fromkeys(self.count, 0)
        if 2 * c['no pair'] > c['asked']:
            self.get_logger().warning(f"[STEREO] {c['no pair']} of {c['asked']} pictures have no other eye of the same instant: is the right "
                                      'camera running, and stamped with its exposure?')
        elif c['asked']:
            self.get_logger().info(f"[STEREO] {c['placed']} of {c['boxes']} boxes placed")


def main():
    from arati_runtime.orphan import die_with_parent
    die_with_parent()        # an orphan holds devices and duplicates topics
    rclpy.init()
    node = StereoNode()
    from arati_runtime.params_file import refuse_unknown
    try:
        refuse_unknown(node)       # bringup.yaml `nodes:` typos stop here
        from arati_runtime.spin import spin
        spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        from arati_runtime.spin import deaf_to_ctrl_c
        deaf_to_ctrl_c()      # a second Ctrl-C must not interrupt the teardown
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass
