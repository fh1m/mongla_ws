"""Exercise the proposed receipt benchmark through real Jazzy DDS, no hardware.
Usage: python receipt_age_ros_probe.py /path/to/vision_latency_bench.py output.json
"""
import importlib.util
import json
from pathlib import Path
import sys
import time
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import Image
from mongla_interfaces.msg import DetectionFrame
from mongla_vision import qos

spec = importlib.util.spec_from_file_location('receipt_age_tool', sys.argv[1])
tool = importlib.util.module_from_spec(spec)
spec.loader.exec_module(tool)
rclpy.init()
producer = Node('receipt_probe_publisher')
image_pub = producer.create_publisher(Image, '/mongla/vision/fixture/image_raw', qos.IMAGE)
det_pub = producer.create_publisher(DetectionFrame, '/mongla/vision/fixture/detections', qos.DETECTIONS)
session = tool._Session(['fixture'], ['image', 'det'], 2.0, .4, time.monotonic_ns(), 1000.0)
consumer = tool._make_node(session)
sequence = 0

def publish():
    global sequence
    sequence += 1
    image = Image()
    image.header.stamp = producer.get_clock().now().to_msg()
    image.header.frame_id = 'fixture_optical'
    image.height = image.width = 1
    image.encoding = 'mono8'
    image.step = 1
    image.data = [sequence % 256]
    det = DetectionFrame()
    det.header = image.header
    det.producer_id = 'synthetic-dds-fixture'
    det.generation = 1
    det.model_identity = 'no-inference-fixture'
    det.observed = True
    # Repeat each fault so discovery/warmup cannot hide it.
    if sequence % 13 == 0:
        det.header.stamp.sec = 0
        det.header.stamp.nanosec = 0
    elif sequence % 17 == 0:
        det.header.stamp.sec += 10
    elif sequence % 19 == 0:
        det.observed = False
    image_pub.publish(image)
    det_pub.publish(det)

producer.create_timer(.02, publish)
executor = SingleThreadedExecutor()
executor.add_node(producer)
executor.add_node(consumer)
try:
    while time.monotonic_ns() < session.deadline_ns:
        executor.spin_once(timeout_sec=.03)
    report = session.report(time.monotonic_ns(), 'completed')
    report['validation_scope'] = 'Actual Jazzy ROSIDL messages and DDS; synthetic 1x1 images; no camera/inference/control/output timing.'
    counts = report['streams']['fixture']['det']['counts']
    assert counts['valid_age'] > 10, counts
    assert counts['invalid_clock'] > 0 and counts['future_stamp'] > 0 and counts['reset_envelope'] > 0, counts
    assert report['budget_status'] == 'failed_or_incomplete'
    assert not report['controller_consumption_measured']
    Path(sys.argv[2]).write_text(json.dumps(report, indent=2, allow_nan=False) + '\n')
    print(json.dumps({'result': 'PASS', 'counts': counts, 'scope': report['validation_scope']}))
finally:
    executor.shutdown()
    consumer.destroy_node()
    producer.destroy_node()
    rclpy.shutdown()
