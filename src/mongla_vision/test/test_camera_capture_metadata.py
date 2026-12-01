"""The camera publishes evidence only for a reader, with the image's stamp."""
import json
from types import SimpleNamespace

import pytest

pytest.importorskip('rclpy')

from mongla_vision.camera_node import CameraNode  # noqa: E402
from mongla_vision.cameras.camera import FrameMeta  # noqa: E402


def test_an_unread_metadata_topic_adds_no_header_or_source_snapshot_work():
    node = object.__new__(CameraNode)
    node._pub_capture = SimpleNamespace(get_subscription_count=lambda: 0)
    # Neither _cam nor _frame_id exists: touching either is unwanted work.
    node._publish_capture(FrameMeta())


def test_metadata_is_joined_to_the_same_header_as_the_image():
    node = object.__new__(CameraNode)
    sent = []
    node._pub_capture = SimpleNamespace(get_subscription_count=lambda: 1,
                                        publish=sent.append)
    node._cam = SimpleNamespace(info=lambda: {'source_kind': 'v4l2_mailbox'})
    node._frame_id, node._cam_name = 'forward_optical', 'forward'
    meta = FrameMeta(stamp_wall=1234.567890, source_epoch='stream-a',
                     driver_sequence=103, timestamp_clock='monotonic',
                     timestamp_event='soe')
    header = node._make_header(meta)
    node._publish_capture(meta)
    record = json.loads(sent[0].data)
    assert record['stamp_ros_ns'] == header.stamp.sec * 1_000_000_000 + header.stamp.nanosec
    assert record['frame_id'] == header.frame_id
    assert record['camera_role'] == 'forward'
    assert (record['source_epoch'], record['driver_sequence']) == ('stream-a', 103)
