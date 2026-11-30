"""Pose fusion must not turn unusable capture clocks into fresh support."""
from collections import deque
import time
from types import SimpleNamespace

import pytest
from rclpy.time import Time
from mongla_interfaces.msg import MonglaState, TargetPose
from mongla_localization.pose_cluster import PoseCluster
from mongla_vision.detection.stream import StreamGate
from mongla_vision.pose_fuse_node import PoseFuseNode


def frame(age):
    msg = TargetPose(producer_id='age-fixture', generation=1,
                     model_identity='board', target_label='board', ok=True,
                     yaw_deg=5.0, range_m=2.0, n_points=20,
                     reproj_px=0.1, ambiguity=0.1)
    msg.header.stamp = Time(seconds=time.time() - age).to_msg()
    return msg


@pytest.mark.parametrize('age', [10.0, -10.0])
def test_invalid_capture_does_not_enter_pose_support_or_block_recovery(age):
    node = PoseFuseNode.__new__(PoseFuseNode)
    node._stream, node._cluster = StreamGate(), PoseCluster(min_poses=2)
    node._yaw_hist = deque()
    sent = []
    node._pub = SimpleNamespace(publish=sent.append)
    node.get_logger = lambda: SimpleNamespace(warning=lambda *a, **k: None)
    node._on_pose(frame(age))
    assert not sent, 'invalid capture was published as pose evidence'
    assert node._stream.identity is None, 'invalid capture poisoned the watermark'
    node._on_pose(frame(0.05))
    assert len(sent) == 1 and not sent[0].ok


@pytest.mark.parametrize('age', [10.0, -10.0, None])
def test_invalid_state_clock_never_becomes_capture_paired_yaw(age):
    node = PoseFuseNode.__new__(PoseFuseNode)
    node._yaw_deg, node._yaw_hist = 42.0, deque([(10.0, 42.0)])
    msg = MonglaState(yaw_deg=123.0)
    if age is not None:
        msg.header.stamp = Time(seconds=time.time() - age).to_msg()
    node._on_state(msg)
    assert node._yaw_deg == 42.0
    assert list(node._yaw_hist) == [(10.0, 42.0)]
    msg.header.stamp = Time(seconds=time.time() - 0.05).to_msg()
    node._on_state(msg)
    assert node._yaw_deg == 123.0 and len(node._yaw_hist) == 2
