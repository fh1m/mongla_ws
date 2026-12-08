"""The monochrome downward camera is the flow sensor, from capture to velocity.

Three places used to assume colour: the V4L2 reader refused every format but
MJPG and YUYV, so a module that offers 8-bit grey never opened; each frame was
decoded to three channels and converted back to one for flow; and the downward
camera could not run without a detector beside it. No device and no ROS graph
here: each decoder is the shipping method, fed bytes whose pixels are known.
"""
from unittest.mock import MagicMock, patch

import cv2
import numpy as np
import pytest

from mongla_vision.cameras import v4l2_mailbox as M


def _cam(fourcc, w=64, h=48, stride=0, mono=True):
    cam = object.__new__(M.V4L2MailboxCamera)
    cam._w, cam._h, cam._fourcc, cam._mono = w, h, fourcc, mono
    cam._bytesperline = stride
    return cam


def _ramp(w=64, h=48):
    return (np.arange(h, dtype=np.uint16)[:, None] * 3
            + np.arange(w, dtype=np.uint16)[None, :]).astype(np.uint8)


def test_an_eight_bit_grey_stream_is_a_format_the_reader_decodes():
    M.require_decodable('GREY', '/dev/x')
    M.require_decodable('MJPG', '/dev/x')
    M.require_decodable('YUYV', '/dev/x')
    with pytest.raises(ValueError, match='H264'):
        M.require_decodable('H264', '/dev/x')


def test_grey_rows_are_read_at_the_drivers_stride_not_the_width():
    want = _ramp()
    padded = np.full((48, 64 + 8), 255, np.uint8)       # 8 bytes of row padding
    padded[:, :64] = want
    got = _cam('GREY', stride=72).decoder()(padded.tobytes())
    assert got.shape == (48, 64) and np.array_equal(got, want)


def test_a_truncated_grey_frame_is_no_frame():
    cam = _cam('GREY', stride=64)
    assert cam.decoder()(_ramp().tobytes()[:-1]) is None


def test_a_grey_camera_in_a_colour_profile_still_gives_three_channels():
    got = _cam('GREY', stride=64, mono=False).decoder()(_ramp().tobytes())
    assert got.shape == (48, 64, 3)
    assert all(np.array_equal(got[:, :, c], _ramp()) for c in range(3))


def test_mono_mjpeg_decodes_straight_to_one_channel():
    ok, jpg = cv2.imencode('.jpg', _ramp(), [cv2.IMWRITE_JPEG_QUALITY, 95])
    assert ok
    mono = _cam('MJPG').decoder()(jpg.tobytes())
    colour = _cam('MJPG', mono=False).decoder()(jpg.tobytes())
    assert mono.ndim == 2 and colour.ndim == 3
    # The same picture the colour path gives flow after its conversion.
    assert np.abs(mono.astype(int)
                  - cv2.cvtColor(colour, cv2.COLOR_BGR2GRAY).astype(int)).max() <= 1


def test_mono_yuyv_is_the_luma_plane_exactly():
    y = _ramp()
    yuyv = np.empty((48, 64, 2), np.uint8)
    yuyv[:, :, 0], yuyv[:, :, 1] = y, 128
    got = _cam('YUYV', stride=128).decoder()(yuyv.tobytes())
    assert got.shape == (48, 64) and np.array_equal(got, y)
    assert got.flags['C_CONTIGUOUS'], 'flow hands the array to OpenCV'


def test_the_builder_passes_mono_to_the_reader():
    from mongla_vision import factory
    with patch.object(M, 'V4L2MailboxCamera') as cam:
        factory.make_camera('v4l2', device_path='/dev/x', mono=True)
    assert cam.call_args.kwargs['mono'] is True


def test_a_one_channel_frame_is_published_as_mono8():
    pytest.importorskip('rclpy')
    from mongla_vision import camera_node
    assert camera_node.encoding_of(np.zeros((4, 6), np.uint8)) == 'mono8'
    assert camera_node.encoding_of(np.zeros((4, 6, 3), np.uint8)) == 'bgr8'
    src = open(camera_node.__file__).read()
    assert "to_msg(frame, 'bgr8')" not in src, 'a grey frame is refused as bgr8'


def test_flow_takes_a_one_channel_frame_as_it_is():
    """No conversion and no copy on the mono path."""
    import inspect
    from mongla_vision.flow import flow_node
    src = inspect.getsource(flow_node)
    assert 'if frame.ndim == 3 else frame' in src


def test_flow_reads_a_mono8_topic_without_a_colour_round_trip():
    pytest.importorskip('rclpy')
    import types
    from mongla_vision import image_msg
    from mongla_vision.flow.flow_setup import FlowSetupMixin
    took = []
    me = types.SimpleNamespace(_take=lambda frame, header: took.append(frame),
                               get_logger=lambda: MagicMock())
    FlowSetupMixin._on_image(me, image_msg.to_msg(_ramp(), 'mono8'))
    FlowSetupMixin._on_image(me, image_msg.to_msg(
        cv2.cvtColor(_ramp(), cv2.COLOR_GRAY2BGR), 'bgr8'))
    assert took[0].ndim == 2 and np.array_equal(took[0], _ramp())
    assert took[1].ndim == 3


# ---- the downward process with no detector -------------------------------- #
def _run(dwn_detect, flow=True, lock=True):
    pytest.importorskip('rclpy')
    from mongla_vision import detector_dual_node as dn
    cams, dets, locks = [], MagicMock(), MagicMock()

    def _camera(name, **kw):
        cams.append((name, kw))
        return MagicMock()

    launcher = MagicMock()
    launcher.get_logger.return_value = MagicMock()
    launcher.camera_overrides.side_effect = lambda cam, camera, mono=False: [('mono', mono)]
    values = {'replay': False, 'lock': lock, 'flow': flow,
              'cameras': 'forward,downward', 'dwn_detect': dwn_detect}
    launcher.get_parameter.side_effect = lambda n: MagicMock(
        value=values.get(n, MagicMock()))
    flow_node = MagicMock(name='flow')
    code = None
    with patch('mongla_vision.flow.flow_node.FlowVelocityNode',
               return_value=flow_node), \
         patch('mongla_vision.lock_node.LockNode', locks), \
         patch.object(dn, 'rclpy'), \
         patch.object(dn, '_Launcher', return_value=launcher), \
         patch.object(dn, 'DetectorNode', dets), \
         patch.object(dn, 'CameraNode', side_effect=_camera), \
         patch('mongla_runtime.spin.make_executor',
               return_value=(MagicMock(), 'fake')):
        try:
            dn.main()
        except SystemExit as exc:
            code = exc.code
        except ValueError as exc:
            code = exc
    return dict(cams), dets, locks, flow_node, code


def test_the_downward_camera_can_feed_flow_and_nothing_else():
    cams, dets, locks, flow_node, code = _run(dwn_detect=False)
    assert code is None
    built = [c.args[0] for c in dets.call_args_list]
    assert built == ['mongla_detector_forward'], 'no detector on the flow camera'
    assert [c.args[0] for c in locks.call_args_list] == ['mongla_lock_forward']
    down = cams['mongla_camera_downward']
    assert down['frame_sink'] is flow_node, 'flow is the only consumer'
    assert ('mono', True) in down['parameter_overrides']
    assert ('mono', False) in cams['mongla_camera_forward']['parameter_overrides']


def test_a_flow_only_camera_with_flow_off_is_refused():
    """A camera nothing reads would look healthy and measure nothing."""
    *_rest, code = _run(dwn_detect=False, flow=False)
    assert isinstance(code, ValueError) and 'dwn_detect' in str(code)


def test_the_default_keeps_the_downward_detector():
    cams, dets, _locks, flow_node, code = _run(dwn_detect=True)
    assert code is None
    assert [c.args[0] for c in dets.call_args_list] == [
        'mongla_detector_forward', 'mongla_detector_downward']
    assert cams['mongla_camera_downward']['frame_sink'] is not flow_node
    assert ('mono', False) in cams['mongla_camera_downward']['parameter_overrides']


# ---- the launch ----------------------------------------------------------- #
def _downward_nodes(dwn_detect):
    """Which downward processes the vehicle launch starts, by node name."""
    pytest.importorskip('launch_ros')
    import importlib.util
    from pathlib import Path
    from launch import LaunchContext
    from launch_ros.actions import Node as LaunchNode
    path = Path(__file__).resolve().parents[1] / 'launch' / 'vision_pi.launch.py'
    spec = importlib.util.spec_from_file_location('vision_pi_launch', path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    ctx = LaunchContext()
    for arg in mod.arguments():
        ctx.launch_configurations[arg.name] = ''.join(
            s.perform(ctx) for s in arg.default_value)
    ctx.launch_configurations.update(dwn_detect=dwn_detect, split='true')
    started = set()

    def walk(entity):
        if isinstance(entity, LaunchNode):
            cond = entity.condition
            name = entity._Node__node_name
            if name and (cond is None or cond.evaluate(ctx)):
                started.add(name)
        for sub in (entity.get_sub_entities() or []):
            walk(sub)
    for entity in mod.generate_launch_description().entities:
        walk(entity)
    return {n for n in started if n.endswith('_downward')}


def test_no_tracker_or_solver_starts_behind_a_flow_only_camera():
    # With the detector, the four that read it: proof the walk sees them.
    assert _downward_nodes('true') == {
        'mongla_tracker_downward', 'mongla_pnp_downward',
        'mongla_pnp_near_downward', 'mongla_pose_fuse_downward'}
    assert _downward_nodes('false') == set(), _downward_nodes('false')


def test_bringup_passes_the_switch_through():
    from pathlib import Path
    src = (Path(__file__).resolve().parents[2] / 'mongla_manager' / 'launch'
           / 'bringup.launch.py').read_text()
    block = src[src.index('VISION_PI_PASSTHROUGH = ('):]
    assert "'dwn_detect'" in block[:block.index(')')]


def test_the_downward_camera_is_the_flow_sensor_unless_told_otherwise():
    """The default, in both places that state it: flow alone. A detector
    beside it is the choice someone makes, with `dwn_detect:=true`."""
    from pathlib import Path
    pkg = Path(__file__).resolve().parents[1]
    node = (pkg / 'mongla_vision' / 'detector_dual_node.py').read_text()
    assert "declare_parameter('dwn_detect', False)" in node
    launch = (pkg / 'launch' / 'vision_pi.launch.py').read_text()
    at = launch.index("'dwn_detect', default_value=")
    assert launch[at:at + 50].startswith("'dwn_detect', default_value='false'")
