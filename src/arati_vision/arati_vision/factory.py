"""Single dispatch point: source-name -> Camera instance.

Used by `camera_node` at startup. Adding a new camera
source = one line in `BUILDERS` plus the source class itself; nothing else
changes.
"""


def _refuse(rest, source):
    """A key no builder reads is an error, not a no-op. `**_` swallowed
    `device_path` once (both cameras opened index 0) and would have swallowed
    `controls`: a setting that is read, logged and ignored is worse than one
    that is refused. `node` is injected for every source and used by one."""
    unknown = sorted(k for k in rest if k != 'node')
    if unknown:
        raise ValueError(f"camera source {source!r} does not take {unknown}")


def _build_webcam(*, device=None, device_path=None, width=640, height=480,
                  fps=30, frame_id='laptop_cam', name='laptop', logger=None,
                  fourcc='MJPG', exposure_us=0, controls=None, **rest):
    _refuse(rest, 'webcam')
    if controls and logger:
        # OpenCV owns this capture and resets controls when it configures the
        # stream; only `exposure_us` is honoured, by WebcamCamera itself.
        logger.warning(f'[CAM  ] the OpenCV source cannot apply camera controls '
                       f'{sorted(controls)}; they are not set')
    # `device_path` was silently ignored. Every profile that names one -- the
    # two Pi cameras and both vehicle cameras -- passed it in as a kwarg, it
    # landed in `**_`, and the builder used `device`, which those profiles do
    # not set. So they all resolved to index 0: whichever camera_node started
    # first got it and the second died EBUSY, with the operator's own launch
    # arg being the only thing that had ever made them work.
    if device_path:
        device = device_path
    if device is None:
        device = 0
    from .cameras.webcam import WebcamCamera
    return WebcamCamera(
        device=device, width=width, height=height, fps=fps,
        frame_id=frame_id, name=name, logger=logger, fourcc=fourcc,
        exposure_us=exposure_us)


def _build_v4l2(*, device=None, device_path=None, width=640, height=360,
                fps=60, frame_id='cam', name='cam', logger=None,
                fourcc='MJPG', exposure_us=0, controls=None, mono=False,
                **rest):
    """The low-latency path: a keep-up thread and a one-deep mailbox.

    Falls back to `webcam` when the device is not a real V4L2 node -- an int
    index, a file, anything the ioctls will refuse. That keeps `source='v4l2'`
    safe to put in a shared profile: a dev box with a different camera stack
    gets OpenCV instead of a stack trace.
    """
    _refuse(rest, 'v4l2')
    from .cameras.v4l2_mailbox import exposure_controls
    asked = {**dict(controls or {}), **exposure_controls(exposure_us)}
    # A profile's `device_path` is the device. See `_build_webcam`.
    if device_path:
        device = device_path
    if device is None:
        device = '/dev/video0'
    dev = str(device)
    if not dev.startswith('/dev/'):
        if logger:
            logger.warning(
                f'[CAM  ] v4l2 needs a device PATH, got {device!r} -- falling '
                f'back to the OpenCV webcam source. Latency will be '
                f'queue-bound; pass a /dev/... path (ideally a by-path or '
                f'by-id symlink) for the mailbox.')
        return _build_webcam(device=device, width=width, height=height,
                             fps=fps, frame_id=frame_id, name=name,
                             logger=logger, fourcc=fourcc,
                             exposure_us=exposure_us, controls=controls)
    from .cameras.v4l2_mailbox import V4L2MailboxCamera
    try:
        return V4L2MailboxCamera(
            device=dev, width=width, height=height, fps=fps,
            frame_id=frame_id, name=name, logger=logger, fourcc=fourcc,
            controls=asked, mono=mono)
    except OSError as exc:
        if logger:
            logger.warning(
                f'[CAM  ] v4l2 mailbox failed on {dev!r} ({exc}); falling back '
                f'to the OpenCV webcam source. Frames will be queue-bound: '
                f'measured 396 ms of staleness after a 400 ms consumer stall, '
                f'against 17 ms on the mailbox.')
        return _build_webcam(device=dev, width=width, height=height, fps=fps,
                             frame_id=frame_id, name=name, logger=logger,
                             fourcc=fourcc, exposure_us=exposure_us,
                             controls=controls)


def _build_ros_topic(*, node=None, topic=None, frame_id='ros_cam', name='ros_topic',
                     expected_width=0, expected_height=0, expected_fps=30.0,
                     compressed=False, mono=False, logger=None, **rest):
    _refuse(rest, 'ros_topic')
    if node is None:
        raise ValueError(
            "source='ros_topic' requires node=<rclpy.node.Node>. "
            "Build this from inside a ROS node (camera_node).")
    if not topic:
        raise ValueError("source='ros_topic' requires topic=<str>")
    from .cameras.ros_topic import RosTopicCamera
    return RosTopicCamera(
        node=node, topic=topic, frame_id=frame_id, name=name,
        expected_width=expected_width, expected_height=expected_height,
        expected_fps=expected_fps, compressed=compressed, mono=mono, logger=logger)


def _build_video_file(*, path='', loop=True, width=0, height=0, fps=0,
                      frame_id='video_cam', name='video', logger=None, **rest):
    _refuse(rest, 'video_file')
    if not path:
        raise ValueError(
            "source='video_file' requires path=<str>. "
            "Pass video_file:=<path> in the launch file or path=<str> in Python.")
    from .cameras.video_file import VideoFileCamera
    return VideoFileCamera(
        path=path, width=width, height=height, fps=fps,
        loop=loop, frame_id=frame_id, name=name, logger=logger)


BUILDERS = {
    'webcam':      _build_webcam,
    'v4l2':        _build_v4l2,
    'ros_topic':   _build_ros_topic,
    'video_file':  _build_video_file,
}


def make_camera(source_name, /, **kwargs):
    """Return a configured Camera for the given source name.

    Parameters
    ----------
    source_name : str
        One of `BUILDERS` keys: 'webcam', 'v4l2', 'ros_topic', 'video_file'.
        Positional-only so kwargs can carry their own `name` (camera
        instance label) without colliding with the dispatch key.
    **kwargs
        Source-specific kwargs (see each `_build_*` for the contract).

    Raises
    ------
    ValueError
        If `source_name` is unknown or required kwargs are missing.
    Exception
        Hardware/driver errors propagate (e.g. cv2 fails to open). Caller
        is responsible for failing loudly at startup -- no silent fallback.
    """
    key = (source_name or '').strip().lower()
    if key not in BUILDERS:
        known = ', '.join(sorted(BUILDERS))
        raise ValueError(f"unknown camera source {source_name!r}. known: {known}")
    return BUILDERS[key](**kwargs)


def make_camera_from_profile(profile, *, node=None, logger=None):
    """Convenience: build from a CAMERA_PROFILES dict (or a copy thereof).

    The profile's `source` key picks the builder; everything else is passed
    through as kwargs (including `name` -- the camera-instance label, which
    is what the source classes use to populate `info()['name']`). `node`
    and `logger` are injected so the caller doesn't have to remember which
    sources need them.
    """
    pf = dict(profile)
    source = pf.pop('source', None)
    if source is None:
        raise ValueError("profile must contain a 'source' key")
    return make_camera(source, node=node, logger=logger, **pf)
