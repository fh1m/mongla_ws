"""vision -- single-camera vision subsystem (camera + detector + tracker + viewer).

The one launch file for any single-camera setup: live USB webcam, a
pre-recorded video file, or a ROS image topic (a bag replay / re-published
stream). Brings up the whole perception chain and names the detector
node ``mongla_detector_<camera>`` so the mission DSL
(``mongla.set_model(... camera='forward')`` etc.) and
``mongla.vision.*`` verbs reach it with no node-name guessing.

Start it AFTER the control stack (``mongla start`` / bringup), then run
vision missions.

Usage:
    # Live forward camera, pool gate model. On the vehicle pass the PORT-STABLE
    # by-path symlink (the int device index 0/2 is wrong there -> camera_node
    # crashes at startup without it):
    ros2 launch mongla_vision vision.launch.py camera:=forward \\
        device_path:=/dev/mongla_cam_forward profile:=pi_forward \\
        model:=gate_sharks classes:=gate,shark,shaw_fish conf:=0.4

    # Headless (mission mode, no OpenCV window):
    ros2 launch mongla_vision vision.launch.py camera:=forward viewer:=false

    # Replay a recorded run:
    ros2 launch mongla_vision vision.launch.py video_file:=/tmp/pool_run.mp4 classes:=gate

    # A live sensor_msgs/Image stream stamped on this host's wall clock. A
    # recorded bag is refused here (its stamps are old, and an old stamp is
    # never made fresh, #545): replay a bag with bringup's replay:=true.
    ros2 launch mongla_vision vision.launch.py camera:=forward \\
        topic:=/live/forward/image_raw

    # Start paused (resume per task to save GPU):
    ros2 launch mongla_vision vision.launch.py camera:=forward paused:=true

Nodes: mongla_camera_<camera>, mongla_detector_<camera>,
       mongla_tracker_<camera>, mongla_image_view (viewer).
Camera and tracker log at WARN; the detector pins its own logger to INFO,
and the viewer logs at INFO.
"""

from functools                    import partial

from launch                       import LaunchDescription
from launch.actions               import DeclareLaunchArgument
from launch.conditions            import IfCondition
from launch.substitutions         import LaunchConfiguration, PythonExpression
from launch_ros.actions           import Node
from launch_ros.parameter_descriptions import ParameterValue
from mongla_runtime import launch_defaults
from mongla_runtime.launch_respawn import respawning

# Quiet by default: camera/tracker/depth emit only warnings+ so the console
# isn't flooded during a mission (YOLO itself is already verbose=False). The
# bare 'warn' is the process default -- it silences rcl/rmw framework chatter
# too. The detector is the exception: it owns the always-on operator alignment
# line, so its own logger is pinned back to info (see _DET_QUIET below).
_QUIET = ['--log-level', 'warn']

# Non-ROS stderr/stdout noise that BYPASSES the --log-level filter above (it is
# not rcl logging, so the level pin can't touch it). Squelch at the source via
# env so the console shows only Mongla [DET]/[YOLO]/[VIS]/[DISP] lines:
#   PYTHONWARNINGS=ignore -> kills numpy's aarch64 "smallest subnormal is zero"
#       UserWarning (4×/node) and the supervision/trackers target=None
#       FutureWarning.
#   EGL_LOG_LEVEL=fatal   -> kills libEGL "DRI3: failed to query the version"
#       (emitted by the GL stack under `ssh -X` forwarding).
# To get the raw warnings back for debugging, run the node via `ros2 run`
# (which doesn't inherit this env) or `PYTHONWARNINGS=default`.
_QUIET_ENV = {
    'PYTHONWARNINGS': 'ignore',
    'EGL_LOG_LEVEL':  'fatal',
}


def generate_launch_description():
    args = [
        # ROLE vs HARDWARE. `camera` is the ROLE -- it names the topics
        # (/mongla/vision/<camera>/...) and the nodes (mongla_detector_<camera>)
        # that 96 call sites and the DSL's own default bind to, so it must NOT
        # change to describe different hardware. `profile` is the HARDWARE: the
        # CAMERA_PROFILES entry (mongla_vision/config.py -- the LOADED copy;
        # the YAML beside it is documentation) saying which device, at what
        # resolution, in
        # which pixel format, and (via its calibration's `applies_to`) with
        # which intrinsics.
        #
        # They were the same value, so pointing the forward role at the Pi's
        # Fantech meant renaming the role -- measured on the Pi, running the
        # documented bringup gave 5.00 Hz and k=0, because the `forward`
        # profile was the old Blue Robotics unit: no `fourcc: MJPG` (so
        # YUYV, 3x slower) and no calibration declares it.
        DeclareLaunchArgument('profile',       default_value='',
                              description='Camera HARDWARE profile (CAMERA_PROFILES) '
                                          '(pi_forward|pi_downward|forward|...). '
                                          "Empty = same as `camera`. Set this to keep the "
                                          'role name while changing which unit it opens.'),
        # The lock ladder, on the launch bringup actually includes.
        # It was wired into vision_pi.launch.py first -- which the docs and
        # `bringup.launch.py` do not use -- so the capability would have been
        # reachable only from the path a mission does not run. Same default
        # (off) and same staging: `vision.lock_s` gates whether control reads
        # it. Its default lives in mongla_manager vision_tunables.py, not here.
        DeclareLaunchArgument(
            'lock', default_value='false',
            description='Run the lock ladder (follower + XFeat anchor), '
                        'publishing <ns>/lock. Costs ~23 % of the detection '
                        'rate, measured. Control ignores it until '
                        'vision.lock_s > 0 -- turn both on together.'),
        DeclareLaunchArgument('lock_class', default_value=''),
        DeclareLaunchArgument('camera',        default_value='forward',
                              description='Camera profile (forward|downward|laptop|auto). '
                                          'Drives node names: mongla_detector_<camera>.'),
        DeclareLaunchArgument('device',        default_value='-1',
                              description='/dev/videoN index; -1 = use profile default'),
        # PORT-STABLE identity, same as vision_dual. On the vehicle the forward/downward
        # USB cameras do NOT enumerate at a stable int index (the raw /dev/videoN
        # renumbers on reboot/re-plug and silently swaps the two identical cameras).
        # Leave this EMPTY and the node auto-binds /dev/mongla_cam_<camera> WHEN THAT
        # SYMLINK EXISTS (vehicle) -- so a single-cam launch always opens the right
        # physical camera. A non-empty value forces a specific device (overrides the
        # symlink); on a dev box with no symlink it falls back to the int `device`.
        DeclareLaunchArgument('device_path',   default_value='',
                              description='override device (empty = auto /dev/mongla_cam_<camera> '
                                          'symlink if present, else int `device`)'),
        DeclareLaunchArgument('width',         default_value='640'),
        DeclareLaunchArgument('height',        default_value='480'),
        # 0 = take the fps from the named camera profile. A non-zero value
        # overrides it. This defaulted to 30 and was ALSO wired into
        # publish_rate_hz, so every named profile's fps was silently
        # overridden by this default -- `camera:=pi_forward` (210 fps)
        # published at 29.999 Hz and nothing said so.
        DeclareLaunchArgument('fps',           default_value='0',
                              description='0 = use the camera profile fps'),
        DeclareLaunchArgument('video_file',    default_value='',
                              description='Path to a video file; when set, replaces the live webcam'),
        DeclareLaunchArgument('topic',         default_value='',
                              description='ROS image topic to consume (bag replay / re-published stream). '
                                          'Ignored when video_file is set.'),
        DeclareLaunchArgument('loop',          default_value='true',
                              description='Loop the video file at EOF (video_file only)'),
        DeclareLaunchArgument('model',         default_value='yolov11n',
                              description='Model stem (models/) or .pt path (single-model mode). '
                                          'Pool: gate_sharks / gate_flare_medium_100ep.'),
        DeclareLaunchArgument('models',        default_value='',
                              description='CSV name=stem registry for hot model switching: '
                                          '"gate=gate_nano_100ep,combined=gate_flare_medium_100ep"'),
        DeclareLaunchArgument('active_model',  default_value='',
                              description='Registry key to start with (requires models:="...")'),
        DeclareLaunchArgument('classes',       default_value='',
                              description='CSV class filter; empty = all model classes'),
        DeclareLaunchArgument('conf',          default_value='0.45'),
        DeclareLaunchArgument('iou',           default_value='0.5'),
        DeclareLaunchArgument('device_cls',    default_value='auto',
                              description='Inference device for a .pt (auto | cuda:0 | cpu); '
                                          'a .hef ignores it'),
        DeclareLaunchArgument('imgsz',         default_value='640',
                              description='Inference square size for a .pt. A .hef bakes its '
                                          'input size at compile time and ignores this.'),
        DeclareLaunchArgument('max_det',       default_value='100',
                              description='Post-NMS detection cap (runtime; lower toward ~10 if '
                                          'NMS is the FPS bottleneck on busy frames).'),
        DeclareLaunchArgument('paused',        default_value='false',
                              description='Start the detector paused (resume_detector(camera) per task)'),
        DeclareLaunchArgument('debug_image_hz', default_value='10.0',
                              description='Annotated image_debug publish rate (raise toward inference '
                                          'FPS for a smoother vision_display picture)'),
        DeclareLaunchArgument('viewer',        default_value=launch_defaults.has_screen(),
                              description='Open the OpenCV vision_display HUD. Default: '
                                          'only when there is a screen (DISPLAY or '
                                          'WAYLAND_DISPLAY), so a headless Kutum keeps running'),
        DeclareLaunchArgument('tracking',      default_value='true',
                              description='Start tracker_node (Roboflow OC-SORT/ByteTrack + Kalman)'),
        DeclareLaunchArgument('tracker_type',  default_value='ocsort',
                              description='Tracker engine: ocsort (default) | bytetrack | legacy_bytetrack'),
        # The tracker's windows (track_buffer, max_predict_s) and min_hits are
        # node defaults, not launch arguments: one value, seconds on capture
        # time, ordered against the coast ladder by
        # test_coast_ladder_ordering.py. A deck sets them under `nodes:`.
        # The downward camera as a velocity sensor (flow_node, the same node
        # vision_pi starts). flow:=true is what makes calc_distance('start' /
        # 'stop') answer: it publishes distance_traveled from GATED velocity.
        DeclareLaunchArgument('flow',            default_value='false',
                              description='Start flow_node on the downward camera '
                                          '(velocity, and calc_distance start/stop).'),
        DeclareLaunchArgument('pool_depth_m',    default_value='nan',
                              description='Water depth in metres. REQUIRED with flow:=true -- '
                                          'the node refuses to publish without it.'),
        # The rest of the venue, as vision_pi takes it: the floor range gives
        # the height its sigma, the tile its own scale, the lanes a heading.
        DeclareLaunchArgument('pool_depth_min_m', default_value='nan',
                              description='Shallowest floor depth, metres (the sigma).'),
        DeclareLaunchArgument('pool_depth_max_m', default_value='nan',
                              description='Deepest floor depth, metres (the sigma).'),
        DeclareLaunchArgument('tile_m', default_value='0.0',
                              description='Floor tile pitch, metres; 0 = off.'),
        DeclareLaunchArgument('lane_lines', default_value='false',
                              description='Read the lane line as a heading bound.'),
        DeclareLaunchArgument('hud_distance',    default_value='true',
                              description='HUD pre-arms the distance panel.'),
    ]

    cam        = LaunchConfiguration('camera')
    video_file = LaunchConfiguration('video_file')
    topic      = LaunchConfiguration('topic')

    # Source: file > topic > live webcam. The camera_node always runs and
    # republishes to /mongla/vision/<camera>/image_raw so detector + viewer
    # use one topic contract regardless of source.
    source_expr = PythonExpression([
        "'video_file' if '", video_file, "' else ('ros_topic' if '", topic, "' else '')"])
    # A named profile only applies to a live webcam; file/topic sources skip it.
    profile_expr = PythonExpression([
        "'' if ('", video_file, "' or '", topic, "') else ('",
        LaunchConfiguration('profile'), "' or '", cam, "')"])
    video_file_mode = PythonExpression(["True if '", video_file, "' else False"])

    # Per-camera node names -- the single naming rule the DSL relies on.
    cam_node = ['mongla_camera_',  cam]
    det_node = ['mongla_detector_', cam]
    trk_node = ['mongla_tracker_',  cam]

    # Detector: process default warn (kills framework gibberish) but pin THIS
    # node's own logger to info so its always-on operator alignment line shows.
    _DET_QUIET = ['--log-level', 'warn', '--log-level', det_node + [':=info']]

    camera_node = partial(
        Node,
        package='mongla_vision', executable='camera_node', name=cam_node,
        output='screen', ros_arguments=_QUIET, additional_env=_QUIET_ENV,
        parameters=[{
            'profile':         profile_expr,
            'source':          source_expr,
            'name':            cam,
            'topic':           topic,
            'device':          LaunchConfiguration('device'),
            # PORT-STABLE identity: an empty device_path falls back to the
            # /dev/mongla_cam_<camera> udev symlink WHEN IT EXISTS (vehicle), else
            # '' -> the int device index (dev box). Keeps forward/downward immune
            # to /dev/videoN renumbering on reboot/re-plug (the raw index is NOT
            # stable — the enumeration order flips, swapping the two identical cams).
            'device_path':     PythonExpression([
                "'", LaunchConfiguration('device_path'), "'",
                " or (lambda p: p if __import__('os').path.exists(p) else '')"
                "('/dev/mongla_cam_' + '", cam, "')"]),
            'path':            video_file,
            'loop':            LaunchConfiguration('loop'),
            'width':           LaunchConfiguration('width'),
            'height':          LaunchConfiguration('height'),
            'fps':             LaunchConfiguration('fps'),
            'publish_rate_hz': LaunchConfiguration('fps'),
        }],
    )

    detector_node = partial(
        Node,
        package='mongla_vision', executable='detector_node', name=det_node,
        output='screen', ros_arguments=_DET_QUIET, additional_env=_QUIET_ENV,
        parameters=[{
            'camera':              cam,
            'model_path':          LaunchConfiguration('model'),
            'models':              LaunchConfiguration('models'),
            'active_model':        LaunchConfiguration('active_model'),
            'device':              LaunchConfiguration('device_cls'),
            'classes':             LaunchConfiguration('classes'),
            'conf':                LaunchConfiguration('conf'),
            'iou':                 LaunchConfiguration('iou'),
            'imgsz':               LaunchConfiguration('imgsz'),
            'max_det':             LaunchConfiguration('max_det'),
            'half':                True,
            'paused':              LaunchConfiguration('paused'),
            'publish_debug_image': True,
            'debug_image_hz':      LaunchConfiguration('debug_image_hz'),
        }],
    )

    tracker_node = partial(
        Node,
        package='mongla_vision', executable='tracker_node', name=trk_node,
        output='screen', ros_arguments=_QUIET, additional_env=_QUIET_ENV,
        parameters=[{
            'camera':             cam,
            'tracker_type':       LaunchConfiguration('tracker_type'),
            # Clamp the tracker's confidence gates to the detector's floor.
            # Above it NO track is created and /tracks stays empty while every
            # node looks healthy -- measured at 0.0 % presence on real footage.
            'detector_conf':      LaunchConfiguration('conf'),
        }],
        condition=IfCondition(LaunchConfiguration('tracking')),
    )

    flow_node = partial(
        Node,
        package='mongla_vision', executable='flow_node',
        name='mongla_flow_velocity', output='screen', ros_arguments=_QUIET,
        additional_env=_QUIET_ENV,
        parameters=[{
            'camera':       cam,
            # The hardware profile, even on a replay: footage of the downward
            # unit still needs its lens. flow_node binds the calibration from
            # it exactly as camera_node does, and refuses velocity when none
            # declares it (#80).
            'profile':      PythonExpression([
                "'", LaunchConfiguration('profile'), "' or '", cam, "'"]),
            'pool_depth_m': ParameterValue(LaunchConfiguration('pool_depth_m'), value_type=float),
            'pool_depth_min_m': ParameterValue(LaunchConfiguration('pool_depth_min_m'), value_type=float),
            'pool_depth_max_m': ParameterValue(LaunchConfiguration('pool_depth_max_m'), value_type=float),
            'tile_m':       ParameterValue(LaunchConfiguration('tile_m'), value_type=float),
            'lane_lines':   ParameterValue(LaunchConfiguration('lane_lines'), value_type=bool),
        }],
        # Flow measures velocity over the floor, so only on the downward camera:
        # bringup passes flow:=true by default and this launch's camera defaults
        # to forward, which ran flow on the forward view and published velocity
        # nobody could use.
        condition=IfCondition(PythonExpression([
            "'", LaunchConfiguration('flow'), "'.lower() == 'true' and '",
            cam, "' == 'downward'"])),
    )

    lock_node = partial(
        Node,
        package='mongla_vision', executable='lock_node',
        name=['mongla_lock_', cam], output='screen',
        parameters=[{
            'camera':       cam,
            'target_class': LaunchConfiguration('lock_class'),
            'follow':       True,
            # Asked for unconditionally: lock_node logs `anchor DISABLED ...
            # the follower rung still runs` when no xfeat_*.onnx resolves, so
            # a flag here would only disable a rung that self-disables.
            'anchor':       True,
        }],
        condition=IfCondition(LaunchConfiguration('lock')),
    )

    image_viewer = Node(
        package='mongla_vision', executable='vision_display',
        name='mongla_image_view', output='screen', additional_env=_QUIET_ENV,
        parameters=[{
            'camera':          cam,
            'video_file_mode': video_file_mode,
            'hud_distance':    LaunchConfiguration('hud_distance'),
        }],
        condition=IfCondition(LaunchConfiguration('viewer')),
    )

    # Quitting the viewer (Q) tears down the group; a viewer that crashed or
    # lost its screen does not (a tetherless run must keep its vision).
    shutdown_on_viewer_exit = launch_defaults.viewer_quit_shuts_launch(image_viewer)

    # `launch: vision:` in ~/.mongla/bringup.yaml re-defaults these, and its
    # `nodes:` reach the nodes below -- only when this file is the one typed.
    args, settings = launch_defaults.for_launch_file(args, __file__)

    return LaunchDescription(
        args + settings + [
            # Each restarts 2 s after it dies mid-run, three times, then stays
            # down (`launch_respawn`). The viewer does not: closing it ends the
            # group on purpose.
            *respawning(camera_node, 'the camera'),
            *respawning(detector_node, 'the detector'),
            *respawning(tracker_node, 'the tracker'),
            *respawning(lock_node, 'the lock ladder'),
            *respawning(flow_node, 'the flow node'),
            image_viewer, shutdown_on_viewer_exit]
    )
