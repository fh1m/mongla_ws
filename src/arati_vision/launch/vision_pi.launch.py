"""Two cameras + one Hailo detector process, on the Pi 5 + AI HAT+.

This is `vision_dual` for the Pi, and it differs in exactly three ways -- each
of which is a thing that was silently wrong before:

1. One detector process, not two. The chip allows one VDevice per process, so
   `vision_dual`'s second `detector_node` dies with
   HAILO_OUT_OF_PHYSICAL_DEVICES (74) and the two-camera path has never
   started here. `detector_dual_node` holds both, keeps both node names, and
   hands the chip's single activation back and forth (4.15 ms a swap; zero
   swaps under the mission model, where one camera is live and the other is
   paused).

2. conf IS THE MODEL'S MEASURED BAR, 0.45 for gate_sharks (3.2 % false
   positives there, 40.8 % at the 0.15 this file used to ship -- the model's
   sidecar, measured-bars §59). Our HEFs bake the NMS floor at 0.05 so the
   runtime `conf` is the only bar that decides; the old "INT8 costs ~0.08"
   allowance was retracted (§66: a healthy build loses ~0.01).

3. The calibration is passed, by name, for both cameras. Without it
   `CameraInfo.k` publishes all-zero and every pixel->bearing conversion
   silently falls back to a GUESSED field of view -- on a stack whose whole
   uplink contract is bearings. The measured intrinsics
   (63.8 deg in air; 46.7 deg in water by Snell) exist as a file and were reaching
   nothing.

    ros2 launch arati_vision vision_pi.launch.py \\
        fwd_model:=gate_sharks fwd_classes:=gate,shark,shaw_fish \\
        dwn_model:=bin_fire_blood     dwn_classes:=fire,blood
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from arati_runtime import launch_defaults
from arati_runtime.launch_respawn import respawning

# Framework chatter off, our own nodes at info. Same convention as the other
# launch files: a process default of `warn` with per-logger `info` pins.
# Process default `warn` to silence rcl/rmw framework chatter, then the nodes
# we actually want pinned back to `info` BY NAME.
#
# The pin was missing here and the process default alone silenced two things
# the operator depends on:
#
#   * the always-on `[ offset lat=.. depth=..px ]` alignment readout, which is
#     the pool-day bearing telemetry and is emitted at INFO by
#     `DetectorNode._log_alignment` (detector_publish.py)
#   * the 0.1 Hz chip-efficiency line, which reports whether the chip is only
#     ever seeing the freshest frame -- visible ONLY when it was broken,
#     because the healthy case logs at info and the failure at warn
#
# `vision.launch.py` has always pinned its detector; this launch -- the one
# the vehicle actually runs -- did not. Every node in the composed process
# needs naming individually, because a log level is per-LOGGER and the
# composed process holds five of them.
_QUIET = ['--log-level', 'warn']
for _n in ('arati_detector_dual',
           'arati_detector_forward', 'arati_detector_downward',
           'arati_camera_forward', 'arati_camera_downward',
           # The composed lock ladders: their info lines are where the anchor
           # says whether XFeat landed on the Hailo-8 or fell back to the CPU.
           # Filtered out, a vehicle running the 4.5x slower path looked
           # identical to one on the chip.
           'arati_lock_forward', 'arati_lock_downward',
           # Composed flow: its once-a-second line is the only place an
           # operator sees it refusing, and why.
           'arati_flow_velocity'):
    _QUIET += ['--log-level', f'{_n}:=info']


def _calib(name: str) -> str:
    """Path to a calibration JSON in the installed share, or '' if absent.

    Empty rather than a missing path: `camera_node` treats '' as "no
    calibration" and says so, while a path that does not exist reads as a
    configuration error for a camera nobody has calibrated yet.
    """
    try:
        p = os.path.join(get_package_share_directory('arati_vision'),
                         'config', 'calibration', name)
        return p if os.path.exists(p) else ''
    except Exception:
        return ''


def arguments() -> list:
    """Every argument this launch declares, with its default.

    A function so `bringup.launch.py` can re-declare the ones it does not
    own from HERE, the one place their defaults are written, and so a
    vision setting reaches `~/.arati/bringup.yaml` and the bringup command
    line like any other (see `VISION_PI_PASSTHROUGH` there).
    """
    return [
        DeclareLaunchArgument('fwd_profile', default_value='pi_forward'),
        DeclareLaunchArgument('dwn_profile', default_value='pi_downward'),
        DeclareLaunchArgument('fwd_model',   default_value='gate_sharks'),
        DeclareLaunchArgument('dwn_model',   default_value='bin_fire_blood'),
        DeclareLaunchArgument('fwd_models',  default_value=''),
        DeclareLaunchArgument('dwn_models',  default_value=''),
        # Which of `*_models` is live. A COMMA-SEPARATED value runs several on
        # every frame -- `fwd_active:=gate_sharks,gate_seg` gives
        # detection and segmentation merged into one detection array and one
        # contour message. The first name stays "the" model: it owns the class
        # filter and the published vision_info. Empty means the registry's
        # first entry, which is what shipped before this existed.
        #
        # Requires a registry. `*_active` selects FROM `*_models`, so both
        # must be given and every name must appear in the registry:
        #
        #     fwd_models:=gate_sharks,yolov8n_seg \
        #     fwd_active:=gate_sharks,yolov8n_seg
        #
        # A single-model launch (`fwd_model:=`) has no registry to select from
        # and the node REFUSES any `active_model` that is not the loaded stem.
        # Verified on the vehicle: the registry form brings up both models on
        # the forward camera beside the downward detector -- three network
        # groups resident -- and logs the cost warning.
        #
        # Not free. The accelerator runs one graph at a time and each
        # handover costs ~4 ms, so two models is the SUM plus the swaps --
        # measured 37.5 Hz for a pair against 95 Hz for one.
        # The downward camera's job. true: it detects, and flow shares its
        # frames (the bench arrangement, one camera doing both). false: it is
        # the flow sensor and nothing else, which is what the vehicle's
        # monochrome downward camera is for. Then its process holds the camera
        # and flow only: no detector, lock ladder, tracker or pose solver, no
        # Hailo graph, and frames decoded to one channel. Composed beside the
        # detector, flow got about 110 of the camera's 204 frames a second
        # (measured-bars 89), and the speed it can follow scales with that
        # rate. A mission then finds no downward detector and must branch on
        # `camera_available('downward')`.
        DeclareLaunchArgument(
            'dwn_detect', default_value='false',
            description='false: the downward camera feeds optical flow only '
                        '(the monochrome flow camera). No downward detector. '
                        'true: detect on it too, at about half the flow rate.'),
        DeclareLaunchArgument('fwd_active',  default_value=''),
        DeclareLaunchArgument('dwn_active',  default_value=''),
        # The outline topic. On by default and cheap -- measured 0.075 ms for
        # one box and 0.46 ms for three masks against a ~10.5 ms frame -- but
        # switchable, because an evidence topic should be a parameter rather
        # than a branch.
        DeclareLaunchArgument('contours',    default_value='true'),
        DeclareLaunchArgument('fwd_classes', default_value=''),
        DeclareLaunchArgument('dwn_classes', default_value=''),
        DeclareLaunchArgument(
            'conf', default_value='0.45',
            description="The acting bar: gate_sharks' measured bar. Another "
                        "model's bar is in its <stem>.yaml; see the module "
                        'docstring.'),
        # Boxes from here up to `conf` go to the tracker and the lock ladder
        # only (`candidates`), where they can keep a target and never start
        # one. On by the owner's decision; the HELD rung they feed passes its
        # accuracy bar and misses its safety bar (measured-bars section 72).
        # 0.0 turns it off. Below the HEF's baked 0.05 nothing exists.
        DeclareLaunchArgument('assoc_conf', default_value='0.10'),
        DeclareLaunchArgument('max_det',   default_value='100'),
        # The range crop (detection/rangecrop.py): off until it is measured
        # on the vehicle's own approach, because while active it halves the
        # field of view a search needs.
        DeclareLaunchArgument('range_crop', default_value='false'),
        DeclareLaunchArgument('imgsz',     default_value='640'),
        DeclareLaunchArgument(
            'paused', default_value='true',
            description='Start both detectors paused. The mission resumes the '
                        'one it needs; leaving BOTH live makes them compete '
                        'for the chip (~35 Hz each instead of ~98). '
                        'paused:=false to watch both streams with no mission.'),
        DeclareLaunchArgument('viewer',    default_value='false'),
        DeclareLaunchArgument('tracking',  default_value='true'),
        DeclareLaunchArgument('tracker_type', default_value='ocsort'),
        # Exposed so the A/B is RUNNABLE. `kalman_adaptive_noise` is read at
        # node construction, so `ros2 param set` cannot flip it afterwards --
        # and an arg the launch file does not declare is SILENTLY DROPPED, so
        # `:=false` read back as True and both arms of the A/B were identical.
        # Third appearance of that trap; the fix is to declare the argument.
        DeclareLaunchArgument('kalman_adaptive_noise', default_value='true'),
        # These were the wrong way round, and both halves were live.
        # The only calibration we hold declares itself, in its own metadata,
        # as `pi_test_global_shutter (Microdia USB)` -- USB vendor 0c45,
        # which is the SONIX unit, which is the DOWNWARD camera. It was
        # committed on 2026-09-03, FOUR DAYS BEFORE the udev rules were found
        # to have the two cameras swapped, so it was named for the camera the
        # system then believed it was looking at.
        #
        # The consequence ran both ways. The FORWARD Fantech published
        # CameraInfo with a 63.82 deg HFOV that belongs to a different lens,
        # so every pixel->bearing on the srot vision uplink was computed with
        # the wrong focal length. And the DOWNWARD camera -- the DVL, the one
        # whose intrinsics round 38 measured a 3.08 % axis asymmetry to fix --
        # got NO calibration at all, so `flow_node` fell back to one focal
        # length and the frame centre. The fix was verified in a tool that
        # passed the path by hand and never reached the launch.
        #
        # Both are WIRED BY NAME rather than hardcoded. `_calib` returns ''
        # when a file is absent, so a camera with no calibration says so, and
        # a new one is live the moment `fov_solve.py --install` writes the
        # file (the Fantech's, 2026-09-07, is in config/calibration). Nobody has
        # to remember to come back and change a launch default, which is the
        # step that would otherwise be forgotten between calibrating the
        # camera and the calibration actually reaching it -- the exact class
        # of gap that produced the wrong-camera bug above.
        DeclareLaunchArgument(
            'dwn_calibration',
            default_value=_calib('pi_downward_1280x720.json')),
        DeclareLaunchArgument(
            'fwd_calibration',
            default_value=_calib('pi_forward_1280x720.json')),
        # THE DVL. flow_node existed only as a setup.py entry point -- in no
        # launch file at all -- so the bottom-camera velocity sensor had to be
        # started by hand, which on a pool deck means it does not get started.
        # ON: it is the vehicle's only velocity sensor, and localization
        # drifts without it. It still REFUSES to publish a speed until it has
        # a height (`pool_depth_m`, or the floor tiles) and the board's gyro:
        # height is a clean multiplier on every velocity, and an underived one
        # is a confident wrong speed. Refusing is loud (quality 0 and a reason
        # in the log), and bringup_check says which input is missing.
        DeclareLaunchArgument('flow', default_value='true'),
        # The lock ladder: the follower and the XFeat anchor. It publishes `<ns>/lock`, NEVER `/detections`: a followed or anchored
        # box on the detector's topic is indistinguishable from something the
        # detector saw, and every consumer including the HUD would report a
        # detection that never happened.
        #
        # ON. The manager consults it whenever detection drops out
        # (`vision.lock_s` 1.0, vision_tunables.py), and its XFeat bank is
        # what publishes loop-closure fixes to localization. A target lost for
        # want of the rung that holds it through a gap costs the task, so the
        # ladder is not a place to save CPU. Measured with both detectors,
        # the ladder and flow live in one direct process: forward 29.8 Hz (the
        # camera's rate), downward 32.4 to 33.1 Hz, 2.7 GB free (measured-bars
        # 87). Its old A/B (23 to 30 % of the detection rate) was taken
        # through the service, before measured-bars 86.
        DeclareLaunchArgument(
            'lock', default_value='true',
            description='Run the lock ladder (follower + XFeat anchor), '
                        'publishing <ns>/lock and loop-closure fixes. The '
                        'manager steers on it when detection drops out '
                        '(vision.lock_s).'),
        DeclareLaunchArgument(
            'lock_class', default_value='',
            description='Class the ladder locks onto. Empty = whatever the '
                        'detector is publishing.'),
        DeclareLaunchArgument(
            'dwn_lock_class', default_value='',
            description='Class the DOWNWARD ladder follows. Empty = any '
                        'class, and no 6-DoF pose (the geometry table is '
                        'keyed by class).'),
        DeclareLaunchArgument(
            'pool_depth_m', default_value='nan',
            description='Water depth in metres. REQUIRED with flow:=true -- '
                        'the node refuses to publish velocity without it.'),
        DeclareLaunchArgument(
            'pool_depth_min_m', default_value='nan',
            description='Shallowest floor in the venue, metres (#35). With '
                        'pool_depth_max_m, flow\'s sigma carries the scale '
                        'error a sloping floor makes. nan = declare it flat.'),
        DeclareLaunchArgument(
            'pool_depth_max_m', default_value='nan',
            description='Deepest floor in the venue, metres (#35).'),
        DeclareLaunchArgument(
            'tile_m', default_value='0.0',
            description='Floor tile pitch in metres, measured on deck. 0 = '
                        'OFF. Sets height from the floor and publishes the '
                        'grid angle that bounds yaw drift. A wrong value '
                        'rescales every height silently -- measure it.'),
        DeclareLaunchArgument(
            'caustics', default_value='true',
            description='flow: erode sun caustics, refuse a bare floor under them, and read '
                        'the floor from the whole picture when the tracker follows the '
                        'light (false = always track the raw floor; A/B switch)'),
        DeclareLaunchArgument(
            'bank_forward', default_value='',
            description='checkpoint bank (.npz) preloaded into the FORWARD '
                        'lock node, from tools/pool/build_practice_bank.py. Empty '
                        'learns live. A preloaded reference is trusted exactly '
                        'like a live one -- it clears MIN_INLIERS or it does '
                        'not answer.'),
        DeclareLaunchArgument(
            'bank_downward', default_value='',
            description='checkpoint bank (.npz) preloaded into the DOWNWARD '
                        'lock node -- places rather than props.'),
        DeclareLaunchArgument(
            'lane_lines', default_value='false',
            description='Read the lane line (heading mod 180) for the yaw '
                        'drift bound. OFF: a path marker is also a dark band. '
                        'Enable on a floor with lanes and no markers.'),
        DeclareLaunchArgument(
            'medium', default_value='water',
            description="The medium the VEHICLE is in. 'water' engages the "
                        "flat-port rectification in flow_node, lock_node AND "
                        "pnp_node; 'air' for a dry bench run. Was "
                        "'flow_medium' when only the flow node read it -- one "
                        "value, so one argument, or the three drift apart and "
                        "each reports a plausible number."),
        # 0 = the profile's own rate (210), AND THAT REVERSES THE 60 THIS
        # Shipped with last round. The cap was measured correctly and is now
        # wrong, because the mailbox changed what a captured frame costs.
        #
        # The cap's evidence: uncapped 20.2/21.3 det/s, capped-60 32.3/31.2 --
        # +53 %. True at the time. `cap.read()` DECODED every frame back then,
        # so a camera outrunning its consumer burned a core on JPEGs nobody
        # used, and throttling the camera throttled the waste.
        #
        # The mailbox decoupled them. The pump COPIES (13 us) and does not
        # decode; `read()` decodes only the frames a consumer actually takes.
        # So capture rate is now a LATENCY knob rather than a throughput one --
        # frame age at dequeue is about one capture period. Measured with the
        # consumer pinned at 30 Hz and decode on demand:
        #
        #     capture  30    age 46.12 ms   p95 59.52    CPU 8.0 %
        #     capture  60    age 23.54 ms   p95 33.32    CPU 7.8 %
        #     capture 120    age 13.45 ms   p95 18.09    CPU 8.0 %
        #     capture 210    age  8.94 ms   p95 14.28    CPU 7.8 %
        #
        # 2.6x fresher for the SAME CPU. The 60 was costing 14.6 ms of age and
        # buying nothing once the decode stopped being per-captured-frame.
        #
        # MJPEG stays the format, and that is also measured rather than
        # inherited: YUYV needs no decode (0.55 ms vs 1.94) but 640x360 YUYV is
        # 450 kB a frame and the bus caps it at 35.4 Hz -- age 20 ms. Paying
        # 1.4 ms of CPU to halve the age is the right side of that trade.
        DeclareLaunchArgument('fwd_fps', default_value='0'),
        DeclareLaunchArgument('dwn_fps', default_value='0'),
        # Capture fast, publish at the consumer's rate. These are different
        # knobs and conflating them cost a measured regression: uncapping
        # `fps` alone took the image age down (26.0 -> 23.6 ms) and pushed the
        # DETECTION age UP (47.5 -> 62.6), because every captured frame was
        # also PUBLISHED -- 94 messages a second of 691 kB each, which the
        # executor and DDS pay for whether or not anyone wanted them.
        #
        # The mailbox decouples capture from DECODE. This decouples capture
        # from TRANSPORT: the pump keeps the newest frame available at 210 Hz
        # for ~0 CPU, and the publish hands over whichever one is newest when
        # the consumer's period comes round. 0 = publish every captured frame.
        #
        # 40 because it is the measured knee, capture pinned at 210:
        #
        #     publish every frame (~107 Hz)   detections 55.3 ms  p95 79.0
        #     publish  60 Hz                  detections 36.6 ms  p95 51.3
        #     publish  40 Hz                  detections 31.7 ms  p95 39.6
        #
        # Slower publishing gives FRESHER detections, which is only paradoxical
        # if you think of the topic as a stream. It is a mailbox: the consumer
        # reads about 36 Hz whatever we publish, so anything above that is
        # 691 kB messages the executor serialises and the consumer discards --
        # work that delays the frame it does want. 40 is matched to the
        # consumer; lower would starve it.
        DeclareLaunchArgument('fwd_publish_hz', default_value='40'),
        DeclareLaunchArgument('dwn_publish_hz', default_value='0'),
        DeclareLaunchArgument(
            'replay', default_value='false',
            description='Consume image_raw from a RECORDED BAG instead of a '
                        'camera. Build no camera, keep every detector, and let '
                        '`ros2 bag play` drive the graph. This is how a '
                        'recorded session becomes a regression fixture: the '
                        'detector, tracker, lock ladder and checkpoint bank '
                        'all run for real, on input that never changes.'),
        # Two detectors share one process, because the chip opens directly for
        # one only, and its service adds 6 ms to every inference (measured-bars
        # 86). A bottom camera that does not detect never opens the chip, so it
        # gets a process of its own: beside a working detector its floor speed
        # was late, and POS_HOLD drifted (measured-bars 165).
        DeclareLaunchArgument(
            'split', default_value='auto',
            description='One vision process per camera. auto: when the bottom '
                        'camera does not detect, so the forward one still opens '
                        'the chip directly. true: always; two detectors then '
                        'share the chip through the HailoRT service, 6 ms slower '
                        'an inference (measured-bars 86). false: one process.'),
        # `topic:/name` puts a topic of JPEGs in the camera's place: the
        # simulator's cameras (arati_sim), through everything after the lens.
        DeclareLaunchArgument('fwd_device_path', default_value=''),
        DeclareLaunchArgument('dwn_device_path', default_value=''),
        DeclareLaunchArgument(
            'stereo', default_value='',
            description='The calibration file of the forward pair (arati_vision/stereo_range.py): a range from two eyes for every box, '
                        'which the manager puts beside the range its size gives. Empty = one eye. The vehicle has no such file yet.'),
        DeclareLaunchArgument('stereo_left', default_value='/arati/vision/forward/stream/compressed',
                              description='The left eye\'s JPEGs, the eye that detects.'),
        DeclareLaunchArgument('stereo_right', default_value='/arati/vision/forward_right/stream/compressed',
                              description='The right eye\'s JPEGs, stamped with the same instant.'),
    ]


def generate_launch_description():
    args = arguments()

    # No separate camera processes. The cameras live inside the same process
    # as the detectors now, so their frames reach inference by reference
    # instead of by topic -- see `detector_dual_node`. Their parameters arrive
    # here `fwd_cam_`/`dwn_cam_`-prefixed for the same reason the detectors'
    # do: launch's `name=`/`parameters=` are process-wide.

    both_detect = PythonExpression(["'", LaunchConfiguration('dwn_detect'), "'.lower() == 'true'"])
    split = PythonExpression(["'", LaunchConfiguration('split'), "'.lower() == 'true' or ('",
                              LaunchConfiguration('split'), "'.lower() == 'auto' and not ", both_detect, ")"])

    # No `name=` here, deliberately. Launch implements it as `-r __node:=`,
    # which is PROCESS-wide: setting it renamed all THREE nodes in this process
    # to `arati_detector_dual` and ros2 warned about duplicate names. The
    # launcher's own default name is already `arati_detector_dual`, and the two
    # detectors name themselves.
    def detectors(cameras: str = '', fallback: str = '', condition=None,
                  prefer: str = '') -> Node:
        """The vision process. With `cameras`, one of a pair: each camera,
        its detector and its lock ladder in a process of their own, sharing
        the chip through the HailoRT service. A node-targeted remap renames
        only the launcher, so the detector and camera nodes keep their names.
        `fallback` is ARATI_HAILO_FALLBACK (hailo_device.py): if the service
        is lost the forward process opens the chip itself and the downward
        one stops, so the forward detector is the one that survives.
        `prefer` is ARATI_HAILO_PREFER: 'direct' for the single process,
        or for the only one that detects: the chip's only user skips the
        service's round trip."""
        extra = {'cameras': cameras} if cameras else {}
        remap = (['-r', f'arati_detector_dual:__node:=arati_vision_{cameras}']
                 if cameras else [])
        return Node(
            package='arati_vision', executable='detector_dual_node',
            output='screen', ros_arguments=_QUIET + remap,
            additional_env=({**({'ARATI_HAILO_FALLBACK': fallback} if fallback else {}),
                             **({'ARATI_HAILO_PREFER': prefer} if prefer else {})}
                            or None),
            condition=condition,
            parameters=[extra, {
                'fwd_model_path': LaunchConfiguration('fwd_model'),
                'dwn_model_path': LaunchConfiguration('dwn_model'),
                'fwd_models':     LaunchConfiguration('fwd_models'),
                'dwn_models':     LaunchConfiguration('dwn_models'),
                'fwd_active_model': LaunchConfiguration('fwd_active'),
                'dwn_active_model': LaunchConfiguration('dwn_active'),
                'publish_contours': LaunchConfiguration('contours'),
                'fwd_classes':    LaunchConfiguration('fwd_classes'),
                'dwn_classes':    LaunchConfiguration('dwn_classes'),
                'fwd_conf':       LaunchConfiguration('conf'),
                'dwn_conf':       LaunchConfiguration('conf'),
                'fwd_assoc_conf': LaunchConfiguration('assoc_conf'),
                'dwn_assoc_conf': LaunchConfiguration('assoc_conf'),
                'imgsz':          LaunchConfiguration('imgsz'),
                'max_det':        LaunchConfiguration('max_det'),
                'range_crop':      ParameterValue(
                    LaunchConfiguration('range_crop'), value_type=bool),
                'paused':         LaunchConfiguration('paused'),
                'replay':         LaunchConfiguration('replay'),
                # The Hailo backend ignores it (`**_ignored`). `auto` never raises,
                # and gives a .pt the graphics card where there is one (the simulator).
                'device':         'auto',
                'half':           False,

                'fwd_cam_profile':         LaunchConfiguration('fwd_profile'),
                'dwn_cam_profile':         LaunchConfiguration('dwn_profile'),
                'fwd_cam_device_path':     LaunchConfiguration('fwd_device_path'),
                'dwn_cam_device_path':     LaunchConfiguration('dwn_device_path'),
                'fwd_cam_calibration':     LaunchConfiguration('fwd_calibration'),
                'dwn_cam_calibration':     LaunchConfiguration('dwn_calibration'),
                'fwd_cam_fps':             LaunchConfiguration('fwd_fps'),
                'dwn_cam_fps':             LaunchConfiguration('dwn_fps'),
                'fwd_cam_publish_rate_hz': LaunchConfiguration('fwd_publish_hz'),
                'dwn_cam_publish_rate_hz': LaunchConfiguration('dwn_publish_hz'),

                # The lock ladder, in this process. It was two separate
                # lock_node processes; the Hailo allows one VDevice per process, so
                # with XFeat on the chip they raced the detector for it. Composed,
                # all of them share one VDevice. Why each value is passed:
                #   anchor_xfeat_hef -- XFeat on the Hailo-8 (B-62, 17.65 ms p50
                #                       against 32.9 ms on the CPU), safe only
                #                       because the lock shares this process's
                #                       VDevice
                #   medium        -- the shared calibrated pixel model
                # The ladder's bar (act_conf) and place
                # recognition are NOT plumbed: they are node parameters, set on
                # the deck under `nodes:` (arati_lock_forward / _downward), so
                # every launch path behaves alike.
                'lock':                   ParameterValue(
                    LaunchConfiguration('lock'), value_type=bool),
                'lock_follow':            True,
                'lock_anchor':            True,
                'lock_anchor_xfeat_hef':  True,
                'medium':                 LaunchConfiguration('medium'),
                'lock_medium':            LaunchConfiguration('medium'),
                'fwd_lock_target_class':  LaunchConfiguration('lock_class'),
                'dwn_lock_target_class':  LaunchConfiguration('dwn_lock_class'),
                'fwd_lock_anchor_bank':   LaunchConfiguration('bank_forward'),
                'dwn_lock_anchor_bank':   LaunchConfiguration('bank_downward'),

                # Optical flow on the downward camera, in this process: frames
                # by reference rather than ~210 raw images a second over DDS
                # (measured-bars 87). The calibration and profile are the
                # downward camera's own, so the two cannot disagree.
                'flow':                ParameterValue(
                    LaunchConfiguration('flow'), value_type=bool),
                'dwn_detect':          ParameterValue(
                    LaunchConfiguration('dwn_detect'), value_type=bool),
                'flow_medium':         LaunchConfiguration('medium'),
                'flow_pool_depth_m':   ParameterValue(
                    LaunchConfiguration('pool_depth_m'), value_type=float),
                'flow_pool_depth_min_m': ParameterValue(
                    LaunchConfiguration('pool_depth_min_m'), value_type=float),
                'flow_pool_depth_max_m': ParameterValue(
                    LaunchConfiguration('pool_depth_max_m'), value_type=float),
                'flow_calibration':    LaunchConfiguration('dwn_calibration'),
                'flow_profile':        LaunchConfiguration('dwn_profile'),
                # Floor instruments. Both OFF by default; see flow_node.
                'flow_tile_m':         ParameterValue(
                    LaunchConfiguration('tile_m'), value_type=float),
                'flow_lane_lines':     ParameterValue(
                    LaunchConfiguration('lane_lines'), value_type=bool),
                'flow_caustic_suppression': ParameterValue(
                    LaunchConfiguration('caustics'), value_type=bool),
            }],
        )

    def when(switch: str, camera_name: str):
        """`switch`, and for the downward camera also `dwn_detect`: a tracker
        or solver with no detector upstream publishes nothing and reads as a
        healthy node."""
        if camera_name != 'downward':
            return IfCondition(LaunchConfiguration(switch))
        return IfCondition(PythonExpression([
            "'", LaunchConfiguration(switch), "'.lower() == 'true' and '",
            LaunchConfiguration('dwn_detect'), "'.lower() == 'true'"]))

    def tracker(camera_name: str) -> Node:
        return Node(
            package='arati_vision', executable='tracker_node',
            name=f'arati_tracker_{camera_name}', output='screen',
            ros_arguments=_QUIET,
            parameters=[{'camera': camera_name,
                         'tracker_type': LaunchConfiguration('tracker_type'),
                         'kalman_adaptive_noise':
                             LaunchConfiguration('kalman_adaptive_noise'),
                         # Clamp the tracker's gates to the detector's
                         # floor: above it NO track is created and
                         # /tracks stays empty while looking healthy.
                         'detector_conf': LaunchConfiguration('conf')}],
            condition=when('tracking', camera_name),
        )

    def solver(camera_name: str) -> Node:
        """The PnP solver, PER CAMERA -- started with the ladder that feeds it.

        Gated on the SAME `lock` condition on purpose. `lock_node` publishes
        correspondences and no longer solves, so a ladder without its solver
        would leave `target_pose` silent while every node looked healthy --
        the capability-present-but-unreachable failure this stack keeps
        hitting.
        """
        return Node(
            package='arati_vision', executable='pnp_node',
            name=f'arati_pnp_{camera_name}', output='screen',
            parameters=[{
                'camera': camera_name,
                'medium': LaunchConfiguration('medium'),
            }],
            condition=when('lock', camera_name),
        )

    def solver_near(camera_name: str) -> Node:
        """The SAME solver with the gate opened up, on its own topic.

        A reprojection gate tight enough to reject a bad solve at 3 m also
        rejects a good one at 0.4 m, where the board fills the frame and a few
        pixels of contour error are ordinary -- so the close-in regime, which is
        the one a torpedo shot happens in, is exactly where the tuned number
        costs the most. BumblebeeAS run this pair on slalom rather than picking
        a number: normal, and a `_near` variant at 100.0 against 10.0.

        Publishes `/target_pose_near`. A consumer choosing between them is the
        point; merging them would make a disagreement into noise instead of
        evidence.
        """
        return Node(
            package='arati_vision', executable='pnp_node',
            name=f'arati_pnp_near_{camera_name}', output='screen',
            parameters=[{
                'camera':        camera_name,
                'medium':        LaunchConfiguration('medium'),
                'variant':       'near',
                'max_reproj_px': 100.0,
            }],
            condition=when('lock', camera_name),
        )

    def pose_fuse(camera_name):
        """Fuse the solver's per-frame poses into one answer with its support.

        Same `lock` gate as the solver that feeds it, for the same reason: a
        fuser with no pose stream publishes nothing while looking healthy.
        Publishes BESIDE `/target_pose`, never over it -- comparing an
        estimator against its own fused output is how a regression in either
        becomes visible.
        """
        return Node(
            package='arati_vision', executable='pose_fuse_node',
            name=f'arati_pose_fuse_{camera_name}', output='screen',
            parameters=[{'camera': camera_name}],
            condition=when('lock', camera_name),
        )

    def two_eyes() -> Node:
        return Node(
            package='arati_vision', executable='stereo_node', name='arati_stereo', output='screen', ros_arguments=_QUIET,
            parameters=[{'calibration': LaunchConfiguration('stereo'), 'medium': LaunchConfiguration('medium'),
                         'left_topic': LaunchConfiguration('stereo_left'), 'right_topic': LaunchConfiguration('stereo_right')}],
            condition=IfCondition(PythonExpression(["'", LaunchConfiguration('stereo'), "' != ''"])))

    # `launch: vision_pi:` in ~/.arati/bringup.yaml re-defaults these, and its
    # `nodes:` reach the nodes below -- only when this file is the one typed.
    args, settings = launch_defaults.for_launch_file(args, __file__)

    return LaunchDescription(args + settings + [
        # One BLAS thread per call, set before any node imports numpy.
        # The vehicle runs OpenBLAS (kutum/doctor.sh checks for it), whose pool
        # defaults to every core in EVERY process. The XFeat matcher already
        # splits its matmul across `MATCH_THREADS` = 2 Python threads on purpose;
        # an OpenBLAS pool under each makes 8 threads on 4 cores beside two
        # detectors and the control loop. Measured on the Pi, 1024x1024x64:
        # 4.76 ms at blas=1/split=2 against 5.33 ms at blas=4/split=2.
        SetEnvironmentVariable('OPENBLAS_NUM_THREADS', '1'),
        # Every process below restarts 2 s after it dies mid-run, three times,
        # then stays down (`launch_respawn`). The cameras live inside
        # `detectors`, so its restart also reopens a camera that vanished.
        *respawning(lambda: detectors(condition=UnlessCondition(split), prefer='direct'),
            'the detectors and cameras'),
        *respawning(lambda: detectors('forward', 'direct', IfCondition(split),
                                      PythonExpression(["'service' if ", both_detect, " else 'direct'"])),
            'the forward vision process'),
        *respawning(lambda: detectors('downward', 'none', IfCondition(split)), 'the downward vision process'),
        *respawning(lambda: tracker('forward'), 'the forward tracker'),
        *respawning(lambda: tracker('downward'), 'the downward tracker'),
        # The ladders are composed into `detectors` above (`lock:=`), not
        # started here: as separate processes they raced it for the Hailo.
        *respawning(lambda: solver('forward'), 'the forward pose solver'),
        *respawning(lambda: solver('downward'), 'the downward pose solver'),
        *respawning(lambda: solver_near('forward'), 'the forward near pose solver'),
        *respawning(lambda: solver_near('downward'), 'the downward near pose solver'),
        *respawning(lambda: pose_fuse('forward'), 'the forward pose fuse'),
        *respawning(lambda: pose_fuse('downward'), 'the downward pose fuse'),
        *respawning(two_eyes, 'the range from two eyes'),
        Node(package='arati_vision', executable='vision_display',
             name='arati_display', output='screen',
             parameters=[{'camera': 'forward'}],
             condition=IfCondition(LaunchConfiguration('viewer'))),
    ])
