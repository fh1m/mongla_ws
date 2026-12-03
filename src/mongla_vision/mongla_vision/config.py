"""Named camera profiles. THIS DICT IS THE ONE THE CODE READS.

`config/cameras.yaml` is the operator-facing copy with the full rationale, and
nothing loads it -- `get_profile` resolves against this dict. That is a trap
worth stating plainly, because it has already been walked into: switching the
Pi profiles to the low-latency source by editing only the YAML changed nothing
at all, and the launch came up on the old source with no error anywhere.

So the two files must agree, and `test_camera_profiles.py` asserts they do
rather than a docstring asking politely. If you change a profile, change both;
the test tells you when you did not.
"""
import copy



CAMERA_PROFILES = {
    # ---- Dev machine (Logitech USB RGB webcam, /dev/video4) ------------- #
    # NOTE: /dev/video0,2 on this laptop are IR (Windows Hello) cameras.
    # The Logitech C-series is on /dev/video4.  Switch with device:=N at launch.
    'laptop': {
        'source':   'webcam',
        'device':   4,
        'width':    1280,
        'height':   720,
        'fps':      30,
        'frame_id': 'laptop_cam',
    },
    'logitech': {
        'source':   'webcam',
        'device':   4,
        'width':    1280,
        'height':   720,
        'fps':      30,
        'frame_id': 'laptop_cam',
    },

    # ── Raspberry Pi 5 + AI HAT+ (see cameras.yaml for the full rationale) ──
    #
    # `fps` and `fourcc` are MEASURED on the vehicle with raw `v4l2-ctl
    # --stream-mmap`, never taken from what the driver reports back.
    #
    # THE FORWARD STEREO PAIR: two DECXIN AR0234 global-shutter modules,
    # identical units, named left and right by their USB port
    # (kutum/system/udev/99-mongla-cameras.rules, where the measurement that
    # says which is left lives). Measured on Kutum 2026-12-03, each on its own
    # USB bus: MJPG 1280x720 requested at 60 delivers 60.06 fps; at 120 both
    # deliver 119.99 together; 1920x1200 at 90 delivers 90.1 (measured-bars 116).
    #
    # 1280x720 is a centre CROP of the sensor, not a downscale: only the
    # 1920-wide modes see the lens's whole width (measured on Kutum by
    # matching each mode against 1920x1200). So this mode sees 50.2 deg in air,
    # 37.1 in water (vendor focal), against 70.2 / 51.1 at 1920x1080, at the
    # same pixels per degree. The trade, measured on Kutum with one thread:
    # 1280x720 decodes in 8.5 ms, 1920x1080 in 18.8 ms, so 1280x720 at 60 and
    # 1920x1080 at 30 cost the same CPU. Kept here because the detector's
    # 640-wide input then gets 2x, not 3x, fewer pixels per degree than the
    # camera, which is what a far target needs. The wide mode is an edit here
    # (width 1920, height 1080, fps 30), because a profile's size is not a
    # launch argument (camera_node says so if one is passed). At 60 rather
    # than 120 because the Hailo-8 serves every detector at about 99
    # inferences a second in all (measured-bars 3).
    #
    # `backlight_compensation` is NOT backlight on this bridge: it is the
    # trigger mode (0 free running, 1-4 software, hardware, command and
    # button trigger). The bridge stores it across power cycles, so a camera
    # left in a trigger mode by a bench tool delivers no frame at all and
    # looks dead. Free running is set at every open until the board drives the
    # trigger (upstream pr-w).
    #
    # No calibration is held for either unit yet. `pi_forward_1280x720.json`
    # is the Fantech's lens and records the Fantech's USB id, so the node
    # refuses it for a DECXIN and publishes size-only CameraInfo until the
    # pair is calibrated on the Calibrate tab.
    'pi_forward': {
        # The LEFT camera, and the one every single-camera forward graph opens.
        'source':      'v4l2',
        'device_path': '/dev/mongla_cam_forward',
        'width':       1280,
        'height':      720,
        'fps':         60,
        'fourcc':      'MJPG',
        'controls':    {'backlight_compensation': 0},
        'frame_id':    'forward_cam',
    },
    'pi_forward_right': {
        # The RIGHT camera of the pair. Nothing detects on it yet: it is for
        # capture (capture_three.launch.py) and, later, stereo.
        'source':      'v4l2',
        'device_path': '/dev/mongla_cam_forward_right',
        'width':       1280,
        'height':      720,
        'fps':         60,
        'fourcc':      'MJPG',
        'controls':    {'backlight_compensation': 0},
        'frame_id':    'forward_right_cam',
    },
    'pi_downward': {
        # The SONIX GLOBAL SHUTTER -- the optical-flow velocity sensor, which
        # is why it is the one that matters most here. Measured: MJPG 640x360
        # 210.17 Hz, 640x400 210.21, YUYV a flat 35.26. So MJPG is not a
        # preference, it is 6x, and the format has to be per-camera because
        # the forward unit is indifferent to it.
        #
        # A global shutter is the right sensor for flow for a reason no frame
        # rate captures: a rolling shutter skews the image while the hull
        # moves, which corrupts the displacement flow exists to measure.
        #
        # 640x400 also runs at 210 and gives 40 more rows of floor texture at
        # no cost. Kept at 360 because every calibration and bench number we
        # hold was taken there; switching is a measured upgrade, not a free
        # one (fx is unchanged at the same width, cy is not).
        'source':      'v4l2',
        'device_path': '/dev/mongla_cam_downward',
        'width':       640,
        'height':      360,
        'fps':         210,
        'fourcc':      'MJPG',
        # Set at every open, not inherited: this camera keeps the controls
        # the last process left (an exposure sweep's 30 ms was still set an
        # hour later). Measured on this unit, 2026-11-18, room light:
        # dynamic framerate OFF gives a black frame (mean 0.0) at 120 and 210
        # fps, because exposure is capped by the frame period; ON keeps 211
        # fps with no repeated payloads and statistically independent frames
        # (consecutive-difference variance / temporal variance 1.01), reads
        # 4 ms exposure, and lifts the mean to 87-129 by gain. Short exposure
        # and every frame a new one is what flow needs. The control's name
        # promises a lower rate; on this bridge it does not (measured-bars
        # "Global-shutter exposure at speed").
        'controls':    {'auto_exposure': 3, 'exposure_dynamic_framerate': 1},
        'frame_id':    'downward_cam',
    },

    # Advertised by cameras.yaml and MISSING here, so `camera:=auto` raised
    # 'unknown profile' from the only table that is loaded. Found by
    # test_camera_profiles, not by anyone using it.
    'auto': {
        'source':   'webcam',
        'device':   0,
        'width':    640,
        'height':   480,
        'fps':      30,
        'frame_id': 'auto_cam',
    },

    'forward': {
        'source':   'webcam',
        'device':   0,
        'width':    640,
        'height':   480,
        'fps':      30,
        'frame_id': 'forward_cam',
    },
    'downward': {
        'source':   'webcam',
        'device':   2,
        'width':    640,
        'height':   480,
        'fps':      30,
        'frame_id': 'downward_cam',
    },
}


def get_profile(name):
    """Return a copy of the named profile, or raise ValueError listing
    the known profiles."""
    if name not in CAMERA_PROFILES:
        known = ', '.join(sorted(CAMERA_PROFILES))
        raise ValueError(f"unknown camera profile {name!r}. known: {known}")
    # Deep: a caller editing a nested `controls` changed the next lookup (#384).
    return copy.deepcopy(CAMERA_PROFILES[name])
