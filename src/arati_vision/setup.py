from glob import glob
from setuptools import setup, find_packages

package_name = 'arati_vision'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name,              ['package.xml']),
        ('share/' + package_name + '/config',  glob('config/*.yaml') + glob('config/*.npz')),
        # The measured camera intrinsics were NOT installed, so even a launch
        # file that passed the share path would have found nothing there.
        ('share/' + package_name + '/config/calibration',
            glob('config/calibration/*.json')),
        ('share/' + package_name + '/launch',  glob('launch/*.launch.py')),
        ('share/' + package_name + '/models',  glob('models/*.yaml') + glob('models/*.pt') + glob('models/*.hef') + glob('models/hue*.onnx')),
    ],
    install_requires=['setuptools', 'numpy', 'supervision', 'filterpy', 'trackers'],
    zip_safe=True,
    maintainer='Muhammad Fahim Faisal',
    maintainer_email='fh1m.dev@gmail.com',
    description=(
        'Arati perception: Camera factory + YOLO11 detector (yolov11n) + rich on-image '
        'visualizations. ByteTrack + Kalman tracking in v2/v3.'
    ),
    license='MIT',
    entry_points={
        'console_scripts': [
            'camera_node         = arati_vision.camera_node:main',
            'detector_node       = arati_vision.detector_node:main',
            'detector_dual_node  = arati_vision.detector_dual_node:main',
            'tracker_node        = arati_vision.tracker_node:main',
            'lock_node           = arati_vision.lock_node:main',
            # The target's pose from the lock's evidence, and the one pose its
            # frames agree on: vision's output, in the camera frame. The
            # localiser consumes it through the heading anchor.
            'pnp_node            = arati_vision.pnp_node:main',
            'pose_fuse_node      = arati_vision.pose_fuse_node:main',
            # The forward pair's range for each box, which the manager puts beside the box's own.
            'stereo_node         = arati_vision.stereo_node:main',
            'vision_check        = arati_vision.utils.check_pipeline:main',
            'water_check         = arati_vision.utils.water_check:main',
            'vision_thrust_check = arati_vision.utils.check_thrust:main',
            'tracker_check       = arati_vision.utils.check_tracker:main',
            'vision_display      = arati_vision.utils.display_node:main',
            'switch_camera       = arati_vision.utils.switch_camera:main',
            # Calibration is a MISSION capability: on competition ground a
            # knocked lens or a swapped camera has to be recalibrated, and if
            # it cannot be, the uplink aims with the wrong focal length and
            # the DVL's velocity scale is wrong by the same factor.
            'calibrate           = arati_vision.calibration.calibrate_node:main',
            'calibrate_solve     = arati_vision.calibration.solver:main',
            'flow_node = arati_vision.flow.flow_node:main',
        ],
    },
)
