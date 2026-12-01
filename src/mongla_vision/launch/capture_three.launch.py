"""Capture-only bench graph for forward left/right and downward cameras.

Supply three explicit device paths and modes from their actual mode inventory.
This starts no detector, stereo solver, flow estimator, manager, or SROT trigger.
It is a way to capture source evidence, not a declaration of mission readiness.
"""
from functools import partial

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from mongla_runtime import launch_defaults
from mongla_runtime.launch_respawn import respawning
from mongla_vision.capture_roles import capture_plan


def _setup(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    try:
        plan = capture_plan(
            {'forward': value('left_device'), 'forward_right': value('right_device'),
             'downward': value('down_device')},
            {'forward': value('front_mode'), 'forward_right': value('front_mode'),
             'downward': value('down_mode')},
            {'forward': value('left_calibration'),
             'forward_right': value('right_calibration'),
             'downward': value('down_calibration')})
    except ValueError as exc:
        raise RuntimeError(f'capture_three.launch.py: {exc}') from exc
    actions = [LogInfo(msg='Capture only: independent source clocks/sequences do not '
                       'prove stereo pairs or physical trigger/exposure timing.')]
    for params in plan:
        role = params['name']
        if not params['calibration']:
            actions.append(LogInfo(msg=f'{role}: no role calibration found; '
                                   'CameraInfo is size-only (K=0).'))
        camera = partial(Node, package='mongla_vision', executable='camera_node',
                         name=f'mongla_capture_{role}', output='screen',
                         parameters=[params])
        actions.extend(respawning(camera, f'the {role} capture camera'))
    return actions


def generate_launch_description():
    args = [
        DeclareLaunchArgument('left_device', default_value='',
                              description='Required forward-left /dev/ path; semantic role forward.'),
        DeclareLaunchArgument('right_device', default_value='',
                              description='Required distinct forward-right /dev/ path.'),
        DeclareLaunchArgument('down_device', default_value='',
                              description='Required distinct downward /dev/ path.'),
        DeclareLaunchArgument('front_mode', default_value='',
                              description='Required requested mode WIDTHxHEIGHT@FPS:MJPG or :YUYV for both forward cameras.'),
        DeclareLaunchArgument('down_mode', default_value='',
                              description='Required requested downward mode WIDTHxHEIGHT@FPS:MJPG or :YUYV.'),
        DeclareLaunchArgument('left_calibration', default_value='',
                              description='Air-lens calibration; empty looks up applies_to forward independently.'),
        DeclareLaunchArgument('right_calibration', default_value='',
                              description='Air-lens calibration; empty looks up applies_to forward_right independently.'),
        DeclareLaunchArgument('down_calibration', default_value='',
                              description='Air-lens calibration; empty looks up applies_to downward independently.'),
    ]
    args, settings = launch_defaults.for_launch_file(args, __file__)
    return LaunchDescription(args + settings + [OpaqueFunction(function=_setup)])
