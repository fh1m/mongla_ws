"""Batighor, the operator center: the bridge, the web app, the overlay and the helm.

    ros2 launch mongla_manager bringup.launch.py vision:=true batighor:=true   # the vehicle
    ros2 launch mongla_batighor batighor.launch.py                             # beside any stack

bringup includes this file. Alone, it runs beside a vision launch with no board
and no manager, which is how a bench watches cameras or a recorded video:

    ros2 launch mongla_vision vision_dual.launch.py fwd_video:=/path/gate.mp4 dwn_video:=/path/bin.mp4
    ros2 launch mongla_batighor batighor.launch.py

Open http://<host>:<port>/ in any browser. Every process restarts after it dies,
as bringup's do (`launch_respawn`).

A recorded session, a mission's bag, plays into every view on its own clock:

    ros2 launch mongla_batighor batighor.launch.py bag_clock:=true
    ros2 bag play ~/mongla/runs/<session>/bag --clock 50 --loop

Without `bag_clock`, the bridge stamps each message with the wall clock while its
header carries the recording's time, so every plot that follows the last minute
by header stamp stays empty (pool session of 2026-12-15, replayed 2026-12-16).
No manager runs, so the helm's commands reach nothing. Not named `replay`:
bringup has a `replay` of its own (vision from recorded images), and an included
launch file sees its parent's arguments.
"""
from functools import partial

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from mongla_runtime import launch_defaults
from mongla_runtime.launch_respawn import respawning

# What a browser may do through foxglove_bridge. The bridge cannot tell one
# browser from another, and its defaults let every one of them call any
# service, set any node's parameters and publish on any topic -- which with
# include_hidden reaches /mongla/move/_action/send_goal and
# shield_max_depth_m, past the helm. So a browser calls the helm and nothing
# else: it drives, tunes the detectors (not during a mission, owner
# 2026-11-12) and switches the camera there, by the helm's rules
# (mongla_batighor/seat.py), and it publishes nothing.
# test_the_bridge_only_lets_a_browser_drive_through_the_helm.
BRIDGE_LIMITS = {
    # Every driving request carries an operator and passes the Helm seat
    # check. Anonymous topic publication cannot identify the sending browser.
    'capabilities': ['services', 'connectionGraph', 'assets'],
    'service_whitelist': ['^/mongla/batighor/helm$'],
    'param_whitelist': ['^$'],
    'client_topic_whitelist': ['^$'],
}


def generate_launch_description():
    args = [
        DeclareLaunchArgument('batighor_port', default_value='8000',
                              description='Batighor web port'),
        DeclareLaunchArgument('foxglove_port', default_value='8765',
                              description='foxglove_bridge WebSocket port'),
        DeclareLaunchArgument('course', default_value='',
                              description='the course the map draws (file stem in '
                                          '~/mongla/deck/courses), until a mission names '
                                          'its own; bringup passes its own'),
        DeclareLaunchArgument('bag_clock', default_value='false',
                              description='run on the /clock of a bag played with --clock, '
                                          'so a recording draws as it was recorded'),
    ]
    # `launch: batighor:` in ~/.mongla/bringup.yaml re-defaults these, and its
    # `nodes:` reach the nodes below -- only when this file is the one typed.
    args, settings = launch_defaults.for_launch_file(args, __file__)
    # The bridge exposes every topic over a WebSocket that Lichtblick, in the
    # browser or on the desktop, renders. use_compression stays on: turned off,
    # a frame's latency to the dev box did not move beyond the A/A noise
    # (measured-bars 103), and it is the tether's bandwidth that it saves.
    bridge = partial(
        Node, package='foxglove_bridge', executable='foxglove_bridge',
        name='foxglove_bridge', output='screen',
        ros_arguments=['--log-level', 'warn', '--log-level', 'foxglove_bridge:=info'],
        parameters=[{
            'port':            LaunchConfiguration('foxglove_port'),
            'address':         '0.0.0.0',
            'use_compression': True,
            # /mongla/move/_action/feedback + /status live under the _action
            # namespace, which ROS 2 hides. Without this the err_x_px/err_y_px
            # convergence plot is silently empty (the default is false).
            'include_hidden':  True,
            'use_sim_time':    LaunchConfiguration('bag_clock'),
            **BRIDGE_LIMITS,
        }])
    on_the_recording = {'use_sim_time': LaunchConfiguration('bag_clock')}
    serve = partial(
        Node, package='mongla_batighor', executable='serve', name='batighor',
        output='screen',
        arguments=['--port', LaunchConfiguration('batighor_port'),
                   '--bridge-port', LaunchConfiguration('foxglove_port')])
    # The detector's boxes as annotations the browser draws over the camera's
    # own JPEG (overlay.py). Publishes only while watched.
    overlay = partial(Node, package='mongla_batighor', executable='overlay',
                      name='batighor_overlay', output='screen',
                      parameters=[on_the_recording])
    # The browsers' helm: the pilot token, tuning, the camera and the command
    # log (helm.py). The terminal does not need it.
    helm = partial(Node, package='mongla_batighor', executable='helm',
                   name='batighor_helm', output='screen', parameters=[on_the_recording])
    # Photons to thrust: each stage's rate and age where it is seen (chain.py),
    # for the Chain view.
    chain = partial(Node, package='mongla_batighor', executable='chain',
                    name='mongla_chain', output='screen', parameters=[on_the_recording])
    # The pool on the map: the course file, read again when it changes
    # (course.py), for the Map instrument.
    course = partial(Node, package='mongla_batighor', executable='course',
                     name='batighor_course', output='screen',
                     parameters=[{'course': LaunchConfiguration('course')}, on_the_recording])
    return LaunchDescription(args + settings + [
        *respawning(bridge, 'the Foxglove bridge'),
        *respawning(serve, 'the Batighor web app'),
        *respawning(overlay, 'the Batighor overlay'),
        *respawning(helm, 'the Batighor helm'),
        *respawning(chain, 'the Batighor chain meter'),
        *respawning(course, 'the Batighor course map'),
    ])
