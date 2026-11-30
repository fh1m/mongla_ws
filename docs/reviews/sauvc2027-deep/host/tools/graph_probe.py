#!/usr/bin/env python3
"""Inspect the real control/localization ROS graph against an explicit simulated MAVLink peer.

Run inside a real ROS overlay, never on the vehicle. This harness opens only a
loopback UDP board peer, passes vision:=false, and never sends an arm command.
It records live endpoint/QoS discovery and header-event-to-subscriber receipt,
not camera exposure, controller consumption, physical motion or hardware timing.
"""
from __future__ import annotations
import argparse
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import time


def probe(output: Path, duration: float) -> int:
    import rclpy
    from rclpy.action import get_action_server_names_and_types_by_node
    from mongla_interfaces.msg import MonglaState
    from nav_msgs.msg import Odometry
    rclpy.init()
    node = rclpy.create_node('deep_audit_graph_probe')
    receipts = []
    started = time.monotonic_ns()
    def received(topic, msg):
        wall, mono = time.time_ns(), time.monotonic_ns()
        stamp = int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)
        age = wall - stamp
        receipts.append({'topic':topic, 'header_ns':stamp, 'receipt_wall_ns':wall,
                         'receipt_monotonic_ns':mono, 'header_event_age_ns':age,
                         'valid_clock':stamp > 0 and age >= 0,
                         'frame_id':msg.header.frame_id})
    node.create_subscription(MonglaState, '/mongla/state',
                             lambda m:received('/mongla/state',m), 10)
    node.create_subscription(Odometry, '/mongla/odom',
                             lambda m:received('/mongla/odom',m), 10)
    want = {'mongla_manager','mongla_localization'}
    ready = None
    while time.monotonic_ns() - started < 30_000_000_000:
        rclpy.spin_once(node, timeout_sec=0.05)
        names = {n for n,_ in node.get_node_names_and_namespaces()}
        if want <= names and node.count_publishers('/mongla/state'):
            ready = ready or time.monotonic_ns()
            if time.monotonic_ns() - ready >= int(duration*1e9):
                break
    def endpoints(topic, kind):
        getter = (node.get_publishers_info_by_topic if kind == 'publishers'
                  else node.get_subscriptions_info_by_topic)
        out=[]
        for ep in getter(topic):
            q=ep.qos_profile
            out.append({'node':ep.node_name,'namespace':ep.node_namespace,
                        'type':ep.topic_type, 'history':q.history.name,
                        'depth':q.depth,'reliability':q.reliability.name,
                        'durability':q.durability.name,
                        'lifespan_ns':q.lifespan.nanoseconds,
                        'deadline_ns':q.deadline.nanoseconds})
        return out
    topology=[]
    for name,ns in sorted(node.get_node_names_and_namespaces()):
        if name == 'deep_audit_graph_probe':continue
        topology.append({'name':name,'namespace':ns,
          'publishers':node.get_publisher_names_and_types_by_node(name,ns),
          'subscriptions':node.get_subscriber_names_and_types_by_node(name,ns),
          'services':node.get_service_names_and_types_by_node(name,ns),
          'clients':node.get_client_names_and_types_by_node(name,ns),
          'action_servers':get_action_server_names_and_types_by_node(node,name,ns)})
    topics={}
    for topic,types in node.get_topic_names_and_types():
        if topic.startswith('/mongla/'):
            topics[topic]={'types':types,'publishers':endpoints(topic,'publishers'),
                           'subscriptions':endpoints(topic,'subscriptions')}
    data={'scope':'Real ROS2 graph; simulated loopback MAVLink subset peer; vision disabled; no arm or hardware',
          'measurement_endpoint':'message header event to this subscriber receipt; no physical exposure/actuation claim',
          'actual_duration_s':(time.monotonic_ns()-started)*1e-9,
          'ready_after_s':None if ready is None else (ready-started)*1e-9,
          'nodes':topology,'topics':topics,'raw_receipts':receipts}
    output.write_text(json.dumps(data,indent=2)+'\n')
    present={n['name'] for n in topology}
    have={r['topic'] for r in receipts}
    node.destroy_node()
    rclpy.shutdown()
    return 0 if want <= present and have == {'/mongla/state','/mongla/odom'} else 1


def launch(workspace: Path, out: Path, duration: float, bench_motion: bool) -> int:
    out.mkdir(parents=True,exist_ok=True)
    sys.path.insert(0,str(workspace/'src/mongla_manager/test'))
    from fake_srot_board import FakeSrotBoard
    with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as sock:
        sock.bind(('127.0.0.1',0)); port=sock.getsockname()[1]
    board=FakeSrotBoard(port, bench_motion=bench_motion).start()
    deck=out/'empty_bringup.yaml';deck.write_text('{}\n')
    env=dict(os.environ,ROS_LOCALHOST_ONLY='1',ROS_DOMAIN_ID='89',
             MONGLA_BRINGUP=str(deck),ROS_LOG_DIR=str(out/'ros_logs'))
    cmd=['ros2','launch','mongla_manager','bringup.launch.py',
         f'mav_device:=udpin:127.0.0.1:{port}','vision:=false']
    with (out/'launch.log').open('w') as log, (out/'probe.log').open('w') as probe_log:
        process=subprocess.Popen(cmd,cwd=workspace,env=env,stdout=log,
                                 stderr=subprocess.STDOUT,start_new_session=True)
        try:
            result=subprocess.run([sys.executable,str(Path(__file__).resolve()),
                '--probe','--output',str(out/'live_graph.json'),'--duration',str(duration)],
                cwd=workspace,env=env,stdout=probe_log,stderr=subprocess.STDOUT,timeout=45)
        finally:
            os.killpg(process.pid,signal.SIGINT)
            try:process.wait(timeout=20)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid,signal.SIGKILL);process.wait()
            board.close()
    def git(*args):
        return subprocess.check_output(['git','-C',str(workspace),*args],text=True).strip()
    provenance={'launch_command':cmd,'workspace':str(workspace),'head':git('rev-parse','HEAD'),
                'index_tree':git('write-tree'),'tracked_dirty':bool(git('status','--porcelain')),
                'ros_distro':os.environ.get('ROS_DISTRO'),'domain':env['ROS_DOMAIN_ID'],
                'simulated_bench_motion':bench_motion,
                'python':sys.version,'probe_exit':result.returncode,'launch_exit':process.returncode,
                'simulated_peer':'src/mongla_manager/test/fake_srot_board.py; declared behavior15 subset, not firmware emulation or hardware qualification'}
    (out/'provenance.json').write_text(json.dumps(provenance,indent=2)+'\n')
    return result.returncode


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--workspace',type=Path)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--duration',type=float,default=5.0)
    parser.add_argument('--probe',action='store_true')
    parser.add_argument('--bench-motion',action='store_true',
                        help='Enable the existing peer simulated IMU and tremor; still no hardware')
    args=parser.parse_args()
    if args.probe:raise SystemExit(probe(args.output,args.duration))
    if not args.workspace:parser.error('--workspace is required outside probe mode')
    raise SystemExit(launch(args.workspace.resolve(),args.output.resolve(),args.duration,args.bench_motion))
