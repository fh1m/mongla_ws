#!/usr/bin/env python3
"""Measure image-header event age at image/detection receipt, with raw evidence.

This subscriber does NOT measure controller consumption, an output transition,
or physical exposure. A camera header may describe a V4L2 buffer event rather
than exposure. Its mapping into the receiving ROS clock must be qualified
separately: cross-host clock offset does not cancel in a subtraction.

Run beside the complete mission workload. Put camera modes, active detectors,
flow, visualization, logging, power and thermal evidence IDs in --notes. JSON
preserves every measured receipt, invalid/future stamps, reset envelopes and
actual duration. No requested stream silently disappears from the report.

    python3 tools/bench/vision_latency_bench.py --cameras forward,downward \
        --seconds 60 --json /tmp/receipt-age.json --label full-workload

The optional age budget checks these observed receipt samples only. Connect
consumed frame IDs and board output events before claiming capture-to-decision
or photon-to-thrust age. A budget pass is not a mission release gate.
"""
import argparse
from datetime import datetime, timezone
import hashlib
import json
import math
import os
from pathlib import Path
import platform
import statistics
import subprocess
import sys
import time


def _distribution(values):
    """Nearest-rank percentiles; JSON null for an unobserved distribution."""
    if not values:
        return None
    ordered = sorted(values)
    return {'count': len(ordered), 'median': statistics.median(ordered),
            'p95': ordered[math.ceil(.95 * len(ordered)) - 1],
            'p99': ordered[math.ceil(.99 * len(ordered)) - 1], 'max': ordered[-1]}


class _Session:
    def __init__(self, cameras, streams, seconds, warmup, started_ns, max_age_ms):
        self.cameras, self.streams = cameras, streams
        self.start_ns = started_ns + round(warmup * 1e9)
        self.deadline_ns = self.start_ns + round(seconds * 1e9)
        self.max_age_ms = max_age_ms
        self.samples = {cam: {kind: [] for kind in streams} for cam in cameras}

    def observe(self, cam, kind, msg, receipt_ros_ns, receipt_mono_ns):
        if not self.start_ns <= receipt_mono_ns < self.deadline_ns:
            return
        stamp = msg.header.stamp
        observed = bool(msg.observed) if kind == 'det' else True
        valid_stamp = stamp.sec >= 0 and 0 <= stamp.nanosec < 1_000_000_000
        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        age_ms = None
        if not observed:
            status = 'reset_envelope'
        elif not valid_stamp or stamp_ns <= 0 or receipt_ros_ns <= 0:
            status = 'invalid_clock'
        elif stamp_ns > receipt_ros_ns:
            status = 'future_stamp'
        else:
            status = 'valid_age'
            age_ms = (receipt_ros_ns - stamp_ns) / 1e6
        self.samples[cam][kind].append({
            'header_stamp_ns': stamp_ns, 'header_frame_id': msg.header.frame_id,
            'receipt_ros_ns': receipt_ros_ns, 'receipt_monotonic_ns': receipt_mono_ns,
            'observed': observed, 'status': status, 'age_ms': age_ms,
            'producer_id': getattr(msg, 'producer_id', None),
            'generation': getattr(msg, 'generation', None),
            'model_identity': getattr(msg, 'model_identity', None)})

    def report(self, stopped_ns, completion):
        duration = max(0, min(stopped_ns, self.deadline_ns) - self.start_ns) / 1e9
        streams = {}
        all_have_observations, clocks_valid, within_budget = True, True, True
        for cam, kinds in self.samples.items():
            streams[cam] = {}
            for kind, samples in kinds.items():
                counts = {key: sum(s['status'] == key for s in samples) for key in
                          ('valid_age', 'invalid_clock', 'future_stamp', 'reset_envelope')}
                valid = [s for s in samples if s['status'] == 'valid_age']
                observed = [s for s in samples if s['observed']]
                ages = [s['age_ms'] for s in valid]
                # Include clock-invalid observations in arrival cadence; it is
                # independent of their timestamp's validity.
                gaps = [(b['receipt_monotonic_ns'] - a['receipt_monotonic_ns']) / 1e6
                        for a, b in zip(observed, observed[1:])]
                over = (sum(age > self.max_age_ms for age in ages)
                        if self.max_age_ms is not None else None)
                all_have_observations &= bool(valid)
                clocks_valid &= not (counts['invalid_clock'] or counts['future_stamp'])
                within_budget &= over in (None, 0)
                streams[cam][kind] = {
                    'counts': counts,
                    'observed_receipt_hz': len(observed) / duration if duration else None,
                    'valid_age_ms': _distribution(ages),
                    'observed_arrival_gap_ms': _distribution(gaps),
                    'start_to_first_observed_ms': ((observed[0]['receipt_monotonic_ns'] - self.start_ns) / 1e6
                                                   if observed else None),
                    'last_observed_to_stop_ms': ((min(stopped_ns, self.deadline_ns) -
                                                 observed[-1]['receipt_monotonic_ns']) / 1e6
                                                if observed else None),
                    'over_age_budget': over, 'samples': samples}
        complete = completion == 'completed' and stopped_ns >= self.deadline_ns
        coverage = ('complete' if complete and all_have_observations and clocks_valid
                    else 'incomplete_or_invalid')
        budget = 'not_requested'
        if self.max_age_ms is not None:
            budget = ('passed_observed_receipt_samples'
                      if coverage == 'complete' and within_budget else 'failed_or_incomplete')
        return {
            'schema': 'mongla.receipt_age.v1',
            'endpoint': 'header_event_to_subscriber_receipt',
            'physical_exposure_verified': False, 'controller_consumption_measured': False,
            'board_output_measured': False, 'clock_mapping_verified': False,
            'clock_note': 'Header and receiving ROS clock need a separately qualified mapping.',
            'completion': completion, 'measurement_seconds': duration,
            'coverage': coverage, 'max_age_budget_ms': self.max_age_ms,
            'budget_status': budget, 'streams': streams}


def _make_node(session):
    # Offline scoring and --help do not need a ROS installation.
    from rclpy.node import Node
    from sensor_msgs.msg import Image
    from mongla_interfaces.msg import DetectionFrame
    from mongla_vision import qos

    class Bench(Node):
        def __init__(self):
            super().__init__('mongla_vision_latency_bench')
            for cam in session.cameras:
                for kind in session.streams:
                    msg_type, suffix, policy = ((Image, 'image_raw', qos.IMAGE)
                                                if kind == 'image' else
                                                (DetectionFrame, 'detections', qos.DETECTIONS))
                    self.create_subscription(msg_type, f'/mongla/vision/{cam}/{suffix}',
                                             self.callback(cam, kind), policy)

        def callback(self, cam, kind):
            def receive(msg):
                receipt_mono_ns = time.monotonic_ns()
                session.observe(cam, kind, msg, self.get_clock().now().nanoseconds,
                                receipt_mono_ns)
            return receive

    return Bench()


def _print_report(report):
    print(f"\n  {report['endpoint']}; {report['measurement_seconds']:.3f}s measured")
    print(f"  coverage={report['coverage']} budget={report['budget_status']}")
    for cam, kinds in report['streams'].items():
        for kind, data in kinds.items():
            dist = data['valid_age_ms']
            if dist:
                detail = (f"median={dist['median']:.2f} p95={dist['p95']:.2f} "
                          f"p99={dist['p99']:.2f} max={dist['max']:.2f} ms")
            else:
                detail = 'NO VALID OBSERVED AGES'
            print(f"  {cam}/{kind}: {data['counts']} {detail}")
    print('  Physical exposure, controller consumption and board output are unmeasured.')


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--cameras', default='forward', help='comma-separated camera namespaces')
    ap.add_argument('--streams', default='image,det', help='image, det, or image,det')
    ap.add_argument('--seconds', type=float, default=60.0)
    ap.add_argument('--warmup', type=float, default=5.0)
    ap.add_argument('--max-age-ms', type=float, default=None,
                    help='optional receipt-age budget; no mission deadline is assumed')
    ap.add_argument('--label', default='')
    ap.add_argument('--notes', default='', help='workload, capture modes and external evidence IDs')
    ap.add_argument('--json', type=Path, help='write complete report including every receipt')
    args = ap.parse_args(argv)
    if not math.isfinite(args.seconds) or args.seconds <= 0:
        ap.error('--seconds must be finite and positive')
    if not math.isfinite(args.warmup) or args.warmup < 0:
        ap.error('--warmup must be finite and nonnegative')
    if args.max_age_ms is not None and (not math.isfinite(args.max_age_ms) or args.max_age_ms <= 0):
        ap.error('--max-age-ms must be finite and positive')
    cameras = list(dict.fromkeys(c.strip() for c in args.cameras.split(',') if c.strip()))
    streams = list(dict.fromkeys(s.strip() for s in args.streams.split(',') if s.strip()))
    if not cameras or not streams or any(s not in ('image', 'det') for s in streams):
        ap.error('supply at least one camera and streams from image,det')

    import rclpy
    rclpy.init()
    node = None
    metadata = {'started_utc': datetime.now(timezone.utc).isoformat(),
                'label': args.label, 'notes': args.notes,
                'hostname': platform.node(), 'python': platform.python_version(),
                'ros_distro': os.environ.get('ROS_DISTRO'),
                'rmw_implementation': os.environ.get('RMW_IMPLEMENTATION'),
                'requested_seconds': args.seconds, 'warmup_seconds': args.warmup}
    metadata['tool_sha256'] = hashlib.sha256(Path(__file__).read_bytes()).hexdigest()
    try:
        commit = subprocess.run(['git', '-C', str(Path(__file__).resolve().parents[2]),
                                 'rev-parse', 'HEAD'], capture_output=True, text=True, timeout=2)
        metadata['source_commit'] = commit.stdout.strip() if commit.returncode == 0 else None
        status = subprocess.run(['git', '-C', str(Path(__file__).resolve().parents[2]),
                                 'status', '--porcelain'], capture_output=True, text=True, timeout=2)
        metadata['source_worktree_dirty'] = bool(status.stdout) if status.returncode == 0 else None
    except (OSError, subprocess.TimeoutExpired):
        metadata['source_commit'] = None
        metadata['source_worktree_dirty'] = None
    session = _Session(cameras, streams, args.seconds, args.warmup,
                       time.monotonic_ns(), args.max_age_ms)
    completion = 'exception'
    try:
        node = _make_node(session)
        print(f'Warming up {args.warmup:g}s; measuring {args.seconds:g}s on {cameras}/{streams}')
        while rclpy.ok() and time.monotonic_ns() < session.deadline_ns:
            rclpy.spin_once(node, timeout_sec=0.1)
        completion = 'completed' if rclpy.ok() else 'ros_shutdown'
    except KeyboardInterrupt:
        completion = 'interrupted'
    finally:
        report = session.report(time.monotonic_ns(), completion)
        report['run'] = metadata
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        _print_report(report)
        if args.json:
            args.json.write_text(json.dumps(report, indent=2, allow_nan=False) + '\n')
    return int(report['coverage'] != 'complete' or report['budget_status'] == 'failed_or_incomplete')


if __name__ == '__main__':
    sys.exit(main())
