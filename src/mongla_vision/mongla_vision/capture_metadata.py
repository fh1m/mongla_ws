"""Capture diagnostics with explicit limits, for bag review and admission tests.

This record identifies a consumed frame within one source open. It cannot
pair cameras by itself: a V4L2 sequence is local to that driver, and its SOE
flag is a driver statement, not a measurement of the exposure pin.
"""
import math


def _finite(value):
    return value if isinstance(value, (int, float)) and math.isfinite(value) else None


def capture_record(meta, info, *, role, frame_id, stamp_ros_ns):
    """A JSON-safe record; keep unknown evidence unknown across other sources."""
    return {
        'schema': 'mongla.capture.v1',
        'camera_role': role,
        'frame_id': frame_id,
        'stamp_ros_ns': stamp_ros_ns,
        'source_kind': info.get('source_kind', 'unknown'),
        'opened_device': info.get('device'),
        'source_epoch': meta.source_epoch or None,
        'driver_sequence': meta.driver_sequence,
        'consumer_frame_index': meta.frame_index,
        'driver_flags': meta.driver_flags,
        'timestamp_clock': meta.timestamp_clock,
        'timestamp_event': meta.timestamp_event,
        'source_stamp_s': _finite(meta.stamp_monotonic),
        'source_store_monotonic_s': _finite(meta.stamp_store) if meta.stamp_store else None,
        'negotiated_mode': {
            'width': info.get('width'), 'height': info.get('height'),
            'fps': _finite(info.get('fps')), 'fourcc': info.get('fourcc'),
        },
        'trigger_sequence': None,
        'physical_exposure_verified': False,
    }
