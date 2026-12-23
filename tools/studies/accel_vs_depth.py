#!/usr/bin/env python3
"""Is the hull's acceleration on the right axes? A bag's IMU against its barometer.

    python3 tools/studies/accel_vs_depth.py BAG.mcap [BAG.mcap ...]

`/arati/imu` turned to the world, less gravity, must equal the second derivative of depth.
At rest both are zero and any mix of axes passes, so this needs a run that goes up and down:
a few dives of 0.3 m. The answer is the slope over the moments where the depth accelerates
by more than 0.03 m/s2. Right is near +1; an upside-down axis is near -1 (measured-bars 141).

This judges the axis, not the scale: the board's depth is filtered, so the slope reads up to
1.7 on good data. Exit 1 when a bag with enough heave has a slope outside 0.7 to 2 or a
correlation under 0.4, or when no bag had enough.
"""
import sys

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from scipy.signal import savgol_filter

DT, WINDOW = 0.05, 41           # 2 s: the barometer is noisy to 1 cm
MIN_ACCEL, MIN_SAMPLES = 0.03, 200


def series(path):
    """(t, vertical specific force, down) and (t, altitude, armed) from one bag."""
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=path, storage_id='mcap'),
                rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()
             if t.name.count('/') == 2 and t.name.endswith(('/imu', '/state'))}
    # Bags from before the project was renamed carry the same messages under its old name.
    kinds = {n: get_message('arati_interfaces/msg/AratiState' if n.endswith('/state') else t)
             for n, t in types.items()}
    if not types:
        return np.zeros((0, 2)), np.zeros((0, 3))
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(types)))
    imu, state = [], []
    while reader.has_next():
        name, raw, stamp = reader.read_next()
        m, t = deserialize_message(raw, kinds[name]), stamp * 1e-9
        if name.endswith('/imu'):
            q, a = m.orientation, m.linear_acceleration
            imu.append((t, 2 * (q.x * q.z - q.w * q.y) * a.x + 2 * (q.y * q.z + q.w * q.x) * a.y
                        + (1 - 2 * (q.x ** 2 + q.y ** 2)) * a.z))
        elif np.isfinite(m.depth_m):
            state.append((t, m.depth_m, m.armed))
    return np.array(imu, float).reshape(-1, 2), np.array(state, float).reshape(-1, 3)


def slope(imu, state):
    """(slope, correlation, samples) of the IMU's vertical acceleration on the depth's."""
    if len(imu) < MIN_SAMPLES or len(state) < WINDOW:
        return np.nan, np.nan, 0
    t = np.arange(max(imu[0, 0], state[0, 0]), min(imu[-1, 0], state[-1, 0]), DT)
    if len(t) <= WINDOW:
        return np.nan, np.nan, 0
    down = -np.interp(t, state[:, 0], state[:, 1])          # depth_m is altitude: negative under
    truth = savgol_filter(down, WINDOW, 3, deriv=2, delta=DT)
    said = savgol_filter(np.interp(t, imu[:, 0], imu[:, 1]), WINDOW, 3)
    said = said - np.median(said)
    use = (np.interp(t, state[:, 0], state[:, 2]) > .5) & (np.abs(truth) > MIN_ACCEL)
    if use.sum() < MIN_SAMPLES:
        return np.nan, np.nan, int(use.sum())
    x, y = truth[use], said[use]
    return float(x @ y / (x @ x)), float(np.corrcoef(x, y)[0, 1]), int(use.sum())


def main() -> int:
    if len(sys.argv) < 2:
        print(__doc__)
        return 2
    judged, bad = 0, 0
    for path in sys.argv[1:]:
        k, r, n = slope(*series(path))
        if not np.isfinite(k):
            print(f'--    too little heave ({n} samples)  {path}')
            continue
        judged += 1
        ok = .7 <= k <= 2 and r >= .4
        bad += not ok
        print(f'{"ok   " if ok else "FAIL "} slope {k:+.2f}, correlation {r:+.2f}, {n} samples  {path}')
    return int(bad > 0 or not judged)


if __name__ == '__main__':
    sys.exit(main())
