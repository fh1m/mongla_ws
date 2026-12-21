#!/usr/bin/env python3
"""Gaps, reversals and angular acceleration of /mongla/imu_rates in recorded bags.

What the flow's gyro-coverage bounds (flow_math MAX_RATE_GAP_S,
MAX_RATE_REVERSAL_S) must tolerate, measured rather than assumed. Run it on
bags recorded under full load on Kutum before trusting the bounds there:

    python3 tools/studies/gyro_rate_gaps.py RUN/bag/bag_0.mcap [...]

Prints the gap percentiles, how many gaps each candidate bound would refuse,
the backwards-step population, and the interpolation error each bound costs at
the measured angular acceleration (alpha * gap^3 / 12, in pixels at 741 px).
"""
import sys

import numpy as np

FOCAL_PX = 741.0


def read(bag):
    import rosbag2_py
    from geometry_msgs.msg import Vector3Stamped
    from rclpy.serialization import deserialize_message
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='mcap'),
           rosbag2_py.ConverterOptions('cdr', 'cdr'))
    if '/mongla/imu_rates' not in {t.name for t in r.get_all_topics_and_types()}:
        return None, None
    r.set_filter(rosbag2_py.StorageFilter(topics=['/mongla/imu_rates']))
    st, w = [], []
    while r.has_next():
        _, d, _ = r.read_next()
        m = deserialize_message(d, Vector3Stamped)
        st.append(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9)
        w.append((m.vector.x, m.vector.y, m.vector.z))
    return np.array(st), np.array(w)


def main(bags):
    gaps, backs, accs = [], [], []
    for bag in bags:
        st, w = read(bag)
        if st is None or len(st) < 10:
            print(f'{bag}: no /mongla/imu_rates')
            continue
        g = np.diff(st)
        backs.append(-g[g < 0])
        gaps.append(g[g > 0])
        one = (g > 0.015) & (g < 0.025)
        accs.append((np.abs(np.diff(w, axis=0))[one] / g[one, None]).max(axis=1))
        print(f'{bag}: {len(st)} samples, {len(st) / (st[-1] - st[0]):.1f} Hz')
    if not gaps:
        return 1
    g, b, a = np.concatenate(gaps), np.concatenate(backs), np.concatenate(accs)
    ms = lambda x: f'{1e3 * x:.1f}'  # noqa: E731
    print(f'gaps: {len(g)}; p50 {ms(np.median(g))} p99 {ms(np.percentile(g, 99))} '
          f'p99.9 {ms(np.percentile(g, 99.9))} p99.99 {ms(np.percentile(g, 99.99))} ms')
    print(f'backwards steps: {len(b)}; over 1 ms: '
          + ' '.join(ms(x) for x in sorted(b[b >= 1e-3])))
    a99, a999 = np.percentile(a, 99), np.percentile(a, 99.9)
    print(f'angular acceleration p99 {a99:.1f}, p99.9 {a999:.1f} rad/s^2')
    for bound in (0.06, 0.08, 0.10, 0.12):
        err = FOCAL_PX * a999 * bound ** 3 / 12
        print(f'bound {ms(bound)} ms: refuses {int((g > bound).sum())} gaps; '
              f'interpolation error at p99.9 {err:.2f} px')
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
