#!/usr/bin/env python3
"""A recorded run as pictures, each with a row of everything the hull saw, felt and was doing at that instant.

    training/from_run.py ~/arati/runs/20270301/blackbox/sauvc_full-101500 --out ~/arati_data/datasets/runs/today
    training/label.py ~/arati_data/datasets/runs/today/images/forward --model best.pt --out ...        # then labelled as any film
    training/from_run.py --self-test

Any bag of Arati's will do: the session's, a mission's blackbox, the Recording tab's `training`, the lightest. In --out:

    images/<camera>/<time>.jpg   the picture as it was recorded, not written again; <time> is when it was TAKEN, in milliseconds of the run
    rows.jsonl                   one line a picture: turn rates, acceleration, lean, heading, depth, motors, what was asked of them, speed over the
                                 floor, what the detector found, and how far from this picture it looked (`found_off_ms`, 0: in this very one), what the map
                                 of the run held, the verb and the mission's line
    run.json                     what the bag had, how many pictures, and how far the picture's clock is off the gyro's

A number between two messages is drawn between them; a word, and a list of things, is the last one said. What was not there, or is older than it may be, is
null and never 0. The clock is measured, not believed: how the picture slides in a turn is laid over the gyro, and the lag at which
the two agree best is `picture_after_gyro_ms`; null when they do not agree, as for a camera that looks down.
"""
import argparse
import bisect
import json
import math
import pathlib
import sys

NS = 1e9
FAR_S = {'quick': 0.15, 'slow': 1.0, 'said': 1.0, 'word': 3600.0}         # how far from a picture a message may lie and still be told of it


def _imu(m):
    q, a = m.orientation, m.linear_acceleration
    sp = max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x)))
    return dict(roll_deg=math.degrees(math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))), pitch_deg=math.degrees(math.asin(sp)),
                accel=[a.x, a.y, a.z])


def _speed(m):
    v = m.twist.twist.linear
    return dict(ahead_mps=v.x, right_mps=v.y, sd_mps=math.sqrt(max(m.twist.covariance[0], 0.0)))


def _word(m):
    try:
        return json.loads(m.data)
    except ValueError:
        return m.data


def _boxes(m):
    return [dict(name=r.hypothesis.class_id, score=round(r.hypothesis.score, 3), cx=round(d.bbox.center.position.x, 1), cy=round(d.bbox.center.position.y, 1),
                 w=round(d.bbox.size_x, 1), h=round(d.bbox.size_y, 1)) for d in m.detections for r in d.results[:1]]


def _vector(m):
    return [m.vector.x, m.vector.y, m.vector.z]


# column -> (topic, what is taken of it, how near it must be)
COLUMNS = {
    'gyro_rad_s': ('/arati/imu_rates', _vector, 'quick'),
    'lean': ('/arati/imu', _imu, 'quick'),
    'state': ('/arati/state', lambda m: dict(armed=m.armed, mode=m.mode, yaw_deg=m.yaw_deg, depth_m=m.depth_m, battery_v=m.battery_voltage), 'slow'),
    'held_heading_deg': ('/arati/held_heading', lambda m: m.data, 'slow'),
    'rpm': ('/arati/esc_rpm', lambda m: [math.nan if v == SILENT else v for v in m.data], 'slow'),
    'esc_temp_c': ('/arati/esc_temp', lambda m: list(m.data), 'word'),
    'demand': ('/arati/demand', _vector, 'slow'),
    'asked': ('/arati/command_frame', _vector, 'slow'),
    'board_speed': ('/arati/board_velocity', _speed, 'slow'),
    'floor_speed': ('/arati/vision/downward/control_velocity', _speed, 'quick'),
    'floor_m': ('/arati/vision/downward/floor_height', lambda m: m.range, 'slow'),
    'around': ('/arati/around', _word, 'said'),
    'doing': ('/arati/doing', _word, 'word'),
    'task': ('/arati/mission/task', _word, 'word'),
    'line': ('/arati/mission/line', _word, 'word'),
}
SILENT = -2147483648     # /arati/esc_rpm: a motor whose speed nobody measured
LOOKED_S = 0.07          # two pictures of a 30 Hz camera; a hull that turns 30 degrees a second moves 40 px in it
AGREES = 0.5             # the self-test's clock agrees at 0.95 and more, a recorded forward camera's at 0.8, one that looks down at 0.02
CAMERAS = ('forward', 'downward', 'left', 'right')


def blend(a, b, f):
    """Between two values of one shape: numbers are drawn between, anything else is the earlier one."""
    if isinstance(a, bool) or isinstance(b, bool):
        return a
    if isinstance(a, (int, float)) and isinstance(b, (int, float)):
        return a + f * (b - a)
    if isinstance(a, dict) and isinstance(b, dict):
        return {k: turned(a[k], b[k], f) if k.endswith('_deg') else blend(a[k], b[k], f) if k in b else a[k] for k in a}
    if isinstance(a, list) and isinstance(b, list) and len(a) == len(b):
        return [blend(x, y, f) for x, y in zip(a, b)]
    return a


def turned(a, b, f):
    return a + f * math.remainder(b - a, 360.0)          # the short way round: 359 to 1 passes 0


def at(times, values, t, kind):
    """The value at `t`, or None when nothing was said near enough."""
    k = bisect.bisect_right(times, t)
    far, last = FAR_S[kind], kind in ('word', 'said')
    if last or k in (0, len(times)):
        k = max(0, k - 1) if last or k else 0
        ok = times and (0 <= t - times[k] <= far if last else abs(t - times[k]) <= far)
        return values[k] if ok else None
    a, b = times[k - 1], times[k]
    if b - a > 2 * far or min(t - a, b - t) > far:
        return None
    return blend(values[k - 1], values[k], (t - a) / (b - a) if b > a else 0.0)


def clean(v):
    """NaN and infinity are not JSON, and mean that nobody knew."""
    if isinstance(v, float):
        return round(v, 5) if math.isfinite(v) else None
    if isinstance(v, dict):
        return {k: clean(x) for k, x in v.items()}
    return [clean(x) for x in v] if isinstance(v, (list, tuple)) else v


def slide(was, now):
    """How far a picture slid sideways since the last, as a share of its width; None when it cannot be told."""
    import cv2
    import numpy as np
    (dx, _), sure = cv2.phaseCorrelate(np.float32(was), np.float32(now), cv2.createHanningWindow(was.shape[::-1], cv2.CV_32F))
    return dx / was.shape[1] if sure > 0.05 else None


def lag_ms(slid, gyro_t, gyro_z):
    """By how much the picture's clock is behind the gyro's, from the turns; None when the hull hardly turned. `slid`: (t0, t1, share)."""
    import numpy as np
    if len(slid) < 40 or len(gyro_t) < 100:
        return None
    t0, t1, s = (np.array(c, float) for c in zip(*slid))
    angle = np.concatenate([[0.0], np.cumsum(np.diff(gyro_t) * 0.5 * (np.array(gyro_z)[1:] + np.array(gyro_z)[:-1]))])
    if np.std(np.interp(t1, gyro_t, angle) - np.interp(t0, gyro_t, angle)) < 0.002:
        return None
    tries = np.arange(-0.30, 0.301, 0.005)
    fit = [abs(np.corrcoef(s, np.interp(t1 - d, gyro_t, angle) - np.interp(t0 - d, gyro_t, angle))[0, 1]) for d in tries]
    best = int(np.argmax(fit))
    return dict(picture_after_gyro_ms=round(1000 * float(tries[best])) if fit[best] >= AGREES else None, agree=round(float(fit[best]), 3), turns=len(slid))


def read(bag):
    """(topic, message, seconds received) in order, of the topics this file knows."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    bag = pathlib.Path(bag).expanduser()
    if not (bag / 'metadata.yaml').exists() and bag.is_dir():
        bag = next(iter(sorted(p.parent for p in bag.rglob('metadata.yaml'))), bag)
    r = rosbag2_py.SequentialReader()
    kind = 'sqlite3' if list(bag.glob('*.db3')) or bag.suffix == '.db3' else 'mcap'
    r.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id=kind), rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    wanted = {t for t, _, _ in COLUMNS.values()} | {f'/arati/vision/{c}/{k}' for c in CAMERAS for k in ('stream/compressed', 'preview/compressed', 'detections')}
    have = wanted & set(types)
    for c in CAMERAS:                                    # one of the two is enough, and the light one is the same picture
        if f'/arati/vision/{c}/preview/compressed' in have:
            have.discard(f'/arati/vision/{c}/stream/compressed')
    kinds = {t: get_message(types[t]) for t in have}
    r.set_filter(rosbag2_py.StorageFilter(topics=sorted(kinds)))
    while r.has_next():
        topic, raw, ns = r.read_next()
        yield topic, deserialize_message(raw, kinds[topic]), ns / NS


def when(m, received):
    """The time in the message's own header, when that is a time; else when it was recorded."""
    s = getattr(getattr(m, 'header', None), 'stamp', None)
    t = s.sec + s.nanosec / NS if s is not None else 0.0
    return t if abs(t - received) < 5.0 else received


def export(messages, out, rate=4.0):
    """The folder this file promises, from `read`'s messages. Returns `run.json`."""
    import cv2
    import numpy as np
    out = pathlib.Path(out).expanduser()
    if (out / 'rows.jsonl').exists():
        raise SystemExit(f'{out} holds a run already')
    by_topic = {t: name for name, (t, _, _) in COLUMNS.items()}
    said = {name: ([], []) for name in COLUMNS}
    shots, found, slid, last = [], {}, {}, {}
    first = None
    for topic, m, received in messages:
        t = when(m, received)
        first = received if first is None else first
        if topic in by_topic:
            name = by_topic[topic]
            said[name][0].append(t)
            said[name][1].append(COLUMNS[name][1](m))
            continue
        cam, what = topic.split('/')[3], topic.rsplit('/', 1)[1]
        if what == 'detections':
            found.setdefault(cam, []).append((t, _boxes(m)))
            continue
        small = cv2.imdecode(np.frombuffer(bytes(m.data), np.uint8), cv2.IMREAD_REDUCED_GRAYSCALE_4)
        if small is None:
            continue
        if cam in last and 0 < t - last[cam][0] < 0.35:
            moved = slide(last[cam][1], small)
            if moved is not None:
                slid.setdefault(cam, []).append((last[cam][0], t, moved))
        last[cam] = t, small
        if not shots or t - max((s[1] for s in shots if s[0] == cam), default=-math.inf) >= 0.98 / rate:
            file = out / 'images' / cam / f'{round(1000 * (t - first)):09d}.jpg'
            file.parent.mkdir(parents=True, exist_ok=True)
            file.write_bytes(bytes(m.data))
            shots.append((cam, t, file))
    if not shots:
        raise SystemExit('no pictures in this bag: record with the profile `training`')
    for name in said:                                   # headers may come out of order
        order = sorted(range(len(said[name][0])), key=said[name][0].__getitem__)
        said[name] = [said[name][0][k] for k in order], [said[name][1][k] for k in order]
    looks = {cam: sorted(some, key=lambda x: x[0]) for cam, some in found.items()}

    def looked(cam, t):
        some = looks.get(cam, [])
        k = bisect.bisect_left(some, t, key=lambda x: x[0])
        near = min(some[max(0, k - 1):k + 1], key=lambda x: abs(x[0] - t), default=(math.inf, None))
        off = near[0] - t
        return dict(found=near[1], found_off_ms=round(1000 * off)) if abs(off) <= LOOKED_S else dict(found=None, found_off_ms=None)
    with open(out / 'rows.jsonl', 'w') as rows:
        for cam, t, file in shots:
            row = dict(picture=str(file.relative_to(out)), camera=cam, t=round(t - first, 4), unix=round(t, 4), **looked(cam, t))
            row.update({name: clean(at(*said[name], t, kind)) for name, (_, _, kind) in COLUMNS.items()})
            rows.write(json.dumps(row) + '\n')
    gyro = said['gyro_rad_s']
    run = dict(pictures={c: sum(s[0] == c for s in shots) for c in {s[0] for s in shots}}, seconds=round(max(s[1] for s in shots) - first, 1),
               messages={name: len(v[0]) for name, v in said.items()},
               clock={c: lag_ms(s, gyro[0], [g[2] for g in gyro[1]]) for c, s in slid.items()})
    (out / 'run.json').write_text(json.dumps(run, indent=1))
    return run


def self_test():
    """A hull that turns to and fro past a wall of noise: the row's numbers are the truth's, and a clock put wrong is found."""
    import tempfile
    from types import SimpleNamespace as N

    import cv2
    import numpy as np
    wall = cv2.GaussianBlur(np.random.default_rng(1).integers(0, 255, (180, 4000), np.uint8), (0, 0), 4)
    wall = cv2.normalize(wall, None, 0, 255, cv2.NORM_MINMAX)
    yaw = lambda t: .35 * math.sin(1.7 * t)  # noqa: E731
    stamp = lambda t: N(header=N(stamp=N(sec=int(t), nanosec=int((t % 1) * NS))))  # noqa: E731

    def run(late):
        for k in range(4000):
            t = 100 + k / 100
            yield '/arati/imu_rates', N(**vars(stamp(t)), vector=N(x=0., y=0., z=.35 * 1.7 * math.cos(1.7 * t))), t + .01
            if k % 50 == 0 and k < 2000:
                yield '/arati/state', N(**vars(stamp(t)), armed=True, mode='AUTO', yaw_deg=(358 + k / 50 * .5) % 360, depth_m=float('nan'), battery_voltage=15.), t
            if k % 20 == 0:                               # the map changes its mind at every word, and motor 2 says nothing
                things = [{'number': n, 'hits': 3 + k} for n in ((1, 2) if k % 40 else (7, 9))]
                yield '/arati/around', N(data=json.dumps({'things': things})), t
                yield '/arati/esc_rpm', N(data=[1200, SILENT]), t
            if k % 15 == 0:                               # a look at one picture of three
                box = N(center=N(position=N(x=k, y=0.)), size_x=1., size_y=1.)
                yield '/arati/vision/forward/detections', N(**vars(stamp(t + late)), detections=[N(results=[N(hypothesis=N(class_id='gate', score=.9))], bbox=box)]), t + .06
            if k % 5 == 0:
                x = int(2000 + 900 * yaw(t))
                ok, jpg = cv2.imencode('.jpg', wall[:, x - 160:x + 160])
                yield '/arati/vision/forward/stream/compressed', N(**vars(stamp(t + late)), data=jpg.tobytes()), t + .05
    for late in (0.0, 0.06):
        with tempfile.TemporaryDirectory() as d:
            got = export(run(late), d)
            clock = got['clock']['forward']
            assert abs(clock['picture_after_gyro_ms'] - 1000 * late) <= 10 and clock['agree'] > .95, clock
            rows = [json.loads(line) for line in open(pathlib.Path(d) / 'rows.jsonl')]
            assert len(rows) == got['pictures']['forward'] and 150 < len(rows) < 170, len(rows)
            r = rows[30]
            assert abs(r['gyro_rad_s'][2] - .35 * 1.7 * math.cos(1.7 * r['unix'])) < 1e-3
            assert r['state']['depth_m'] is None and r['state']['mode'] == 'AUTO' and r['state']['mode'] == 'AUTO'
            assert (r['state']['yaw_deg'] + 180) % 360 - 180 < 10
            assert all(r['rpm'] == [1200, None] for r in rows[1:]), 'a silent motor is none, and no number'
            assert all([t['number'] for t in r['around']['things']] in ([1, 2], [7, 9]) for r in rows), 'things are not averaged'
            looks = [r for r in rows if r['found']]
            assert len(looks) > .9 * len(rows) and {0} < {abs(r['found_off_ms']) for r in looks} <= {0, 50}, 'every picture has the nearest look, and how far off it was'
            assert rows[-1]['state'] is None               # it had stopped talking 20 s before
    nothing = np.random.default_rng(2)
    t = np.arange(0, 30, .05)
    noise = lag_ms([(a, a + .05, float(nothing.normal(0, .02))) for a in t], np.arange(0, 31, .01), .6 * np.cos(np.arange(0, 31, .01)))
    assert noise['picture_after_gyro_ms'] is None and noise['agree'] < AGREES, 'a camera that agrees with nothing has no delay to tell'
    assert abs(turned(359., 1., .5) - 360.) < 1e-9
    print('from_run: ok')


def main():
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument('bag', nargs='?')
    a.add_argument('--out')
    a.add_argument('--rate', type=float, default=4.0, help='pictures a second of each camera')
    a.add_argument('--self-test', action='store_true')
    a = a.parse_args()
    if a.self_test:
        return self_test()
    if not a.bag or not a.out:
        raise SystemExit('which bag, and --out where?')
    print(json.dumps(export(read(a.bag), a.out, a.rate), indent=1))


if __name__ == '__main__':
    sys.exit(main())
