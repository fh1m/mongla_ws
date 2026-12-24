#!/usr/bin/env python3
"""The floor reader on real pool films from above, judged by laying two pictures on each other (measured-bars 164).

The films are the library's (`tools/library_root.py`): Bangladeshi pools and RoboSub, tiles, a mosaic, lane
lines, props, and noon sun. None has a gyro log or a taped truth. So the judge is a second, different look at the
floor: features matched between pictures 0.35 and 0.8 s apart (SIFT, a similarity, most of the picture, and the
same answer by way of a picture between). The reader never compares pictures that far apart. The judge also says
how the hull turned, which the gyro says on the vehicle. A tilting hull moves the picture for both alike.

    python3 tools/studies/still_floor_on_pools.py               # makes small copies of the films once, then ~2 minutes
    python3 tools/studies/still_floor_on_pools.py --wrong 1.1   # the reader 10 % too fast: the scale must say so
"""
import argparse
import math
import os
import pathlib
import subprocess
import sys
from concurrent.futures import ProcessPoolExecutor

import cv2
import numpy as np

HERE = pathlib.Path(__file__).resolve()
sys.path[:0] = [str(HERE.parents[1]), str(HERE.parents[2] / 'src' / 'arati_vision')]
from arati_vision.flow import still_floor as F  # noqa: E402
from data_root import data_root  # noqa: E402
from library_root import library  # noqa: E402

FILMS = {
    'final run, bin': '2025/raw_videos/final_run/bin.mkv',
    'final run, octagon': '2025/raw_videos/final_run/octagon_Bottom.mkv',
    'July practice': '2025/raw_videos/practice-others/2025-07-09_13.10.05.mp4',
    'blue mosaic': '2025/raw_videos/practice-others/bin/videos/bin_100-feet.mp4',
    'bin clip': '2025/raw_videos/practice-others/bin/videos/bin_clip.mp4',
    'RoboSub 2026': '2026/raw_videos/robosub-bottom-camera/*fd10de05.webm.mp4',
    'RoboSub, evening sun': '2025/raw_videos/robosub/robosub_testing1_basestation_wins/*8084f2dc.mkv',
    'noon sun, octagon 1': '2025/raw_videos/robosub/clips/octagon/octagon_1.mp4',
    'noon sun, octagon 2': '2025/raw_videos/robosub/clips/octagon/octagon_2.mp4',
    'noon sun, day 1': '2025/raw_videos/robosub/robosub_day1_datasets_adnan_linx/*3b43c5c0.mkv',
    'noon sun, bin': '2025/raw_videos/robosub/robosub_day1_datasets_adnan_linx/bin+oct_1.mkv',
}
F_WIDTHS = 0.85                 # the focal length in picture widths: only turns pixels into heights and back


def small(name):
    """A grey copy 320 px wide, made once: the library is read over the network."""
    to = pathlib.Path(data_root('datasets')) / 'library' / 'down' / (name.replace(' ', '_').replace(',', '') + '.mkv')
    if not to.exists():
        found = sorted(pathlib.Path(library()).glob(FILMS[name]))
        if not found:
            raise SystemExit(f'ERROR: {FILMS[name]} is not in the library')
        to.parent.mkdir(parents=True, exist_ok=True)
        part = to.with_suffix('.part.mkv')
        subprocess.run(['ffmpeg', '-v', 'error', '-y', '-i', str(found[0]), '-an', '-vf', 'scale=320:-2:flags=area,format=gray',
                        '-fps_mode', 'passthrough', '-c:v', 'ffv1', str(part)], check=True, stdin=subprocess.DEVNULL)
        os.rename(part, to)
    return str(to)


def judge(a, b, middle):
    """How the middle of the picture moved from `a` to `b` (px) and turned (rad), or None where that is not certain."""
    (pa, da), (pb, db) = a, b
    if da is None or db is None or len(pa) < 12 or len(pb) < 12:
        return None
    pairs = [m[0] for m in cv2.BFMatcher().knnMatch(da, db, 2) if len(m) == 2 and m[0].distance < 0.75 * m[1].distance]
    if len(pairs) < 10:
        return None
    at, to = np.float32([pa[m.queryIdx] for m in pairs]), np.float32([pb[m.trainIdx] for m in pairs])
    fit, held = cv2.estimateAffinePartial2D(at, to, ransacReprojThreshold=1.5, maxIters=4000, confidence=0.999)
    if fit is None or held.sum() < max(15, 0.4 * len(pairs)) or not 0.9 < math.hypot(fit[0, 0], fit[1, 0]) < 1.1:
        return None
    if np.any(np.ptp(at[held[:, 0] > 0], axis=0) < (100, 70)):
        return None
    x, y = fit @ np.array([*middle, 1.0]) - middle
    return x, y, math.atan2(fit[1, 0], fit[0, 0])


def cut(job):
    path, start, long, wrong = job
    cv2.setNumThreads(1)
    film, sift, t, grey, seen = cv2.VideoCapture(path), cv2.SIFT_create(700, contrastThreshold=0.02), [], [], []
    film.set(cv2.CAP_PROP_POS_MSEC, start * 1000)
    while True:
        ok, picture = film.read()
        now = film.get(cv2.CAP_PROP_POS_MSEC) / 1000
        if not ok or now > start + long:
            break
        picture = picture[..., 0]
        if t and (now <= t[-1] + 1e-3 or np.abs(picture.astype(int) - grey[-1]).mean() < 0.15):
            continue                                        # the recorder said one picture twice
        points, words = sift.detectAndCompute(picture, None)
        t.append(now), grey.append(picture), seen.append((np.float32([p.pt for p in points]), words))
    if len(t) < 40:
        return 0, 0, []
    t, middle = np.array(t), np.array([(grey[0].shape[1] - 1) / 2, (grey[0].shape[0] - 1) / 2])
    f = F_WIDTHS * grey[0].shape[1]
    turns = [(i, got[2] / (t[i] - t[i - 3])) for i in range(3, len(t)) if (got := judge(seen[i - 3], seen[i], middle))]
    if len(turns) < 20:
        return 0, 0, []
    rate = np.convolve(np.interp(t, t[[i for i, _ in turns]], [r for _, r in turns]), np.ones(5) / 5, 'same')
    yaw = np.concatenate([[0], np.cumsum(np.diff(t) * (rate[1:] + rate[:-1]) / 2)])
    reader, pace, asked, told = F.StillFloor([[f, 0, middle[0]], [0, f, middle[1]], [0, 0, 1]]), F.Pace(), 0, []
    for now, picture, turned in zip(t, grey, yaw):
        if pace.wants(now):
            reader.add(picture, now, np.eye(3), -turned, 1.0)
            asked, got = asked + 1, reader.sure()
            if got is not None:
                told.append(((got.t0 + got.t) / 2, wrong * got.x * f, wrong * got.y * f))
    said, out = np.array(told or np.empty((0, 3))), []
    for i in range(0, len(t), 6):
        for apart in (0.35, 0.8):
            j = int(np.searchsorted(t, t[i] + apart))
            if j >= len(t):
                continue
            k = (i + j) // 2
            whole, one, two = judge(seen[i], seen[j], middle), judge(seen[i], seen[k], middle), judge(seen[k], seen[j], middle)
            on = (said[:, 0] >= t[i] - 0.05) & (said[:, 0] <= t[j] + 0.05)
            if not (whole and one and two) or abs(whole[2]) > 0.25 or on.sum() < 3 \
                    or np.diff(np.concatenate([[t[i]], said[on, 0], [t[j]]])).max() > 0.2:
                continue
            c, s = math.cos(two[2]), math.sin(two[2])
            if math.hypot(c * one[0] - s * one[1] + two[0] - whole[0], s * one[0] + c * one[1] + two[1] - whole[1]) > 1.0:
                continue
            q = np.linspace(t[i], t[j], 25)                 # the reader's speeds, summed in the last picture's axes
            x, y = np.interp(q, said[:, 0], said[:, 1]), np.interp(q, said[:, 0], said[:, 2])
            left, d = np.interp(t[j], t, yaw) - np.interp(q, t, yaw), t[j] - t[i]
            out.append((np.mean(np.cos(left) * x - np.sin(left) * y), np.mean(np.sin(left) * x + np.cos(left) * y), whole[0] / d, whole[1] / d))
    return asked, len(told), out


def main():
    say = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    say.add_argument('--cuts', type=int, default=4, help='8 s cuts of each film')
    say.add_argument('--wrong', type=float, default=1.0, help='the reader\'s speeds times this: the judge must notice')
    say.add_argument('--only', default='', help='a word in the film\'s name')
    a = say.parse_args()
    films, jobs = [n for n in FILMS if a.only in n], []
    for name in films:
        film = cv2.VideoCapture(small(name))
        long = film.get(cv2.CAP_PROP_FRAME_COUNT) / film.get(cv2.CAP_PROP_FPS)
        jobs += [(name, (small(name), s, 8.0, a.wrong)) for s in np.linspace(5, long - 15, a.cuts)]
    with ProcessPoolExecutor(max(1, (os.cpu_count() or 2) - 2)) as pool:
        got = list(zip([n for n, _ in jobs], pool.map(cut, [j for _, j in jobs])))
    print('errors in cm/s for a floor 1 m below\n' + f'{"film":22s}{"told":>6s}{"judged":>8s}{"speed":>8s}{"error":>8s}{"95 %":>7s}{"worst":>7s}{"scale":>8s}')
    for name in films:
        parts = [r for n, r in got if n == name]
        asked, told, o = sum(p[0] for p in parts), sum(p[1] for p in parts), np.array([x for p in parts for x in p[2]]).reshape(-1, 4)
        line = f'{name:22s}{told / max(asked, 1):6.0%}{len(o):8d}'
        if len(o):
            cm = 100 / (F_WIDTHS * 320)
            off = np.hypot(*(o[:, :2] - o[:, 2:]).T) * cm
            line += f'{np.median(np.hypot(*o[:, 2:].T)) * cm:8.1f}{np.median(off):8.2f}{np.percentile(off, 95):7.2f}{off.max():7.2f}{np.sum(o[:, :2] * o[:, 2:]) / np.sum(o[:, 2:] ** 2):8.3f}'
        print(line)


if __name__ == '__main__':
    main()
