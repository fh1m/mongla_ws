#!/usr/bin/env python3
"""Whose speed is right when the sun moves on the floor: the tracker's or the whole picture's?

Two ways, both through the shipped functions (ChainedTracks and WholePicture + LightWatch).

  drawn   Floors with the hull's motion known, lit by light bent through a moving water surface:
          rays through 40 waves of every length from 6 cm to 1 m, each at its own real speed, with
          the sun's half degree. The camera is soft, noisy and JPEG-compressed. Then the traps: a
          fixed sensor pattern, weak grain, small repeating tiles, turning, and no sun at all.
          Wrong is over 2 cm/s off. The hull sways 2 mm throughout, and a "still" run glides to a
          stop first.
  clips   Real footage looking down. The truth is features matched over 0.53 s at full size: light
          on the floor does not live that long, the floor does. Kept only when the two halves of
          the gap add up to it. Scored on the summed shift of four windows, px at 640 wide.

    python3 tools/studies/moving_light.py                      # drawn, every case, minutes
    python3 tools/studies/moving_light.py --only sun,'no sun'
    python3 tools/studies/moving_light.py --clips CLIP [CLIP ...]
    python3 tools/studies/moving_light.py --self-test
"""
import argparse
import math
import pathlib
import sys
from concurrent.futures import ProcessPoolExecutor

import cv2
import numpy as np

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import synthetic_floor as sf  # noqa: E402

from arati_vision.flow.light_witness import LightWitness  # noqa: E402
from arati_vision.flow.whole_picture import LightWatch, WholePicture  # noqa: E402

HZ, WINDOW, HEIGHT_M, WATER_M = 30.0, 4, 0.9, 1.6
DT = WINDOW / HZ
CM_S = 100.0 * HEIGHT_M / sf.F_PX / DT          # cm/s for one pixel a window
SUN = dict(blur=1.2, noise=4.0, slope=0.05)
SHADE = dict(blur=1.2, noise=4.0, slope=0.0)
CASES = {
    'sun': SUN, 'sun soft waves': {**SUN, 'slope': 0.02}, 'sun steep waves': {**SUN, 'slope': 0.1},
    'sun noise 10': {**SUN, 'noise': 10.0}, 'sun mosaic': {**SUN, 'mosaic': 1},
    'sun turn 5 deg/s': {**SUN, 'yaw': 5.0}, 'sun turn 10 deg/s': {**SUN, 'yaw': 10.0},
    'sun turn 30 deg/s': {**SUN, 'yaw': 30.0}, 'sun weak grain': {**SUN, 'weak': 0.35},
    'sun pattern': {**SUN, 'pattern': 1.5}, 'sun weak pattern': {**SUN, 'weak': 0.35, 'pattern': 1.5},
    'no sun': SHADE, 'no sun fast': {**SHADE, 'fast': 0.8}, 'no sun mosaic': {**SHADE, 'mosaic': 1},
    'no sun dim': {**SHADE, 'weak': 0.35, 'noise': 8.0}, 'no sun turn 10 deg/s': {**SHADE, 'yaw': 10.0},
    'no sun weak pattern': {**SHADE, 'weak': 0.35, 'pattern': 1.5},
    'only a pattern': {**SHADE, 'weak': 0.0, 'pattern': 1.5}}


class Waves:
    """A water surface of 40 waves, slope rms `slope`, running within `spread` rad of +x."""

    def __init__(self, slope, rng, spread):
        k = 2 * np.pi / np.exp(rng.uniform(math.log(0.06), 0.0, 40))
        way = rng.uniform(-spread, spread, 40)
        self.kx, self.ky, self.ux, self.uy = k * np.cos(way), k * np.sin(way), np.cos(way), np.sin(way)
        self.w = np.sqrt((9.81 * k + 7.3e-5 * k ** 3) * np.tanh(k * WATER_M))
        self.phase, self.each = rng.uniform(0, 2 * np.pi, 40), slope * math.sqrt(2 / 40)

    def loop(self, wide=2.4, seconds=2.0, cell=0.01, ray=0.005):
        """The light as uint8 pictures at 30 Hz (128 is the mean) that repeat after `seconds`
        and tile the floor every `wide` metres: for a rehearsal, where it is drawn live."""
        for name in ('kx', 'ky'):
            setattr(self, name, np.round(getattr(self, name) * wide / 2 / np.pi) * 2 * np.pi / wide)
        self.w = np.round(self.w * seconds / 2 / np.pi) * 2 * np.pi / seconds
        at, n, bend = np.arange(0, wide, ray, dtype=np.float32), round(wide / cell), WATER_M * (1 - 1 / 1.333)
        ex = np.exp(1j * np.outer(self.kx, at)).astype(np.complex64)
        ey = np.exp(1j * np.outer(self.ky, at)).astype(np.complex64).T
        film = []
        for k in range(round(seconds * HZ)):
            c = (self.each * np.exp(1j * (self.phase - self.w * k / HZ))).astype(np.complex64)
            x = (at[None, :] - bend * ((ey * (c * self.ux)) @ ex).imag).ravel() / cell
            y = (at[:, None] - bend * ((ey * (c * self.uy)) @ ex).imag).ravel() / cell
            x0, y0, got = np.floor(x).astype(int), np.floor(y).astype(int), 0.0
            for dx, wx in ((0, x0 + 1 - x), (1, x - x0)):        # each ray spread over four cells
                for dy, wy in ((0, y0 + 1 - y), (1, y - y0)):
                    got = got + np.bincount((y0 + dy) % n * n + (x0 + dx) % n, wx * wy, n * n)
            soft = np.tile(got.reshape(n, n).astype(np.float32) * (ray / cell) ** 2, (3, 3))
            soft = cv2.GaussianBlur(soft, (0, 0), 0.8)[n:2 * n, n:2 * n]
            film.append(np.clip(128 * soft, 0, 255).astype(np.uint8))
        return film

    def light(self, cx, cy, t, wide=1.1, cell=0.006, ray=0.005):
        """Light on the floor (mean 1) over a square round (cx, cy): rays bent by the slope."""
        reach = wide / 2 + 0.35
        x = np.arange(cx - reach, cx + reach, ray, dtype=np.float32)
        y = np.arange(cy - reach, cy + reach, ray, dtype=np.float32)
        ex = np.exp(1j * np.outer(self.kx, x)).astype(np.complex64)
        ey = np.exp(1j * np.outer(self.ky, y)).astype(np.complex64).T
        c = (self.each * np.exp(1j * (self.phase - self.w * t))).astype(np.complex64)
        bend = WATER_M * (1 - 1 / 1.333)
        n = int(wide / cell)
        ix = ((x[None, :] - bend * ((ey * (c * self.ux)) @ ex).imag - cx + wide / 2) / cell).astype(int)
        iy = ((y[:, None] - bend * ((ey * (c * self.uy)) @ ex).imag - cy + wide / 2) / cell).astype(int)
        ok = (ix >= 0) & (ix < n) & (iy >= 0) & (iy < n)
        got = np.bincount(iy[ok] * n + ix[ok], minlength=n * n).reshape(n, n).astype(np.float32)
        return cv2.GaussianBlur(got * (ray / cell) ** 2, (0, 0), WATER_M * 0.0047 / 1.333 / cell)


def floor_of(kind, case, rng):
    floor = sf.make_floor(kind, rng)
    if 'mosaic' in case:                    # 25 mm tiles, 3 mm grout
        line = np.zeros(floor.shape, bool)
        for k in range(3):
            line[k::25, :] = line[:, k::25] = True
        floor = np.where(line, 60.0, floor).astype(np.float32)
    return 128 + (floor - 128) * case.get('weak', 1.0)


def film(kind, case, spread, speed, rng, frames=28):
    """Grey frames at 30 Hz and the (floor position, yaw) each was taken at."""
    floor, waves = floor_of(kind, case, rng), Waves(case['slope'], rng, spread)
    gsd, turn = HEIGHT_M / sf.F_PX, math.radians(case.get('yaw', 0.0))
    speed = case.get('fast', speed) if speed else 0.0
    pattern = rng.normal(0, case.get('pattern', 0.0), (sf.H, sf.W))
    base = np.array((3.0 + rng.uniform(0, 1), rng.uniform(-1.5, 0.5)))
    phase, t0 = rng.uniform(0, 2 * np.pi, 2), rng.uniform(0, 50)
    u, v = np.meshgrid((np.arange(sf.W) - (sf.W - 1) / 2) * gsd, (np.arange(sf.H) - (sf.H - 1) / 2) * gsd)
    out, where = [], []
    for k in range(frames):
        yaw, at = turn * k / HZ, base + 0.002 * np.sin(2 * math.pi * 0.7 * k / HZ + phase)
        img = 0.8 * sf.render(floor, at, HEIGHT_M, yaw=yaw).astype(np.float32)
        if case['slope']:
            light = waves.light(*at, t0 + k / HZ)
            x, y = math.cos(yaw) * u + math.sin(yaw) * v, math.sin(yaw) * u - math.cos(yaw) * v
            half = light.shape[0] / 2 - 0.5
            light = cv2.remap(light, (x / 0.006 + half).astype(np.float32),
                              (y / 0.006 + half).astype(np.float32), cv2.INTER_LINEAR,
                              borderMode=cv2.BORDER_REPLICATE)
            img *= 0.3 + 0.7 * light
        img = cv2.GaussianBlur(img, (0, 0), case['blur']) + pattern + rng.normal(0, case['noise'], img.shape)
        img = np.clip(img, 0, 255).astype(np.uint8)
        out.append(cv2.imdecode(cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 80])[1], 0))
        where.append((at, yaw))
        v_now = speed if speed else 0.15 * math.exp(-(k + 1) / HZ / 0.25)
        base = base + np.array((-math.sin(yaw), math.cos(yaw))) * v_now / HZ
    return out, where


def answers(frames, yaw=0.0):
    """Per window: the tracker's px shift, the same when the picture bears it out, the whole
    picture's, and what the board is told, or None. `yaw` is what the gyro says the picture turns at, rad/s, x toward y."""
    whole, watch, read, out = WholePicture(sf.CONTROL_FLOW_BASELINE_S), LightWatch(), {}, []
    witness, middle = LightWitness(), ((sf.W - 1) / 2, (sf.H - 1) / 2)
    turn = lambda t0, t: yaw * (t - t0)  # noqa: E731
    for k, f in enumerate(frames):
        read[k] = whole.step(f, k / HZ, None, turn, middle)
    kept = iter(enumerate(frames))
    for k in range(0, len(frames) - WINDOW, WINDOW):
        got, _ = sf.control_flow(frames[k:k + WINDOW + 1], DT, 1.0, chained=True)
        px = None if got is None else (-got[1] * sf.F_PX * DT, got[0] * sf.F_PX * DT)
        r = read[k + WINDOW]
        shift = None if r is None else (r.dx, r.dy)
        t = (k + WINDOW) / HZ
        for n, f in kept:
            witness.see(f, n / HZ)
            if n == k + WINDOW:
                break
        borne = px is not None and witness.bears_out(px, DT, turn, middle)
        use = r is not None and watch.judge(r, px, DT)
        trusted = px if borne and not watch.doubts(t) else None
        out.append((px, px if borne else None, shift, shift if use or trusted is None else trusted))
    return out


def drawn(job):
    name, kind, spread, speed, seed = job
    frames, where = film(kind, CASES[name], spread, speed, np.random.default_rng(seed))
    rows = []
    for k, three in enumerate(answers(frames, math.radians(CASES[name].get('yaw', 0.0)))):
        (a, y0), (b, y1) = where[k * WINDOW], where[(k + 1) * WINDOW]
        mid, d = (y0 + y1) / 2, (b - a) * sf.F_PX / HEIGHT_M
        fwd, right = -math.sin(mid) * d[0] + math.cos(mid) * d[1], math.cos(mid) * d[0] + math.sin(mid) * d[1]
        rows.append([None if s is None else CM_S * math.hypot(s[0] + right, s[1] - fwd) for s in three])
    return name, kind, rows


WHO = ('tracker', 'tracker, borne out', 'whole picture', 'together')


def run_drawn(names, seeds, jobs, first=0):
    todo = [(c, f, sp, v, s) for c in names for f in ('tiles', 'grain') for sp in (math.pi, 0.4)
            for v in (0.0, 0.3) for s in range(first, first + seeds)]
    got = {}
    with ProcessPoolExecutor(jobs) as pool:
        for name, kind, rows in pool.map(drawn, todo):
            got.setdefault((name, kind), []).extend(rows)
    print('answered / median cm/s / 95th / wrong (over 2 cm/s) of those answered')
    print(f'{"":27s}' + ''.join(f'{w:28s}' for w in WHO))
    for (name, kind), rows in got.items():
        line = f'{name:21s}{kind:6s}'
        for w in range(len(WHO)):
            e = np.array([r[w] for r in rows if r[w] is not None])
            line += (f'{len(e) / len(rows):4.0%} {np.median(e):6.2f} {np.percentile(e, 95):6.2f} '
                     f'{np.mean(e > 2):4.0%}      ' if len(e) else f'{"0 %":28s}')
        print(line, flush=True)
    return got


def matched(a, b):
    """The middle's shift from full-size `a` to `b` by features, px at 640 wide, or None."""
    sift = cv2.SIFT_create(6000, contrastThreshold=0.02)
    (ka, da), (kb, db) = sift.detectAndCompute(a, None), sift.detectAndCompute(b, None)
    if da is None or db is None or len(kb) < 2:
        return None
    good = [m[0] for m in cv2.BFMatcher().knnMatch(da, db, k=2)
            if len(m) == 2 and m[0].distance < 0.75 * m[1].distance]
    if len(good) < 25:
        return None
    fit, inliers = cv2.estimateAffinePartial2D(np.float32([ka[m.queryIdx].pt for m in good]),
                                               np.float32([kb[m.trainIdx].pt for m in good]),
                                               ransacReprojThreshold=2.5)
    if fit is None or inliers.sum() < 25 or inliers.mean() < 0.15:
        return None
    mid = np.float32([[[640, 360]]])
    return (cv2.transform(mid, fit) - mid)[0, 0] / 2


def clip(job):
    path, start = job
    cv2.setNumThreads(1)
    cap = cv2.VideoCapture(path)
    hop, small, big = max(1, round((cap.get(cv2.CAP_PROP_FPS) or 30.0) / HZ)), [], []
    cap.set(cv2.CAP_PROP_POS_FRAMES, start)
    for k in range(4 * WINDOW * hop + 1):
        ok, frame = cap.read()
        if not ok:
            return None
        if k % hop == 0:
            grey = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            small.append(cv2.resize(grey, (sf.W, sf.H), interpolation=cv2.INTER_AREA))
            if len(small) % (2 * WINDOW) == 1:
                f = cv2.resize(grey, (1280, 720), interpolation=cv2.INTER_AREA).astype(np.float32)
                big.append(np.clip(128 + 300 * (f / np.maximum(cv2.GaussianBlur(f, (0, 0), 4), 4) - 1),
                                   0, 255).astype(np.uint8))
    truth, first, second = matched(big[0], big[2]), matched(big[0], big[1]), matched(big[1], big[2])
    if truth is None or first is None or second is None or math.hypot(*(first + second - truth)) > 1.5:
        return None
    three = answers(small)
    return ([None if any(a[w] is None for a in three)
             else math.hypot(*(np.sum([a[w] for a in three], axis=0) - truth)) for w in range(len(WHO))],
            sf.caustic_score(small[0]))


def run_clips(paths, starts, jobs):
    for path in paths:
        cap = cv2.VideoCapture(path)
        last = cap.get(cv2.CAP_PROP_FRAME_COUNT) - 1.2 * (cap.get(cv2.CAP_PROP_FPS) or 30.0)
        with ProcessPoolExecutor(jobs) as pool:
            rows = [r for r in pool.map(clip, [(path, int(s)) for s in np.linspace(0, max(last, 0), starts)])
                    if r is not None]
        print(f'\n{pathlib.Path(path).name}: {len(rows)} of {starts} runs have a truth, sun score '
              f'{np.median([r[1] for r in rows]) if rows else math.nan:.3f}')
        for w, who in enumerate(WHO):
            e = np.array([r[0][w] for r in rows if r[0][w] is not None])
            if len(e):
                print(f'  {who:14s} whole run answered {len(e):3d}, off by {np.median(e):4.1f} px median, '
                      f'{np.percentile(e, 90):4.1f} at the 90th, over 3 px {np.mean(e > 3):4.0%}', flush=True)


def self_test() -> int:
    """The scorer must call a mirrored reading wrong and a right one right."""
    frames, where = film('grain', SHADE, 0.4, 0.3, np.random.default_rng(1), frames=2 * WINDOW + 1)
    three = answers(frames)[0]
    ahead = (where[WINDOW][0] - where[0][0])[1] * sf.F_PX / HEIGHT_M
    right, mirrored = abs(three[2][1] - ahead) * CM_S, abs(-three[2][1] - ahead) * CM_S
    print(f'as read {right:.2f} cm/s off, mirrored {mirrored:.1f}')
    ok = right < 2.0 < mirrored
    print('self-test', 'PASS' if ok else 'FAIL')
    return 0 if ok else 1


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--only', default='', help='comma list of drawn cases')
    ap.add_argument('--clips', nargs='+', help='real footage looking down, instead of drawn floors')
    ap.add_argument('--starts', type=int, default=60, help='runs per clip')
    ap.add_argument('--seeds', type=int, default=2)
    ap.add_argument('--first-seed', type=int, default=0, help='floors and waves not seen before')
    ap.add_argument('--jobs', type=int, default=8)
    ap.add_argument('--self-test', action='store_true')
    a = ap.parse_args()
    cv2.setNumThreads(1)
    if a.self_test:
        return self_test()
    if a.clips:
        run_clips(a.clips, a.starts, a.jobs)
        return 0
    names = [c.strip() for c in a.only.split(',') if c.strip()] or list(CASES)
    unknown = [c for c in names if c not in CASES]
    if unknown:
        ap.error(f'no such case: {", ".join(unknown)}. Cases: {", ".join(CASES)}')
    run_drawn(names, a.seeds, a.jobs, a.first_seed)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
