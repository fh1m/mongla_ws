#!/usr/bin/env python3
"""Whose speed is right when the sun moves on the floor: the tracker's or the floor reading's?

Both through the shipped functions (ChainedTracks and StillFloor), over floors drawn here with the
hull's motion known, lit by light bent through a moving water surface: rays through 40 waves of every
length from 6 cm to 1 m, each at its own real speed, with the sun's half degree. The camera is soft,
noisy and JPEG-compressed. Then the traps: a fixed sensor pattern, weak grain, small repeating tiles,
turning, and no sun at all. Wrong is over 2 cm/s off. The hull sways 2 mm throughout, and a "still" run
glides to a stop first. Real footage under water is tools/studies/still_floor_on_aqualoc.py.

    python3 tools/studies/moving_light.py                      # every case, minutes
    python3 tools/studies/moving_light.py --only sun,'no sun'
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

from arati_vision.flow.flow_still import AGREE, FRESH_S  # noqa: E402
from arati_vision.flow.still_floor import StillFloor  # noqa: E402

HZ, WINDOW, HEIGHT_M, WATER_M = 30.0, 4, 0.9, 1.6
DT = WINDOW / HZ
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
    """For the end of each window: the tracker's speed, the floor reading's, and the one the board is sent,
    each (heights a second ahead and right, from, to) or None. `yaw`: the picture's turn, rad/s, x toward y."""
    k = np.array([[sf.F_PX / 2, 0, sf.W / 4 - 0.5], [0, sf.F_PX / 2, sf.H / 4 - 0.5], [0, 0, 1.0]])
    still, say, out = StillFloor(k), None, []
    for n, f in enumerate(frames):
        t = n / HZ
        if still.wants(t):
            still.add(cv2.resize(f, (sf.W // 2, sf.H // 2), interpolation=cv2.INTER_AREA), t, np.eye(3), -yaw * t, HEIGHT_M)
        if n % 2 == 0:
            got = still.sure()
            say = say if got is None else (got.y, -got.x, got.t0, got.t)
        if n and n % WINDOW == 0:
            flow, _ = sf.control_flow(frames[n - WINDOW:n + 1], DT, 1.0, chained=True)
            tracked = None if flow is None else (*flow[:2], t - DT, t)
            read = say if say is not None and t - say[3] <= FRESH_S else None
            same = tracked and read and math.hypot(tracked[0] - read[0], tracked[1] - read[1]) <= AGREE
            out.append((tracked, read, tracked if same else read))
    return out


def off(said, where, mirrored=False):
    """How far off (cm/s) a speed is from the hull's own over the same time."""
    if said is None:
        return None
    ahead, right, t0, t = said
    at, yaw, k = np.array([w[0] for w in where]), [w[1] for w in where], np.arange(len(where)) / HZ
    d = np.array([np.interp(t, k, at[:, i]) - np.interp(t0, k, at[:, i]) for i in (0, 1)]) / (t - t0) / HEIGHT_M
    mid = np.interp((t0 + t) / 2, k, yaw)
    truth = -math.sin(mid) * d[0] + math.cos(mid) * d[1], math.cos(mid) * d[0] + math.sin(mid) * d[1]
    return 100 * HEIGHT_M * math.hypot((-ahead if mirrored else ahead) - truth[0], right - truth[1])


def drawn(job):
    name, kind, spread, speed, seed = job
    frames, where = film(kind, CASES[name], spread, speed, np.random.default_rng(seed))
    return name, kind, [[off(one, where) for one in three]
                        for three in answers(frames, math.radians(CASES[name].get('yaw', 0.0)))]


WHO = ('tracker', 'floor reading', 'the board is sent')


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


def self_test() -> int:
    """The scorer must call a mirrored reading wrong and a right one right."""
    frames, where = film('grain', SHADE, 0.4, 0.3, np.random.default_rng(1), frames=6 * WINDOW + 1)
    said = answers(frames)[-1][1]
    right, mirrored = off(said, where), off(said, where, mirrored=True)
    print(f'as read {right:.2f} cm/s off, mirrored {mirrored:.1f}')
    ok = right < 2.0 < mirrored
    print('self-test', 'PASS' if ok else 'FAIL')
    return 0 if ok else 1


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--only', default='', help='comma list of drawn cases')
    ap.add_argument('--seeds', type=int, default=2)
    ap.add_argument('--first-seed', type=int, default=0, help='floors and waves not seen before')
    ap.add_argument('--jobs', type=int, default=8)
    ap.add_argument('--self-test', action='store_true')
    a = ap.parse_args()
    cv2.setNumThreads(1)
    if a.self_test:
        return self_test()
    names = [c.strip() for c in a.only.split(',') if c.strip()] or list(CASES)
    unknown = [c for c in names if c not in CASES]
    if unknown:
        ap.error(f'no such case: {", ".join(unknown)}. Cases: {", ".join(CASES)}')
    run_drawn(names, a.seeds, a.jobs, a.first_seed)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
