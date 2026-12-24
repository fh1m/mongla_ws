#!/usr/bin/env python3
"""Synthetic pool floor with exact velocity: score a point tracker against truth.

Bead arati-4ch.20. No public set has a downward camera over a pool floor
with exact velocity, so this renders one: a floor texture under a pinhole
camera at a chosen height, moved at a chosen body velocity, then degraded by
exposure blur, turbidity (contrast loss, backscatter, sensor noise) and a
moving caustic light field. Each window goes through the functions the
localization path still uses (corners, pyramidal LK with the forward-backward
check, the caustic gate, `robust_flow`, `solve_planar_motion`,
`flow_velocity`), followed through every frame. This way of tracking fed the
board until 2026-12-24; the floor reading that replaced it is scored beside
it in moving_light.py. `make_floor` and `render` are also that study's floor.

What it does NOT cover, on purpose: the downward camera's axis remap (its own
tests), flat-port refraction and the planar refit (they need the intrinsics
model; the pinhole here is the rectified water camera), gyro de-rotation (no
rotation is rendered) and the height source (truth height is given). A number
from here is the tracker's and the scale equation's error, nothing else.

The scorer was written before the first run. Per condition:
  refused   fraction of pairs that gave no velocity (the board then gets none)
  err_med   median |speed error| / true speed
  err_p95   95th percentile |velocity error|, cm/s
  dir_p95   95th percentile direction error, degrees
What would falsify the path: on a clean floor, err_med above 1 % or any
refusal; a sign or axis flip shows as a direction error near 180 or 90 degrees.
`--self-test` proves the scorer can fail: it must pass the clean case, and it
must catch a renderer moving the floor the wrong way and a 5 % height error.

    python3 tools/studies/synthetic_floor.py --self-test
    python3 tools/studies/synthetic_floor.py --out /path/result.json
"""
from __future__ import annotations

import argparse
import json
import math
import pathlib
import sys

import cv2
import numpy as np

ROOT = pathlib.Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'src' / 'arati_vision'))

from arati_vision.flow.flow_constants import _LK_PARAMS  # noqa: E402
from arati_vision.flow.flow_features import (  # noqa: E402
    CAUSTIC_NCC_MIN, CAUSTIC_TOPHAT_MAX, caustic_score, detect_corners,
    forward_backward_error, patch_ncc_median, suppress_caustics)
from arati_vision.flow.flow_math import (  # noqa: E402
    flow_dispersion, robust_flow, solve_planar_motion)
from arati_vision.flow.flow_velocity import flow_velocity  # noqa: E402

# The vehicle's downward camera at its working size: 640 x 360 from the
# 1280 x 720 calibration. The focal length comes from the water HFOV, which is
# Snell from the air calibration, computed and not yet measured in water
# (config/calibration/pi_downward_1280x720.json; first-pool-verification.md §9).
W, H = 640, 360
CAL = json.loads((ROOT / 'src/arati_vision/config/calibration/pi_downward_1280x720.json').read_text())
F_PX = (W / 2) / math.tan(math.radians(CAL['hfov_deg_water']) / 2)
BASELINE_S, MIN_TRACKS = 0.12, 20        # the window, and the fewest points that speak
FB_PX = 2.0                 # flow_setup.py: fb_reject_px default
WANT_PTS = 80               # flow_setup.py: want_points default
RES_M = 0.001               # floor texture: 1 mm per texel
FLOOR_M = (8.0, 5.0)


def make_floor(kind: str, rng) -> np.ndarray:
    """A floor texture, uint8, 1 mm per texel.

    'grain'  painted concrete: low-contrast blurred grain only, the hard case
    'tiles'  0.25 m tiles with 5 mm grout and per-tile shade, over the grain
    'lane'   the grain with a 0.25 m dark lane line along x
    """
    ny, nx = int(FLOOR_M[1] / RES_M), int(FLOOR_M[0] / RES_M)
    g = rng.normal(0.0, 1.0, (ny, nx)).astype(np.float32)
    g = cv2.GaussianBlur(g, (0, 0), 2.0)
    g = 128.0 + g * (6.0 / max(float(g.std()), 1e-6))
    if kind == 'tiles':
        tile = int(0.25 / RES_M)
        shade = rng.normal(0.0, 6.0, (ny // tile + 1, nx // tile + 1)).astype(np.float32)
        g += np.kron(shade, np.ones((tile, tile), np.float32))[:ny, :nx]
        grout = np.zeros((ny, nx), bool)
        for k in range(0, nx, tile):
            grout[:, k:k + 5] = True
        for k in range(0, ny, tile):
            grout[k:k + 5, :] = True
        g[grout] -= 45.0
    elif kind == 'lane':
        y0 = ny // 2
        g[y0:y0 + int(0.25 / RES_M), :] -= 70.0
    return np.clip(g, 0, 255).astype(np.float32)


def caustic_field(xm, ym, t, amp):
    """Multiplicative light, moving on the floor on its own (waves, not the hull)."""
    if amp <= 0:
        return 1.0
    s = (np.sin(xm * 31.0 + t * 2.1) + np.sin(ym * 27.0 - t * 1.7) +
         np.sin((xm + ym) * 19.0 + t * 2.9))
    return 1.0 + amp * np.clip(s - 1.2, 0.0, None)


def render(floor, pos_m, height_m, *, t=0.0, exposure_s=0.0, vel=(0.0, 0.0),
           contrast=1.0, noise=0.0, caustic=0.0, rng=None, sub=8, yaw=0.0):
    """One grey frame with the camera centre over floor point pos_m (x right, y forward).

    A camera looking straight down with the bow at the top of the picture: image
    +x is starboard and +y is aft, so a move forward shifts the floor toward +y
    and a move to starboard shifts it toward -x. It was drawn mirrored until
    2026-12-23, which hid a sideways speed of the wrong sign (BUGS B-170).
    `yaw` (rad, counter-clockwise from above) turns the camera about its optical
    axis: body forward is floor (-sin yaw, cos yaw).
    """
    gsd = height_m / F_PX                       # metres per pixel on the floor
    k = max(1, sub if exposure_s > 0 else 1)
    acc = np.zeros((H, W), np.float32)
    u = (np.arange(W) - (W - 1) / 2) * gsd
    v = (np.arange(H) - (H - 1) / 2) * gsd
    for i in range(k):
        dt = exposure_s * ((i + 0.5) / k - 0.5)
        cx, cy = pos_m[0] + vel[0] * dt, pos_m[1] + vel[1] * dt
        # Image (c, r) sees floor x = cx + u(c), y = cy - v(r); texel row ny/2 - y.
        c, s = math.cos(yaw), math.sin(yaw)
        c0, r0 = (W - 1) / 2, (H - 1) / 2
        m = np.array([[c * gsd / RES_M, s * gsd / RES_M, (cx - c * gsd * c0 - s * gsd * r0) / RES_M],
                      [-s * gsd / RES_M, c * gsd / RES_M,
                       floor.shape[0] / 2 - (cy - s * gsd * c0 + c * gsd * r0) / RES_M]],
                     np.float32)
        img = cv2.warpAffine(floor, m, (W, H), flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP,
                             borderMode=cv2.BORDER_REFLECT)
        if caustic > 0:
            xm, ym = np.meshgrid(cx + u, cy - v)
            img = img * caustic_field(xm, ym, t + dt, caustic)
        acc += img
    img = acc / k
    img = contrast * img + (1.0 - contrast) * 110.0          # backscatter veil
    if noise > 0:
        img = img + (rng or np.random.default_rng()).normal(0.0, noise, img.shape)
    return np.clip(img, 0, 255).astype(np.uint8)


def track(frames, pts):
    """Corners of frames[0] followed through every frame: (where they end, status). A point whose
    way back misses by more than FB_PX once is dropped for good."""
    cur, alive = np.array(pts, np.float32), np.ones(len(pts), bool)
    for a, b in zip(frames, frames[1:]):
        nxt, st, _ = cv2.calcOpticalFlowPyrLK(a, b, cur, None, **_LK_PARAMS)
        if nxt is None:
            return cur, np.zeros((len(pts), 1), np.uint8)
        alive &= st.reshape(-1).astype(bool) & (forward_backward_error(a, b, cur, nxt, _LK_PARAMS) <= FB_PX)
        cur = nxt
    return cur, alive.astype(np.uint8).reshape(-1, 1)


def control_flow(frames, dt, height_m):
    """The point tracker's speed from frames[0] to frames[-1], through the shipped functions.
    (vx, vy) or a reason."""
    caustic = caustic_score(frames[0]) > CAUSTIC_TOPHAT_MAX
    if caustic:
        frames = [suppress_caustics(f) for f in frames]
    pts = detect_corners(frames[0], want=WANT_PTS)
    if pts is None or len(pts) < MIN_TRACKS:
        return None, 'too few corners'
    nxt, st = track(frames, pts)
    keep = st.reshape(-1).astype(bool)
    if int(keep.sum()) < MIN_TRACKS:
        return None, 'too few tracks survive'
    if caustic and patch_ncc_median(frames[0], frames[-1], pts.reshape(-1, 2)[keep],
                                    nxt.reshape(-1, 2)[keep]) < CAUSTIC_NCC_MIN:
        return None, 'caustic NCC gate'
    flow = robust_flow(pts, nxt, st, min_tracks=MIN_TRACKS)
    if flow is None:
        return None, 'robust flow refused'
    # The node's rule: points that agree on no one motion are no measurement.
    if not solve_planar_motion(pts, nxt, st, dt, cx=(W - 1) / 2, cy=(H - 1) / 2).ok:
        return None, 'no common motion'
    disp = flow_dispersion(pts, nxt, st)
    v = flow_velocity(flow[0], flow[1], dt, f_px=F_PX, fy_px=F_PX, height_m=height_m, dispersion_px=disp)
    if not v.ok:
        return None, v.reason
    return (v.vx, v.vy), ''


def run_condition(floor, cond, rng, pairs=30, *, sign=1.0, height_lie=1.0,
                  step_hz=30.0):
    """Score one condition. `sign`/`height_lie` corrupt the renderer for the self-test.
    Frames are rendered at `step_hz` across the window."""
    errs, rel, dirs, why, wrong = [], [], [], {}, 0
    h = cond['height_m']
    dt = BASELINE_S
    for _ in range(pairs):
        ang = math.radians(cond['dir_deg'])
        vf, vr = cond['speed'] * math.cos(ang), cond['speed'] * math.sin(ang)
        p0 = (rng.uniform(1.0, FLOOR_M[0] - 1.0), rng.uniform(-FLOOR_M[1] / 2 + 1.0, FLOOR_M[1] / 2 - 1.0))
        vel = (sign * vr, sign * vf)
        t0 = rng.uniform(0, 100)
        kw = dict(exposure_s=cond['exposure_s'], vel=vel, contrast=cond['contrast'],
                  noise=cond['noise'], caustic=cond['caustic'], rng=rng)
        steps = max(1, round(dt * step_hz))
        frames = [render(floor, (p0[0] + vel[0] * dt * k / steps, p0[1] + vel[1] * dt * k / steps),
                         h * height_lie, t=t0 + dt * k / steps, **kw) for k in range(steps + 1)]
        got, reason = control_flow(frames, dt, h)
        if got is None:
            why[reason] = why.get(reason, 0) + 1
            continue
        ex, ey = got[0] - vf, got[1] - vr
        errs.append(math.hypot(ex, ey))
        # Added after the first grid: a refusal is safe (the board coasts on its
        # model), a wrong value it accepts is not. Wrong = off by over 20 % of speed.
        wrong += math.hypot(ex, ey) > 0.2 * cond['speed']
        rel.append(math.hypot(ex, ey) / cond['speed'])
        d = math.degrees(math.atan2(got[1], got[0]) - math.atan2(vr, vf))
        dirs.append(abs((d + 180.0) % 360.0 - 180.0))
    n = len(errs)
    return {'refused': round(1 - n / pairs, 3), 'wrong_accepted': round(wrong / pairs, 3),
            'refusals': why,
            'err_med': round(float(np.median(rel)), 4) if n else None,
            'err_p95_cm_s': round(float(np.percentile(errs, 95)) * 100, 2) if n else None,
            'dir_p95_deg': round(float(np.percentile(dirs, 95)), 2) if n else None}


BASE = dict(height_m=0.8, speed=0.2, dir_deg=0.0, exposure_s=0.0, contrast=1.0,
            noise=0.0, caustic=0.0)


def grid():
    """Conditions, one change from the base at a time, then the combined worst."""
    out = [('clean', {})]
    out += [(f'dir {d}', {'dir_deg': d}) for d in (90, 180, 270, 45)]
    out += [(f'speed {s}', {'speed': s}) for s in (0.05, 0.1, 0.3, 0.5)]
    out += [(f'height {h}', {'height_m': h}) for h in (0.4, 1.5)]
    out += [(f'blur {e * 1e3:.0f} ms', {'exposure_s': e}) for e in (0.005, 0.015, 0.030)]
    out += [(f'turbid c={c}', {'contrast': c, 'noise': n})
            for c, n in ((0.5, 2.0), (0.25, 3.0), (0.12, 4.0), (0.05, 4.0))]
    out += [(f'caustic {a}', {'caustic': a}) for a in (0.3, 0.8)]
    out += [('murky + blur + caustic', {'contrast': 0.25, 'noise': 3.0,
                                        'exposure_s': 0.015, 'caustic': 0.5})]
    return out


def blur_sweep(kinds, pairs) -> None:
    """Does motion blur cost the tracker anything? By blur length, over speed, height and
    exposure, in clear water and in dim (contrast 0.4, noise 6)."""
    rng, got = np.random.default_rng(7), {}
    edges = (2, 5, 10, 15, 20, 30, 50)
    for kind in kinds:
        floor = make_floor(kind, rng)
        for dim, look in (('clear', {'noise': 2.0}), ('dim', {'noise': 6.0, 'contrast': 0.4})):
            for h in (0.6, 1.2):
                for v in (0.25, 0.5, 0.8):
                    for ms in (2, 10, 20, 33):
                        cond = {**BASE, **look, 'height_m': h, 'speed': v, 'exposure_s': ms / 1000.0,
                                'dir_deg': rng.uniform(0, 360)}
                        r = run_condition(floor, cond, rng, pairs)
                        px = v * ms / 1000.0 * F_PX / h
                        got.setdefault((dim, next(e for e in edges if px < e)), []).append(r)
    for (dim, edge), rows in sorted(got.items()):
        errs = [r['err_med'] for r in rows if r['err_med'] is not None]
        print(f'{dim:5s} blur under {edge:2d} px: {len(rows) * pairs:4d} windows, '
              f'answered {1 - np.mean([r["refused"] for r in rows]):.2f}, '
              f'wrong {np.mean([r["wrong_accepted"] for r in rows]):.3f}, '
              f'err_med {100 * np.median(errs) if errs else float("nan"):.2f} %')


def self_test() -> int:
    rng = np.random.default_rng(1)
    floor = make_floor('tiles', rng)
    clean = run_condition(floor, BASE, rng, pairs=12)
    flipped = run_condition(floor, BASE, rng, pairs=12, sign=-1.0)
    scaled = run_condition(floor, BASE, rng, pairs=12, height_lie=1.05)
    print('clean  ', clean)
    print('flipped', flipped)
    print('h +5 % ', scaled)
    ok = (clean['refused'] == 0 and clean['err_med'] is not None and clean['err_med'] < 0.01
          and flipped['dir_p95_deg'] is not None and flipped['dir_p95_deg'] > 170
          and scaled['err_med'] is not None and 0.035 < scaled['err_med'] < 0.065)
    print('self-test', 'PASS' if ok else 'FAIL')
    return 0 if ok else 1


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--self-test', action='store_true')
    ap.add_argument('--pairs', type=int, default=30)
    ap.add_argument('--floors', default='tiles,grain,lane')
    ap.add_argument('--out', help='write the result table as JSON here')
    ap.add_argument('--step-hz', type=float, default=30.0, help='frame rate across the window')
    ap.add_argument('--only', help='comma list of condition names')
    ap.add_argument('--blur', action='store_true', help='the tracker against motion blur length')
    a = ap.parse_args()
    if a.self_test:
        return self_test()
    if a.blur:
        blur_sweep(a.floors.split(','), a.pairs)
        return 0
    result = {'f_px': round(F_PX, 1), 'baseline_s': BASELINE_S,
              'pairs': a.pairs, 'floors': {}}
    for kind in a.floors.split(','):
        rng = np.random.default_rng(7)
        floor = make_floor(kind, rng)
        rows = {}
        for name, change in grid():
            if a.only and name not in a.only.split(','):
                continue
            rows[name] = run_condition(floor, {**BASE, **change}, rng, a.pairs, step_hz=a.step_hz)
            r = rows[name]
            print(f'{kind:6s} {name:24s} refused {r["refused"]:5.2f}  wrong {r["wrong_accepted"]:5.2f}  err_med {r["err_med"]}  '
                  f'p95 {r["err_p95_cm_s"]} cm/s  dir_p95 {r["dir_p95_deg"]}  {r["refusals"] or ""}',
                  flush=True)
        result['floors'][kind] = rows
    if a.out:
        pathlib.Path(a.out).write_text(json.dumps(result, indent=1))
    return 0


if __name__ == '__main__':
    sys.exit(main())
