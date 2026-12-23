#!/usr/bin/env python3
"""Synthetic pool floor with exact velocity: score the board's flow path against truth.

Bead arati-4ch.20. No public set has a downward camera over a pool floor
with exact velocity, so this renders one: a floor texture under a pinhole
camera at a chosen height, moved at a chosen body velocity, then degraded by
exposure blur, turbidity (contrast loss, backscatter, sensor noise) and a
moving caustic light field. Each frame pair goes through the same functions
and constants as the control-flow path that feeds the board
(`FlowFrameMixin._process_control`): bucketed Shi-Tomasi corners, pyramidal
LK, the forward-backward check at `fb_reject_px`, the caustic gate and NCC
check, `robust_flow`, `flow_dispersion` and `flow_velocity`.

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
    CAUSTIC_NCC_MIN, CAUSTIC_TOPHAT_MAX, ChainedTracks, caustic_score, detect_corners,
    forward_backward_error, patch_ncc_median, suppress_caustics)
from arati_vision.flow.flow_frame import (  # noqa: E402
    CONTROL_FLOW_BASELINE_S, CONTROL_FLOW_LOW_MOTION_DISPERSION_PX,
    CONTROL_FLOW_MIN_TRACKS)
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


def control_flow(frames, dt, height_m, caustic_suppression=True, chained=False, early_rel=None):
    """The board's flow from anchor frames[0] to frames[-1], through the shipped
    functions: one LK jump, or (chained) ChainedTracks through every frame between.
    (vx, vy) or a reason."""
    a, b = frames[0], frames[-1]
    caustic = caustic_suppression and caustic_score(a) > CAUSTIC_TOPHAT_MAX
    ta = suppress_caustics(a) if caustic else a
    tb = suppress_caustics(b) if caustic else b
    pts = detect_corners(ta, want=WANT_PTS)
    if pts is None or len(pts) < CONTROL_FLOW_MIN_TRACKS:
        return None, 'too few corners'
    if chained:
        tr = ChainedTracks(ta, pts, 0.0)
        for k, f in enumerate(frames[1:], 1):
            tb = suppress_caustics(f) if caustic else f
            tr.step(tb, _LK_PARAMS, FB_PX)
            # The node's adaptive end: stop at the first step quiet enough.
            if early_rel is not None and k < len(frames) - 1 and tr.relative_error() <= early_rel:
                dt = dt * k / (len(frames) - 1)
                break
        _, nxt, st = tr.pairs()
        keep = st.reshape(-1).astype(bool)
    else:
        nxt, status, _ = cv2.calcOpticalFlowPyrLK(ta, tb, pts, None, **_LK_PARAMS)
        if nxt is None:
            return None, 'LK failed'
        fb = forward_backward_error(ta, tb, pts, nxt, _LK_PARAMS)
        if fb is None:
            return None, 'no forward-backward check'
        keep = np.asarray(status).reshape(-1).astype(bool) & (fb <= FB_PX)
    if int(keep.sum()) < CONTROL_FLOW_MIN_TRACKS:
        return None, 'too few tracks survive'
    if caustic and patch_ncc_median(ta, tb, pts.reshape(-1, 2)[keep],
                                    nxt.reshape(-1, 2)[keep]) < CAUSTIC_NCC_MIN:
        return None, 'caustic NCC gate'
    st = keep.astype(np.uint8).reshape(-1, 1)
    flow = robust_flow(pts, nxt, st, min_tracks=CONTROL_FLOW_MIN_TRACKS)
    if flow is None:
        return None, 'robust flow refused'
    # The node's rule: points that agree on no one motion are no measurement.
    if not solve_planar_motion(pts, nxt, st, dt, cx=(W - 1) / 2, cy=(H - 1) / 2).ok:
        return None, 'no common motion'
    disp = flow_dispersion(pts, nxt, st)
    v = flow_velocity(flow[0], flow[1], dt, f_px=F_PX, fy_px=F_PX, height_m=height_m,
                      dispersion_px=disp,
                      low_motion_dispersion_px=CONTROL_FLOW_LOW_MOTION_DISPERSION_PX)
    if not v.ok:
        return None, v.reason
    return (v.vx, v.vy, dt), ''


def run_condition(floor, cond, rng, pairs=30, *, sign=1.0, height_lie=1.0,
                  chained=False, step_hz=60.0, early_rel=None):
    """Score one condition. `sign`/`height_lie` corrupt the renderer for the self-test.
    `chained` tracks through frames rendered at `step_hz` across the baseline."""
    errs, rel, dirs, why, wrong, used = [], [], [], {}, 0, []
    h = cond['height_m']
    dt = CONTROL_FLOW_BASELINE_S
    for _ in range(pairs):
        ang = math.radians(cond['dir_deg'])
        vf, vr = cond['speed'] * math.cos(ang), cond['speed'] * math.sin(ang)
        p0 = (rng.uniform(1.0, FLOOR_M[0] - 1.0), rng.uniform(-FLOOR_M[1] / 2 + 1.0, FLOOR_M[1] / 2 - 1.0))
        vel = (sign * vr, sign * vf)
        t0 = rng.uniform(0, 100)
        kw = dict(exposure_s=cond['exposure_s'], vel=vel, contrast=cond['contrast'],
                  noise=cond['noise'], caustic=cond['caustic'], rng=rng)
        steps = max(1, round(dt * step_hz)) if chained else 1
        frames = [render(floor, (p0[0] + vel[0] * dt * k / steps, p0[1] + vel[1] * dt * k / steps),
                         h * height_lie, t=t0 + dt * k / steps, **kw) for k in range(steps + 1)]
        got, reason = control_flow(frames, dt, h, chained=chained, early_rel=early_rel)
        if got is None:
            why[reason] = why.get(reason, 0) + 1
            continue
        used.append(got[2])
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
            'rate_hz': round(1.0 / float(np.mean(used)), 1) if n else None,
            'err_med': round(float(np.median(rel)), 4) if n else None,
            'err_p95_cm_s': round(float(np.percentile(errs, 95)) * 100, 2) if n else None,
            'dir_p95_deg': round(float(np.percentile(dirs, 95)), 2) if n else None}


def run_sliding(floor, cond, rng, passes=4, *, step_hz=30.0, seconds=1.5):
    """The node's sliding window: one track set stepped at `step_hz` through a
    continuous pass, a sample at every step once it spans the baseline,
    re-anchored when fewer than twice the minimum points live. Scores every sample."""
    errs, rel, wrong, n_samples, span = [], [], 0, 0, 0.0
    h = cond['height_m']
    for _ in range(passes):
        ang = math.radians(cond['dir_deg'])
        vf, vr = cond['speed'] * math.cos(ang), cond['speed'] * math.sin(ang)
        p0 = (rng.uniform(1.0, FLOOR_M[0] - 2.0), rng.uniform(-FLOOR_M[1] / 2 + 1.0, FLOOR_M[1] / 2 - 1.0))
        vel = (vr, vf)
        t0 = rng.uniform(0, 100)
        kw = dict(exposure_s=cond['exposure_s'], vel=vel, contrast=cond['contrast'],
                  noise=cond['noise'], caustic=cond['caustic'], rng=rng)
        tr = None
        for k in range(int(seconds * step_hz) + 1):
            t = k / step_hz
            f = render(floor, (p0[0] + vel[0] * t, p0[1] + vel[1] * t), h, t=t0 + t, **kw)
            if tr is None or tr.alive < 2 * CONTROL_FLOW_MIN_TRACKS:
                tr = ChainedTracks(f, detect_corners(f, want=WANT_PTS), t)
                continue
            tr.step(f, _LK_PARAMS, FB_PX, t)
            w = tr.window(t - CONTROL_FLOW_BASELINE_S)
            if w is None or tr.alive < CONTROL_FLOW_MIN_TRACKS:
                continue
            ts, pts, nxt, st, _ = w
            flow = robust_flow(pts, nxt, st, min_tracks=CONTROL_FLOW_MIN_TRACKS)
            if flow is None:
                continue
            v = flow_velocity(flow[0], flow[1], t - ts, f_px=F_PX, fy_px=F_PX, height_m=h,
                              dispersion_px=flow_dispersion(pts, nxt, st),
                              low_motion_dispersion_px=CONTROL_FLOW_LOW_MOTION_DISPERSION_PX)
            if not v.ok:
                continue
            n_samples += 1
            e = math.hypot(v.vx - vf, v.vy - vr)
            errs.append(e)
            rel.append(e / cond['speed'])
            wrong += e > 0.2 * cond['speed']
        span += seconds
    n = len(errs)
    return {'rate_hz': round(n_samples / span, 1), 'wrong_accepted': round(wrong / max(n, 1), 3),
            'err_med': round(float(np.median(rel)), 4) if n else None,
            'err_p95_cm_s': round(float(np.percentile(errs, 95)) * 100, 2) if n else None}


# A mission as (seconds, forward m/s, right m/s, yaw rate deg/s, counter-clockwise).
MISSION = [(5.0, 0.2, 0.0, 0.0),        # 1 m forward
           (3.0, 0.0, 0.0, 30.0),       # 90 deg turn in place
           (2.5, 0.0, 0.2, 0.0),        # 0.5 m right
           (4.5, 0.2, 0.0, 20.0),       # a 90 deg arc
           (2.5, -0.2, 0.0, 0.0),       # 0.5 m back
           (10.0, 0.2, 0.0, 0.0)]       # 2 m forward


def run_mission(floor, *, height_m=0.8, step_hz=30.0, method='median', start=(4.0, -1.8),
                mission=MISSION, contrast=1.0, noise=0.0, rng=None, coast='last'):
    """Fly `mission` over the floor at `step_hz` and integrate the flow into a path.

    'median' is today's control path: median displacement, refused when the hull
    turns more than CONTROL_FLOW_MAX_ROTATION_RAD in the window (the board then
    coasts on its last velocity). 'rigid' fits rotation and translation to the
    tracks and takes the translation at the image centre. 'hybrid' is the median
    where it is valid and the rigid fit only for the windows it refuses. Heading for the
    integration is the true one, as the board's AHRS would give. Returns endpoint
    error, path length, refused fraction.
    """
    from arati_vision.flow.flow_frame import CONTROL_FLOW_MAX_ROTATION_RAD
    rng = rng or np.random.default_rng(0)
    dt = 1.0 / step_hz
    x, y, yaw = start[0], start[1], 0.0
    est = np.array(start, float)
    hist, tr, refused, samples, path = [], None, 0, 0, 0.0
    truth_v, got = [], []      # per step (t, world v); samples (window middle, world v)
    t = 0.0
    for dur, vf, vr, rate_deg in mission:
        rate = math.radians(rate_deg)
        for _ in range(int(round(dur * step_hz))):
            fwd = (-math.sin(yaw), math.cos(yaw)); right = (math.cos(yaw), math.sin(yaw))
            x += (vf * fwd[0] + vr * right[0]) * dt; y += (vf * fwd[1] + vr * right[1]) * dt
            truth_v.append((t + dt / 2, (vf * fwd[0] + vr * right[0], vf * fwd[1] + vr * right[1])))
            path += math.hypot(vf, vr) * dt
            yaw += rate * dt; t += dt
            hist.append((t, yaw))
            f = render(floor, (x, y), height_m, t=t, yaw=yaw, contrast=contrast, noise=noise, rng=rng)
            v_body = None
            if tr is None or tr.alive < 2 * CONTROL_FLOW_MIN_TRACKS:
                tr = ChainedTracks(f, detect_corners(f, want=WANT_PTS), t)
            else:
                tr.step(f, _LK_PARAMS, FB_PX, t)
                w = tr.window(t - CONTROL_FLOW_BASELINE_S)
                if w is not None and tr.alive >= CONTROL_FLOW_MIN_TRACKS:
                    t0, pts, nxt, st, _ = w
                    span = t - t0
                    t_mid = 0.5 * (t + t0)
                    keep = st.reshape(-1).astype(bool)
                    a, b = pts.reshape(-1, 2)[keep], nxt.reshape(-1, 2)[keep]
                    quiet = abs(rate) * span <= CONTROL_FLOW_MAX_ROTATION_RAD
                    if method == 'median' or (method == 'hybrid' and quiet):
                        if quiet:
                            fl = robust_flow(pts, nxt, st, min_tracks=CONTROL_FLOW_MIN_TRACKS)
                            if fl is not None:
                                v_body = (fl[1] * height_m / (F_PX * span), -fl[0] * height_m / (F_PX * span))
                    else:
                        M, inl = cv2.estimateAffinePartial2D(a, b, method=cv2.RANSAC,
                                                             ransacReprojThreshold=1.0)
                        if M is not None:
                            c = np.array([(W - 1) / 2, (H - 1) / 2])
                            d = M[:, :2] @ c + M[:, 2] - c
                            v_body = (d[1] * height_m / (F_PX * span), -d[0] * height_m / (F_PX * span))
            if v_body is None:
                refused += 1
                continue
            samples += 1
            # The node stamps a sample at its window's middle (flow_publish._stamp_for),
            # and the board corrects at that capture time: rotate it by the heading then.
            mid = yaw - rate * (t - t_mid)
            fwd = (-math.sin(mid), math.cos(mid)); right = (math.cos(mid), math.sin(mid))
            got.append((t_mid, (v_body[0] * fwd[0] + v_body[1] * right[0],
                                v_body[0] * fwd[1] + v_body[1] * right[1])))
    # Integrate step by step with the sample nearest in time to each step's middle;
    # where none lies within one step (a refused stretch), coast: 'last' holds the
    # last sample, 'truth' is a perfect model, the best any coasting could do.
    ts = np.array([g[0] for g in got]) if got else np.zeros(0)
    held = (0.0, 0.0)
    for tm, tv in truth_v:
        k = int(np.argmin(np.abs(ts - tm))) if len(ts) else -1
        if k >= 0 and abs(ts[k] - tm) <= dt:
            v = held = got[k][1]
        else:
            v = held if coast == 'last' else tv
        est += np.array(v) * dt
    err = math.hypot(est[0] - x, est[1] - y)
    return {'method': method + ('' if coast == 'last' else ' +perfect coast'), 'end_err_cm': round(err * 100, 2), 'path_m': round(path, 2),
            'err_pct_of_path': round(100 * err / path, 2) if path > 0 else None,
            'refused_frac': round(refused / max(refused + samples, 1), 3)}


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
                        r = run_condition(floor, cond, rng, pairs, chained=True, step_hz=30.0)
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
    ap.add_argument('--chained', action='store_true', help='track through frames (ChainedTracks)')
    ap.add_argument('--step-hz', type=float, default=60.0, help='frame rate across the baseline')
    ap.add_argument('--only', help='comma list of condition names')
    ap.add_argument('--mission', action='store_true',
                    help='fly MISSION (legs, a turn, an arc) and score the integrated path, median vs rigid')
    ap.add_argument('--sliding', action='store_true',
                    help='the node\'s sliding window over continuous passes (rate and error per sample)')
    ap.add_argument('--blur', action='store_true', help='the tracker against motion blur length')
    ap.add_argument('--early-rel', type=float, default=None,
                    help='end each chained window at this relative error (the node\'s adaptive end)')
    a = ap.parse_args()
    if a.self_test:
        return self_test()
    if a.blur:
        blur_sweep(a.floors.split(','), a.pairs)
        return 0
    result = {'f_px': round(F_PX, 1), 'baseline_s': CONTROL_FLOW_BASELINE_S,
              'pairs': a.pairs, 'floors': {}}
    if a.mission:
        for kind in a.floors.split(','):
            for cond in ({}, {'contrast': 0.25, 'noise': 3.0}):
                for method, coast in (('median', 'last'), ('median', 'truth'), ('rigid', 'last'),
                                      ('hybrid', 'last')):
                    floor = make_floor(kind, np.random.default_rng(0))
                    r = run_mission(floor, method=method, rng=np.random.default_rng(1), coast=coast, **cond)
                    print(kind, 'turbid' if cond else 'clear ', r, flush=True)
        return 0
    for kind in a.floors.split(','):
        rng = np.random.default_rng(7)
        floor = make_floor(kind, rng)
        rows = {}
        for name, change in grid():
            if a.only and name not in a.only.split(','):
                continue
            if a.sliding:
                rows[name] = r = run_sliding(floor, {**BASE, **change}, rng, max(1, a.pairs // 6))
                print(f'{kind:6s} {name:24s} rate {r["rate_hz"]} Hz  wrong {r["wrong_accepted"]:5.3f}  '
                      f'err_med {r["err_med"]}  p95 {r["err_p95_cm_s"]} cm/s', flush=True)
                continue
            rows[name] = run_condition(floor, {**BASE, **change}, rng, a.pairs,
                                       chained=a.chained, step_hz=a.step_hz,
                                       early_rel=a.early_rel)
            r = rows[name]
            print(f'{kind:6s} {name:24s} refused {r["refused"]:5.2f}  wrong {r["wrong_accepted"]:5.2f}  err_med {r["err_med"]}  '
                  f'p95 {r["err_p95_cm_s"]} cm/s  dir_p95 {r["dir_p95_deg"]}  rate {r["rate_hz"]} Hz  {r["refusals"] or ""}',
                  flush=True)
        result['floors'][kind] = rows
    if a.out:
        pathlib.Path(a.out).write_text(json.dumps(result, indent=1))
    return 0


if __name__ == '__main__':
    sys.exit(main())
