# Bottom tracking: the downward camera as Mongla's distance and path sensor

The owner's brief (2026-12-20): at the next water test the mono downward camera,
with height from the barometer, must measure leg distances (0.5, 1, 2 m) in all
four directions, and track long missions of straight legs, yaw turns and arcs,
with a velocity that is robust, fast, and used by both Kutum and the board.
The work is the bead epic `mongla_ws-4ch`; this page is its design and critique.

State: **BUILT, NEVER FLOWN.** No downward flow has run in water on this
hull: on 2026-12-09 the camera was covered, and on 2026-12-18 the localization
ran inertial-only and reached 934 m.

## 1. The chain as it is

```
mono camera (Sonix, 210 fps, auto exposure)
  -> flow_node: Shi-Tomasi corners, bucketed; pyramidal LK (31 px, 3 levels);
     forward-backward check; RANSAC similarity (solve_planar_motion);
     gyro de-rotation on the board's clock; refraction-corrected focal length
     (741 px in water); height = pool depth + depth (baro), or the tile grating
  -> /mongla/vision/downward/velocity      (gated, quality, body FRD)
       -> localization InEKF: update_body_velocity_xy with omega x r
       -> manager: flow path (dead reckoning with the board heading)   [new]
  -> /mongla/vision/downward/control_velocity  (short baseline, when the board asks)
       -> manager: omega x r removed [new] -> VISION_SPEED_ESTIMATE (FLOW_CAP)
       -> board velocity_estimator -> estimated_leg: move_distance, cross-track held
```

## 2. What the field does, and what we take from it

Research for this pass: 11 searches here and about 28 by a Haiku researcher
(report kept in the session scratchpad, findings below with their sources).

| approach | evidence | verdict here |
|---|---|---|
| Sparse KLT + RANSAC (ours) | UW-VO (arXiv 1806.05842): KLT beats descriptor tracking underwater; measured-bars 94: XFeat in our own solver is 4x worse at small steps and 13x the CPU | **keep as the primary** |
| Learned dense flow (NeuFlow v2, SEA-RAFT, RAFT-small) | NeuFlow v2: over 20 FPS at 512x384 on an embedded GPU module, by its authors (arXiv 2408.10161); none in the Hailo model zoo; the DFC rejects GridSample (Hailo forum) | **rejected for the water test**: no Hailo path, CPU too slow at our rate |
| Learned sparse (XFeat, LightGlue, SuperPoint) | XFeat measured worse than LK here (section 94); LightGlue 20 FPS on a desktop i7 | rejected; XFeat stays for place recognition (po7.15.4) |
| Dense direct homography over a plane (RaD-VIO, arXiv 1810.08704; ICIA on drones, Martinez et al.) | uses every pixel, so it does not need corners; outperforms feature methods on low texture by its authors' account | **the second estimator** (4ch.5), in its cheap form: global phase correlation on de-rotated frames |
| PX4 / ArduPilot flow fusion | a flow sensor fused as velocity with the sensor's position offset (`EKF2_OF_POS_X/Y/Z`), quality mostly a health bit | matches ours; the offset was the missing piece (section 3) |
| Caustics removal (Agrafiotis et al., arXiv 2212.10167; RecGS) | caustics carry a coherent flow field and their bright edges dominate corner detection | a real failure mode (4ch.6) |

## 3. Critique: what would have failed in water, and what this pass changed

1. **The lever arm and the baro offset were never set** (`frames.yaml` all null).
   From the hull CAD with the electronics (measured-bars 130): the lens hangs
   119 mm below the IMU and 10 mm ahead of it, and the Bar30 is at the lens's
   height. The surprise is the axis: yaw in place moves the lens only 0.5 cm/s,
   but pitch and roll swing it 3.6 cm/s at 0.3 rad/s, the rate of the heave
   buzz seen on 2026-12-18. **Filled**; a tape of the IMU chip closes 4ch.1.
2. **The board was sent the lens's velocity, not the hull's.** Localization
   removed omega x r; the FLOW_CAP uplink did not, and the board's estimator
   does not either, so every pitch oscillation and every arc was integrated
   as travel. **Fixed** (`srot_uplink.remove_lever_arm`): with an arm and no
   fresh rates it refuses rather than send a velocity it knows is wrong.
3. **One path, through the filter only.** The filter depends on many switches.
   **Added** the flow path: gated flow at the IMU, rotated by the board's
   heading, restarted on arm and disarm, gaps counted as blind and never
   bridged (`mongla_control/flow_path.py`, `/mongla/flow_path`, Batighor's
   Track instrument in the Flow view). It reads a leg's length and drift and a
   square's closure directly.
4. **Exposure is the camera's to choose and nobody reads it.** Auto exposure
   with dynamic frame rate, no cap: blur = v t f / h, 7.4 px at 0.5 m/s,
   20 ms, 1 m. The SAUVC 2027 pool (Singapore Polytechnic, olympic 50 by 25 m)
   is deeper and darker than our test pools. Open: 4ch.4.
5. **One estimator.** Corners vanish on plain tiles, in blur and turbidity;
   then LK refuses and the leg goes blind. Open: 4ch.5, phase correlation
   beside LK, each on its own topic, disagreement as health.
6. **Caustics** can win the RANSAC vote with the light field's motion. Open:
   4ch.6, scored on outdoor footage with the hull still.
7. **Repetitive tiles** alias only past half a tile period per baseline; at
   the adaptive baseline's slow end (0.5 s at 2 cm/s) the travel is 1 cm, far
   below a tile. Not a risk at our speeds; no change.

## 4. The water test, written before the run (4ch.7)

- move_distance 0.5, 1, 2 m on surge + and -, sway + and -; truth from taped
  marks or the lane stripes.
- A square of 1 m legs with four 90 degree turns; an arc (move_arc).
- **Bar:** each leg REACHED within 5 % of truth; the square closes within 10 %
  of its perimeter on the flow path and on `/mongla/odom`; refused time under
  10 % of each leg.
- **Falsified by** a leg whose flow-path length and taped length differ by more
  than 5 % with the lever arm, the height source and the exposure all logged.
