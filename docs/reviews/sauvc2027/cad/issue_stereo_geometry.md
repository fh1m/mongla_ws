# [SAUVC 2027] Freeze a manufacturable, repeatable stereo housing and optical baseline

## Goal

Deliver the mechanical design and assembly evidence for the separate watertight aluminum enclosure holding the two DECXIN AR0234 front cameras. Freeze the optical baseline, rigid mount, port/window geometry, clear apertures, accessible wiring, and repeatable assembly so the calibrated stereo runtime has a stable physical rig. No exact lens, module outline, optical-centre geometry, or new stereo-port specification is established by the supplied STEP.

## Related implementation owners

- [#515 — three-camera capture and timing](https://github.com/fh1m/mongla_ws/issues/515) owns physical camera identity, device modes, trigger/exposure association, clocks, queues and timing validity.
- [#516 — calibrated stereo XYZ runtime](https://github.com/fh1m/mongla_ws/issues/516) owns the implemented ray/calibration model, stereo correspondence, metric observations, covariance and runtime calibration validity.
- [#521 — measured navigation actions](https://github.com/fh1m/mongla_ws/issues/521) owns approach/displacement actions and their observation, stopping and completion requirements.

This issue supplies a manufacturable rig and repeatability measurements to those owners. It does not duplicate their software acceptance criteria.

## Proposed first mechanical trial

- Adjustable optical-centre baseline **160–200 mm**, nominal **180 mm**. This is a provisional design to test, not an optimum calculated from an unknown lens.
- Nominally parallel optical axes on a common rigid mount; actual stereo extrinsics from calibration. Provide repeatable locating datums, positive anti-rotation features and accessible locking/fasteners. The trial rail must become a reproducibly locked assembly before its calibration is accepted.
- Model the new enclosure in the final assembly. Main end-envelope width is 150 mm; total width 319.513 mm includes the side roll thrusters. The latter is occupied hardware, not free mounting space. Check apertures, lens setback, all fasteners, port/mount stiffness, cable bends and service access, and optical occlusion/thruster wash at the actual mounting location.

## Quantitative decision rule

Use `B_min = Z_max² σ_d / (f_x σ_Z_target)` as a first-order random-error sizing rule for a validated rectified pinhole approximation. Use measured underwater `f_x`, image width, processed scale, and correspondence uncertainty. For an explicit refractive model, derive the triangulation Jacobian from the calibrated rays instead.

Illustration only: with `f_x=800 px` and `σ_d=0.5 px`, a 180 mm baseline gives random disparity-only range sigma 3.13 cm at 3 m and 8.68 cm at 5 m; 5 cm at 5 m would need 312.5 mm baseline before other errors. At 0.5 m, disparity is 288 px and ideal plane overlap about 77.5% for width 1280, so a largest supported disparity of 255 px would miss that near range. These values are not a claim about the purchased lens or achievable pool accuracy.

Calibration bias, wrong correspondences, refraction, extrinsic drift, timing and blur remain separate terms. Use the measured operating volume and uncertainty requirements from #516 and the approach envelope from #521 to choose the physical baseline and allowable assembly drift. The joint illustrative `f_x=800 px` / width `1280 px` scenario implies approximately 77.3° pinhole horizontal FOV; do not combine it with a native 1920-pixel image while retaining the same focal value.

## Mechanical design and validation

1. Measure both actual module and lens envelopes, mount holes, focus access, optical-centre estimates, connector dimensions and permitted cable bends. Obtain camera identity/mode/electrical facts through #515; the AR0234 sensor name does not specify a purchased module's mechanics or wiring.
2. Trial candidate baselines with the intended lenses and the #516 calibration workflow before final machining. Record the chosen baseline, adjustment/locking method, measured camera-to-mount transforms, dimensional tolerances and the reason for selecting it over the alternatives.
3. Produce a dimensioned enclosure/port drawing and BOM: material, window thickness and clear aperture, lens-to-inner-window setback, window normal, seals, locating surfaces, fasteners, penetrators and service access. Size the aperture from traced rays through the actual air/window/water geometry over the admitted FOV; a hole which clears the lens barrel can still vignette off-axis rays.
4. Place the housing and complete cable routes into the final vehicle assembly. Check the occupied roll-thruster envelope, duct and propeller clearance, view obstruction, installation/removal access and load paths. Update the whole-hull collision model and mass/trim inventory for the added enclosure.
5. Define the operating-depth and pressure/temperature/load envelope with the builders. Check the window, housing and mount against it using appropriate mechanical calculations and a controlled qualification procedure. Measure leakage, permanent deformation and relative camera/port movement; geometric enclosure thickness alone does not establish a pressure rating.
6. Document an assembly/reseal procedure with datums and fastener settings. Measure before/after relative camera pose and independently checked target geometry across repeated opening/resealing and qualified pressure/thermal cycles. Use #516's calibration error allocation to set allowable drift; require recalibration when that limit is exceeded. Preserve access to the trigger/exposure-feedback wiring required by #515 without disturbing the calibrated mount.

### Timing implication for the mechanical design

For illustration, at the **principal point** with `f_x=800 px`, angular speed `20°/s`, transverse velocity `0.5 m/s` and range `1 m`, the centre-image planning approximation gives about 679 px/s. A 0.25 px temporal allowance then corresponds to approximately **368 μs** exposure-midpoint mismatch, and a 1 px blur allowance to **1.47 ms** exposure. These are centre-image approximations, **not a bound over the full image**: actual admission requires the full calibrated projection Jacobian over the target ROI, including off-axis rotational/axial-motion terms and the chosen refractive ray model. #515 owns timing verification, and #516 owns projection validity. Here the mechanical consequence is to provide rigid optical alignment, appropriate unobstructed illumination/view geometry and serviceable synchronization wiring; this issue does not claim those timing values are achieved.

## Acceptance criteria

- [ ] Actual module/lens/connector measurements and a dimensioned manufacturable housing/mount/port drawing with BOM are attached.
- [ ] Optical-centre baseline and locking/locating method are selected from documented trials using #516's range/overlap requirements; dimensions and allowable drift are explicit.
- [ ] Window thickness/material, clear apertures, lens setback and port normals are recorded; ray/FOV clearance covers the admitted underwater field.
- [ ] Final assembly CAD includes the enclosure and routed cables, with no interference against occupied roll-thruster/duct hardware and with verified installation, focus, connector and reseal access.
- [ ] The pressure/load qualification envelope and procedure are defined; recorded checks cover leakage, deformation and relative optical movement.
- [ ] Repeated assembly/reseal measurements meet the agreed extrinsic repeatability budget, or trigger a documented recalibration requirement; the frozen assembly revision is supplied to #516.
- [ ] Added mass/trim and complete-hull geometry are handed to vehicle control and #521; synchronization wiring/access is handed to #515.

## Primary research and reproducible planning

- [Calibmar](https://github.com/MDSKiel/calibmar) and [the 9 Nov 2026 refractive-housing calibration paper](https://link.springer.com/article/10.1007/s10044-026-01803-y).
- [Pinax flat-pane refraction model](https://www.sciencedirect.com/science/article/pii/S0029801817300434), subject to its assumptions.
- [OpenCV calibration and stereo geometry](https://docs.opencv.org/4.x/d9/d0c/group__calib3d.html).
- `stereo_budget.py`, `stereo_budget.csv`, and `stereo_budget_parameters.json` reproduce the illustrative calculations with explicit parameters.

Completion means the team has a manufacturable, repeatably assembled camera housing with recorded geometry and qualification evidence for its stated operating envelope. Runtime capture/timing, calibrated XYZ output and navigation actions remain owned by #515, #516 and #521 respectively.
