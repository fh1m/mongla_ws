# Final Mongla CAD: geometry, actuation authority, and stereo housing decision

Audit date: 2026-11-30. Competition target: **SAUVC 2027**. Build reference: the user-supplied final `Mongla(3).step`, including the two side roll thrusters. This is a measured engineering review and a proposed validation plan; the generated allocation data is **not a deployable vehicle configuration**.

Related submitted work: [CAD clearance issue #507](https://github.com/fh1m/mongla_ws/issues/507), [recovered host PR #508](https://github.com/fh1m/mongla_ws/pull/508), [Srot/Hengla handoff PR #512](https://github.com/fh1m/mongla_ws/pull/512), [ESC qualification PR #513](https://github.com/fh1m/mongla_ws/pull/513), and [configurator commissioning PR #514](https://github.com/fh1m/mongla_ws/pull/514). The hardware-chain handoffs are submitted in Mongla because canonical repository writes were denied. The new related findings are RPM-direction uncertainty [#509](https://github.com/fh1m/mongla_ws/issues/509), custom-thruster qualification [#510](https://github.com/fh1m/mongla_ws/issues/510), and seven-thruster commissioning provenance [#511](https://github.com/fh1m/mongla_ws/issues/511). None establishes a qualified physical vehicle.

## Findings that affect the upcoming water test

1. **Both transverse propeller assemblies need a clearance check.** Their shaft lines are offset from the duct bore lines. Exact solid intersections confirm collision in the supplied CAD: one pair intersects in the exported orientation, and the other intersects when rotated. Tracking: [mongla_ws issue #507](https://github.com/fh1m/mongla_ws/issues/507); see [the full finding](issue_propeller_interference.md) and [the measured diagram](transverse_propeller_clearance.png). This finding does not establish that the manufactured parts have the same misalignment.
2. **The final assembly contains seven motor/propeller pairs, including the two side roll thrusters.** The geometry has one long-axis thruster, two transverse thrusters, and four perpendicular thrusters. A generic eight-thruster, four-horizontal/four-vertical mixer does not describe these action lines. ESC channel assignment and polarity remain unverified.
3. **The ideal seven-thruster allocation has rank six.** This is useful geometric evidence, not a stability or force-authority certificate. Failure of the sole long-axis thruster or either transverse thruster reduces the direct allocation rank to five. A single failure among the four perpendicular thrusters preserves algebraic rank six, with reduced and unmeasured bounded authority.
4. **Start the stereo mechanical trade study with an adjustable 160–200 mm optical-centre baseline, nominally 180 mm.** This is a provisional engineering choice for validation, not a dimension inferred from the unknown DECXIN lenses. Finalize it from underwater calibration, required near/far ranges, actual image modes, matching uncertainty, housing clear aperture, and measured compute/USB load. The 319.5 mm overall CAD width is occupied by side hardware; it is not a 319.5 mm camera mounting bay.
5. **A downward monocular camera does not independently measure travelled metres.** Flow needs camera geometry, exposure time, rotational compensation, and an observable scale such as height above the local floor or a visual-inertial estimate. Pressure depth alone is not floor altitude.

## 1. Provenance, method, and coverage

| Item | Result |
|---|---|
| Input | `Mongla(3).step` |
| SHA-256 | `8ca3353b13bc8c8e222f825bc54e07870ecb40ce0f708237940b1337530275b0` |
| Export time | `2026-11-30T14:51:34Z` |
| STEP schema | AP242 Managed Model Based 3D Engineering, edition 2 |
| Exporter | Onshape by PTC, 1.224; ST-Developer v20 |
| Length unit | Millimetres, verified from STEP units |
| Roots / leaf instances / unique definitions | 1 / 72 / 59 |
| Solids | 72; one per leaf instance |
| Motors / propeller-labelled solids | 7 / 7 |
| Geometric render | 484,429 tessellated triangles; 0.75 mm tessellation tolerance |

`extract_step.py` traverses the XCAF assembly hierarchy, composes instance transforms, retains source labels/instance paths, extracts analytic cylindrical surfaces, and computes optimal BRep bounds without tessellation inflation. It compares the union of leaf bounds with the root assembly bounds to check placement consistency. `check_propeller_clearance.py` uses **exact solids**, independently of render tessellation. Numerical digits describe the CAD export, not machining accuracy.

The same SHA-256 was found in the earlier extraction. The current attachment was nevertheless re-extracted, and the geometry calculations were rerun against it. This avoids treating a filename change as a geometry revision.

The inventory covers every leaf solid and its bounding box, geometric volume/centroid, and cylindrical surfaces. It does not perform a complete tolerance analysis, finite-element stress analysis, pressure-vessel certification, wiring review, exhaustive all-pairs collision analysis, or fluid simulation. Propeller clearance is checked for seven identified rotor/duct pairings at four angles; zero intersection at those angles is not a continuous full-turn or as-built clearance proof.

## 2. Measured dimensions and layout

All axes below are the original **CAD X, Y, Z**. The file alone does not establish physical forward, port/starboard, up/down, motor polarity, or ROS frame conventions.

| Measurement | CAD result |
|---|---:|
| Overall X extent | **319.513 mm** |
| Overall Y extent | **171.092 mm** |
| Overall Z extent / long dimension | **702.000 mm** |
| X bounds | −179.634 to +139.878 mm |
| Y bounds | −74.424 to +96.668 mm |
| Z bounds | −347.178 to +354.822 mm |
| Main end plate geometric envelope | 150 × 150 mm |
| Central `part_50`, named `Part 21`, envelope | 119 × 119 × 248 mm |
| Two long-end shell envelopes, `part_42/43` | 150 × 150 × 220 mm each |
| Side Y-axis thrust-line separation in X | **231.513 mm** |
| End Y-axis thrust-line separation in Z | **519.000 mm** |
| Transverse X-axis thrust-line separation in Z | **353.058 mm** |

The construction datum used for lever arms is the midpoint between the bounding-box centres of `part_18` and `part_30`:

`O_CAD = (−19.6931064, +21.6678383, +4.8215916) mm`.

It is a reproducible reference, **not the centre of gravity or buoyancy**. Moving the moment reference changes the numerical torque rows; it does not change the physical wrench or full allocation rank when transformed consistently.

The side pair is close to symmetric but is not exactly mirrored. Its axis midpoint is −0.185 mm from the construction X centre, and the two axes differ by 0.839 mm in Z. Preserve measured coordinates rather than rounding them to a visually convenient layout. The two transverse shafts share a Y offset of −1.061 mm from the construction datum. Correcting the identified shaft/duct errors will change some of these dimensions and requires a new geometry hash.

![Final CAD and motor locations](cad_overview.png)

The product names `A2212` and `T200-THRUSTER-R1 v1` identify imported CAD definitions. They do not establish the actual motor winding, propeller material, thrust, motor constants, or commercial thruster performance. In particular, do not import a Blue Robotics T200 thrust curve for the user's custom manufactured thruster merely because a propeller solid has that name.

## 3. Confirmed CAD propeller interference

The exact bore radius is 39.0 mm and the propeller tip radius is 38.1 mm, giving 0.9 mm nominal radial margin only when concentric. The transverse offsets are 3.522211 mm and 1.102531 mm. Their full swept-circle margins are therefore −2.622211 mm and −0.202531 mm.

| Assembly | Evidence from actual solid intersection |
|---|---|
| Motor `part_53`, propeller `part_58`, duct `part_29` | 6.793 mm³ overlap at the exported orientation; 33.674, 35.155, and 11.178 mm³ at 90°, 180°, 270° |
| Motor `part_07`, propeller `part_70`, duct `part_45` | 1.644 and 1.657 mm³ at 90° and 180°; exported/270° tiny slivers are below the 0.01 mm³ reporting threshold |

Both inputs and intersection results pass BRep validity checks. Swapping the Boolean operands with a `1e−7 mm` fuzzy tolerance reproduces the 0°/90° results. Five other rotor/duct pairs have zero intersection at the same four sampled orientations.

This is enough evidence to request as-built concentricity, runout, and unpowered full-rotation inspection before powering these assemblies. It is not enough to prescribe a final clearance without knowing materials, production tolerance, shaft support, thermal/wet deformation, and actual rotor diameter. Resolve the motor/duct mate or the fabricated mount, then remeasure geometry before updating allocation.

![Transverse rotor and duct clearance](transverse_propeller_clearance.png)

## 4. Seven-thruster allocation derived from geometry

For force magnitude `f_i` in newtons, direction `u_i`, and position `r_i` in metres from a common origin, the ideal column is:

`B_i = [u_i; r_i × u_i]`, with `τ = B f`.

The selected axis point is the point on the **infinite thrust line nearest the construction datum**. A point can be shifted along the thrust line without changing its force moment. In particular, a zero lever arm for the long-axis thruster means its line crosses the datum, not that its motor sits at the vehicle centre.

Positive forces below are arbitrary **CAD-positive** choices, not ESC command signs.

| Motor / propeller | Axis | `r_x` m | `r_y` m | `r_z` m | Moment coefficients `(Mx,My,Mz)` m |
|---|---|---:|---:|---:|---|
| `part_01 / part_37` | +Z | 0 | 0 | 0 | `(0,0,0)` |
| `part_03 / part_17` | +Y | 0 | 0 | −0.261500 | `(+0.261500,0,0)` |
| `part_04 / part_57` | +Y | −0.115941 | 0 | +0.000383 | `(−0.000383,0,−0.115941)` |
| `part_07 / part_70` | +X | 0 | −0.001061 | −0.176699 | `(0,−0.176699,+0.001061)` |
| `part_53 / part_58` | +X | 0 | −0.001061 | +0.176359 | `(0,+0.176359,+0.001061)` |
| `part_54 / part_08` | +Y | 0 | 0 | +0.257500 | `(−0.257500,0,0)` |
| `part_61 / part_60` | +Y | +0.115571 | 0 | +0.001222 | `(−0.001222,0,+0.115571)` |

This arrangement yields rank 6 and one nullspace dimension. If CAD Z is the physical longitudinal axis and CAD Y is vertical, the side pair supplies the expected roll couple about CAD Z; this does not decide the physical signs. Equal and opposite 1 N forces on the side pair produce approximately **0.231513 N·m** of that couple, plus a small cross-axis term from the 0.839 mm longitudinal mismatch. The end Y pair gives **0.519 N·m** per opposing 1 N pair; the transverse pair gives **0.353058 N·m** per opposing 1 N pair.

Force rows and torque rows have different units, so an unscaled matrix condition number is not a universal control-quality measure. With torque rows divided by a declared characteristic length of **0.25 m**, the singular values are approximately `[2.0000,1.4680,1.4142,1.0000,0.9986,0.6548]` and the condition number is **3.0543**. The scaling is an explicit comparison convention.

### Failures and bounded authority

| Removed motor | Remaining ideal rank | Consequence |
|---|---:|---|
| `part_01`, sole CAD-Z thrust | 5 | Loss of direct long-axis force authority |
| `part_07` or `part_53`, CAD-X pair | 5 | Cannot independently command transverse force and its associated yaw-like moment |
| Any one of `part_03/04/54/61`, CAD-Y group | 6 | Algebraic authority remains; available bounded wrench can be severely reduced |

`thruster_geometry.json` includes ideal linear-program bounds assuming every motor can deliver ±1 N. The pure-axis limits are approximately 1.998 N in CAD X, 3.988 N in Y, 1 N in Z, and 0.519/0.353/0.232 N·m about X/Y/Z. These are **normalized toy limits**, not predicted vehicle thrust. Real forward/reverse asymmetry, shared current limits, deadbands, temperature, voltage, thrust dynamics, flow interference, and buoyancy load must replace that assumption.

### Configuration contract to implement

Record a versioned geometry manifest containing the CAD hash, measured body-frame transform, force origin, seven active channel IDs, measured command signs, forward/reverse thrust maps, and per-channel limits. Set the unused eighth output to an explicit disabled state. Do not create a fictitious eighth thruster to fit a hardcoded message or mixer.

For a proper rotation `R` from CAD axes to body axes, a body origin at `o` in CAD metres, and the measured polarity sign `s_i`, use `r_body = R(p_CAD−o)` and `u_body = s_i R u_CAD`. Apply the corresponding wrench transform consistently to controller inputs and logged telemetry. Verify `R Rᵀ=I` and `det R=+1`; a reflected CAD view must not become a left-handed robot frame.

Allocate bounded forces by minimizing a weighted wrench residual plus actuator effort/change penalties, with explicit individual bounds, slew limits, current budget, and failed-channel constraints. Log both requested and achieved wrench and feed the difference into anti-windup. A pseudoinverse followed by independent clipping loses the optimizer's stated priority and can couple commanded axes unexpectedly. Model propeller reaction torque only after determining its sign and magnitude; it is omitted from this geometry-only matrix.

Acceptance: replay pure-axis wrenches and random feasible cases; verify channel-to-motor mapping unpowered and then one channel at a time in water; demonstrate saturation priority and each single-channel failure response. Re-run the matrix after the transverse mounting correction.

## 5. Stereo baseline and aluminum housing decision

The user specifies two DECXIN AR0234 USB global-shutter cameras and external Srot triggering. The sensor manufacturer's AR0234CS page establishes the sensor's 1920×1200 array and full-resolution 120 fps capability; it does **not** establish the DECXIN USB bridge modes, available raw/compressed outputs, trigger voltage, pulse constraints, or exposure timing. Those require the exact purchased module revision and on-device characterization.[S4]

The CAD has no unambiguous named DECXIN camera/lens pair or separately specified stereo enclosure. Generic parts cannot safely be identified as those components from shape alone. Camera baseline is the separation between optical projection centres, not PCB edges. No lens focal length, optical centre setback, port thickness, glass type, or clear aperture was supplied.

### Provisional mounting recommendation

Use a rigid, adjustable **160–200 mm** horizontal optical-centre baseline, with **180 mm** as the first test position. Keep the two camera planes and optical axes nominally parallel; recover their actual relation by calibration. An adjustable rail before machining the final housing lets the team test near-field overlap, far-field error, and visibility without committing to a false optimum. Moving a camera after calibration invalidates the recorded extrinsics.

The main end geometry is only 150 mm across. A 180 mm baseline necessarily extends the camera centres beyond that span, before adding module width, wall thickness, fasteners, cable bend radii, and aperture margin. The whole vehicle's 319.5 mm width is created by the side roll hardware and does not prove clearance at the intended mounting location. Place the candidate housing into a new assembly model and check the full assembly and FOV against every thruster duct and expected cable route.

If a constrained housing forces a smaller baseline, retain it only if the measured range/uncertainty envelope meets mission needs. A larger baseline can improve distant triangulation but worsens near occlusion and required disparity search. It cannot recover contrast lost to turbidity or guarantee a usable far detection range.

### Parametric depth budget

For a validated rectified pinhole approximation, `Z = f_x B / d`. First-order random disparity error gives `σ_Z ≈ Z² σ_d/(f_x B)`. These equations use focal length in **pixels at the processed image scale**. For appreciable refraction, use the calibrated ray model and triangulation Jacobian instead of assuming one global focal length describes every scene depth.[S5,S6]

For illustration only: `f_x=800 px`, width `1280 px`, and `σ_d=0.5 px`. These are a **joint processed-image scenario**, implying a pinhole horizontal field of approximately 77.3°; they are not the AR0234 native-array calibration. Do not replace 1280 with 1920 while retaining the same focal value and claim the same validated underwater field. Resizing, cropping, rectification, and the valid ray/ROI mask must stay consistent:

| Baseline | Disparity at 0.5 m | Random `σ_Z` at 3 m | At 5 m | At 8 m | Ideal central-plane overlap at 0.5 m |
|---|---:|---:|---:|---:|---:|
| 120 mm | 192 px | 4.69 cm | 13.02 cm | 33.33 cm | 85.0% |
| 150 mm | 240 px | 3.75 cm | 10.42 cm | 26.67 cm | 81.25% |
| **180 mm** | **288 px** | **3.13 cm** | **8.68 cm** | **22.22 cm** | **77.5%** |
| 200 mm | 320 px | 2.81 cm | 7.81 cm | 20.00 cm | 75.0% |
| 240 mm | 384 px | 2.34 cm | 6.51 cm | 16.67 cm | 70.0% |

These numbers exclude calibration bias, baseline error, timing mismatch, blur, incorrect matches, refraction residuals, and scene visibility. They must not be reported as expected accuracy of the purchased cameras. For example, a 5 cm random range standard deviation at 5 m under these assumptions requires **312.5 mm baseline**, before other errors; a 10 cm target requires **156.25 mm**. This explains why “exact distance at any range” is not a physically defensible claim.

The ideal overlap fraction used here is `max(0,1−f_x B/(N_x Z))`, for two parallel identical pinhole views of a frontoparallel plane. It is not a guarantee that an occluded or close three-dimensional target is visible to both cameras. A matcher whose largest supported disparity is 255 px would not cover the 180 mm / 0.5 m example; the disparity search and valid ROI must be designed together with baseline and near range. Downsampling reduces `f_x` and usually reduces depth information unless improved matching uncertainty compensates.

![Stereo baseline sensitivity](stereo_baseline_tradeoff.png)

### Refraction and port mechanics

Calibrate the actual cameras **inside the final assembled housing in water**, with the selected lens focus, resolution/crop, exposure behaviour, and port geometry. Reserve an independent measured target set at several mission ranges and image positions; do not judge range validity only by calibration reprojection residual.

Flat ports bend rays at air/glass/water interfaces. The 2026 Calibmar paper explicitly examines error when such refraction is absorbed into ordinary lens distortion; its open-source tool estimates camera, stereo, and housing parameters.[S6] Pinax is another primary approach for efficient flat-pane correction under its stated geometry assumptions.[S7] Test the conventional underwater calibration first, then use explicit refractive modelling when residuals change materially with scene depth or field angle. Calibmar parameters are not a drop-in replacement for ordinary ROS `CameraInfo`; a compatible rectification/ray adapter is required.

Measure lens-to-window distance and port normal rather than assuming a convenient universal distance. For a common flat pane, a simple aperture planning bound is `half_width ≥ B/2 + a tan θ_air + t tan θ_glass + alignment_margin`, where `a` is optical-centre-to-inner-window distance and `t` glass thickness. Use ray tracing for the actual lens/FOV and geometry. Put optical surfaces close enough to avoid vignetting while retaining mechanical clearance and serviceability; no defensible universal millimetre setback follows from this STEP.

The stereo housing design must also retain optical alignment under depth pressure and handling. Port deflection, mount flex, cable load, and temperature can shift extrinsics. A printed bracket which looks rigid in CAD is not a measured stiffness specification. Record a calibration fingerprint and repeat the independent distance checks after resealing, transport, or impact.

### Timing, blur, and motion budget

Global shutter removes row-by-row capture skew inside each exposure; it does not synchronize two cameras by itself. Timestamp the **exposure midpoint** in a common clock, with uncertainty, and pair frames by a verified trigger association. An edge timestamp or USB arrival timestamp alone is not exposure time. Exposure-duration mismatch produces different midpoints even with simultaneous exposure starts.

At image centre, a useful conservative planning estimate is `image_speed ≈ f_x(|ω|+|v_perp|/Z)` pixels/s. Timing mismatch contributes roughly `image_speed × |Δt|`; exposure duration contributes motion blur of the same scale. In the hypothetical `f_x=800 px`, `ω=20°/s`, `v_perp=0.5 m/s` case at 1 m, image speed is about **679 px/s**. A 0.25 px temporal error budget requires midpoint mismatch below **368 μs**, and a 1 px blur budget limits exposure to about **1.47 ms**. These are engineering examples, not measured Srot jitter or guaranteed camera limits.

This principal-point approximation is not a full-image upper bound. Actual pair/blur admission must use the full calibrated projection Jacobian over the target ROI, including off-axis rotation, axial translation and the fitted refractive model. Capture/timing implementation is tracked in [#515](https://github.com/fh1m/mongla_ws/issues/515), calibrated XYZ in [#516](https://github.com/fh1m/mongla_ws/issues/516), and navigation actions in [#521](https://github.com/fh1m/mongla_ws/issues/521); the [separate housing decision](issue_stereo_geometry.md) owns manufacturable geometry and assembly repeatability.

Reject stereo pairs whose measured or bounded timing uncertainty violates the active motion budget. Motion-aware exposure/rate requests from Kutum may improve quality, but firmware must enforce legal camera timing limits and report the applied settings, start sequence, dropped triggers, overflow, and clock uncertainty. During low light, allow the guidance controller to reduce speed instead of silently accepting increasingly blurred, stale depth.

## 6. Downward flow and target approach as measurable navigation

For a locally planar floor, known altitude `h`, and rotation-compensated small image displacement, the approximate translation magnitude is `Δs ≈ h Δp/f`. Signed components depend on the calibrated camera-to-body transform. Its uncertainty grows with altitude uncertainty, optical flow error, and calibration error. On a sloped floor or under roll/pitch, use the plane normal and full projection rather than a scalar flat-floor approximation.

The untriggered GXVISION S1MO3 downward camera needs its own exposure-time estimate and clock association. It cannot be assigned the stereo trigger ID. Use IMU samples interpolated at that exposure time to remove rotational flow, and publish texture/inlier count, flow residual, height/scale source, time uncertainty, covariance, and validity. Integrate with a state estimator and reset/relocalization policy; do not silently sum flow pixels into a permanent distance estimate. Stationary water reflections, suspended particles, and changing floor visibility require validity gates.

For a locked target, distinguish class confidence, association confidence, stereo correspondence confidence, and geometric range covariance. Do not pair bounding-box centres between cameras and label the resulting disparity as a 3D target centre without confirming corresponding physical features. Use a mask/ROI with valid disparity, robust inlier statistics, and explicit nearest-surface versus object-centre semantics. Carry the target observation time into tracking and predict to the control time using the state estimator.

Approach behaviour should choose speed from measured range uncertainty and delay as well as target distance. One useful acceptance inequality is `clearance ≥ v L + v²/(2 a_brake) + k σ_range + margin`, where latency `L` and achievable braking deceleration `a_brake` are measured under the current thrust/voltage constraints. This is a local stopping-distance budget, not a universal collision proof. If range becomes stale or invalid, the mission must move to a defined hold/reacquire/abort mode instead of continuing the last approach command indefinitely.

## 7. Dynamics, identification, and what CAD cannot prove

Fossen's marine model provides the appropriate six-DOF structure: `M ν̇ + C(ν)ν + D(ν)ν + g(η) = τ`, with kinematics `η̇=J(η)ν`; added mass and relative water velocity belong in the model.[S1] The handbook repository, MSS, and Python Vehicle Simulator offer reference models and numerical implementations.[S2,S3] Their vehicle coefficients are not Mongla measurements.

Use the extracted actuation geometry within that structure, then identify the missing physical quantities:

- **Mass / centre of gravity / inertia:** weigh the complete assembled vehicle and measure component masses/locations or use a valid mass-property assembly. The sum of CAD geometric volumes is not dry mass. Flooded ducts and hollow housings make a solid-volume sum unsuitable for displacement.
- **Buoyancy / centre of buoyancy / trim:** determine which volumes are sealed and flooded, measure in-water apparent weight and equilibrium attitude, and document ballast/foam. Restoring roll authority depends on CG/CB separation and inertia; the new roll motors do not prove passive stability.
- **Thrust maps:** measure forward and reverse force versus command, voltage, and relevant operating conditions for every custom thruster; include neutral deadband, direction-change delay, current, and repeatability. Fit monotone maps with validated limits rather than treating command percentage as newtons.
- **Plant response:** use logged, bounded single-axis excitations and coast-down tests to estimate damping and effective inertia at the intended speed/depth range. Fit a simple identifiable model first, retain parameter uncertainty, and validate on held-out sequences.
- **Actuator and perception delay:** measure command-to-force and exposure-to-control delay distributions. Use the long tail under shared USB/CPU load; a nominal loop frequency does not measure end-to-end delay.
- **Robust verification:** simulate identified parameter intervals, voltage drop, saturation, one-thruster loss, dropped frames, out-of-order timestamps, stale targets, and scale loss. Separate those outcomes from hardware-in-the-loop and real water evidence.

There is no mathematically justified claim of stable operation from a CAD allocation rank alone. A local controller proof or robustness argument requires a stated plant model, identified parameters/bounds, valid state estimates, sampling/delay assumptions, and the allocator constraints. Keep those assumptions visible next to test results.

## 8. Reproduction and artifacts

The extraction requires Python, CadQuery/OCP, NumPy, SciPy, and Matplotlib. Run from this directory (the source STEP may be stored elsewhere; pass its actual path):

```bash
python extract_step.py 'Mongla(3).step' --out .
python derive_geometry.py --directory .
python check_propeller_clearance.py 'Mongla(3).step' --directory .
python stereo_budget.py --out . --f-px 800 --width-px 1280 --sigma-d-px 0.5
python render_geometry.py
python render_clearance.py
```

All scripts are offline analysis tools; none communicates with an ESC, changes firmware, enables a trigger, or arms a vehicle. `cad_inventory.json` and `cad_parts.csv` retain per-part evidence; `thruster_geometry.json` and `thruster_action_lines.csv` retain the model; `propeller_clearance.json` contains exact Boolean evidence; `stereo_budget.csv` and its parameter JSON distinguish hypothetical optical inputs from CAD measurements. Rendering uses actual STEP tessellation and analytic dimensions, not generated imagery.

The intermediate `cad_mesh.npz` is intentionally omitted from this submission. Running the extraction command recreates it for either rendering script; the three final PNG figures are included.

## Primary references

- **[S1]** Thor I. Fossen, [Marine Craft Model](https://www.fossen.biz/html/marineCraftModel.html). Equations and frame/model conventions; inspected 2026-11-30.
- **[S2]** [FossenHandbook](https://github.com/cybergalactic/FossenHandbook), primary author repository. The supplied user link was normalized to this canonical URL; inspected 2026-11-30.
- **[S3]** [Marine Systems Simulator](https://www.fossen.biz/MSS/), [MSS repository](https://github.com/cybergalactic/MSS), and [Python Vehicle Simulator](https://github.com/cybergalactic/PythonVehicleSimulator). Reference implementation candidates, not validated Mongla models.
- **[S4]** onsemi, [AR0234CS product overview](https://www.onsemi.com/parametrics/AR0234CS/create-overview-pdf). Sensor capabilities; not DECXIN module electrical or USB specifications.
- **[S5]** OpenCV, [Camera Calibration and 3D Reconstruction](https://docs.opencv.org/4.x/d9/d0c/group__calib3d.html). Pinhole intrinsics, rectification, and reconstruction conventions.
- **[S6]** Seegräber et al., [Calibration of refractive housings for underwater vision](https://link.springer.com/article/10.1007/s10044-026-01803-y), published **9 November 2026**, DOI `10.1007/s10044-026-01803-y`; [Calibmar source](https://github.com/MDSKiel/calibmar) and [documentation](https://mdskiel.github.io/calibmar_documentation/). The 2025 precursor is [A Calibration Tool for Refractive Underwater Vision](https://openaccess.thecvf.com/content/ICCV2025W/CVAUI%20%26%20AAMVEM/html/Seegraber_A_Calibration_Tool_for_Refractive_Underwater_Vision_ICCVW_2025_paper.html).
- **[S7]** Łuczyński et al., [The Pinax-model for accurate and efficient refraction correction of underwater cameras in flat-pane housings](https://www.sciencedirect.com/science/article/pii/S0029801817300434), DOI `10.1016/j.oceaneng.2017.01.029`.

## Explicit remaining limits

Physical forward/up and channel signs; exact DECXIN/GXVISION module revisions; lenses, mode tables, trigger electrical limits, and actual exposure feedback; the new stereo enclosure; material properties and sealed volumes; as-built shaft alignment; full propeller clearance under load; thrust/dynamics calibration; real camera and water data; and the official SAUVC 2027 rulebook are not established by this CAD sub-audit. Repository and competition-rule reviews are separate workstreams. No dimensions here supersede the builders' measured hardware.
