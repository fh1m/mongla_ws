# [Pre-water-test] Verify and correct two transverse propeller/duct misalignments in final Mongla CAD

Published tracking issue: [fh1m/mongla_ws #507](https://github.com/fh1m/mongla_ws/issues/507).

## Why this needs attention now

The final uploaded `Mongla(3).step` has **positive solid intersection between each transverse propeller and its duct at sampled rotation angles**. One pair already intersects in the exported orientation. This is CAD evidence; it does not establish that the fabricated parts have the same offsets. Check the built assemblies before powered rotation or water testing.

The two added side roll thrusters are included in this analysis and did **not** show this problem at the four sampled angles.

## Reproducible evidence

- Input SHA-256: `8ca3353b13bc8c8e222f825bc54e07870ecb40ce0f708237940b1337530275b0`.
- STEP export timestamp: `2026-11-30T14:51:34Z`; AP242; millimetres.
- Part identifiers are the stable assembly traversal IDs in the attached inventory, with XCAF instance paths retained in `cad_inventory.json`.
- Bores: exact cylindrical BRep surfaces of radius **39.0 mm**.
- Propeller tip cylinder surfaces: radius **38.1 mm** about their shaft lines.
- Coaxial nominal radial margin: **0.9 mm**, before shaft runout, deflection, machining/printing tolerance, swelling, or debris allowance.

| CAD pair | Motor axis `(Y,Z)` mm | Duct axis `(Y,Z)` mm | Axis offset | Swept radial margin `39−38.1−offset` |
|---|---|---|---:|---:|
| `part_53` motor / `part_58` propeller / `part_29` duct, positive CAD Z | `(20.607178,181.180307)` | `(21.667838,177.821592)` | 3.522211 mm | **−2.622211 mm** |
| `part_07` motor / `part_70` propeller / `part_45` duct, negative CAD Z | `(20.607178,−171.877454)` | `(21.667838,−172.178408)` | 1.102531 mm | **−0.202531 mm** |

The swept radial margin is an envelope calculation. The following results are a separate **exact solid Boolean intersection** check, performed on rotated propeller BReps against the stationary duct:

| Pair | Exported 0° | 90° | 180° | 270° |
|---|---:|---:|---:|---:|
| `part_58 ∩ part_29` | 6.793339 mm³ | 33.674080 mm³ | 35.154700 mm³ | 11.177646 mm³ |
| `part_70 ∩ part_45` | below reporting threshold | 1.643604 mm³ | 1.656902 mm³ | below reporting threshold |

Both input shapes and all resulting intersections pass Open Cascade validity checks. Reversing Boolean operand order at 0° and 90° with `1e−7 mm` fuzzy tolerance reproduces the same volumes. For the second pair, the approximately `±0.00085 mm³` tangency/sliver results at 0°/270° are deliberately treated as below a **0.01 mm³ reporting threshold**, not as reliable contact evidence.

These results do **not** depend on the `0.75 mm` rendering tessellation. Five other propeller/duct pairings had zero intersection at the same four sampled angles; that is a limited sampled check, not a full as-built clearance certificate.

## Proposed correction / investigation

1. Identify the physical motor/duct assemblies using the inventory and the diagram; do not use these CAD IDs as ESC channel numbers.
2. Measure shaft-to-bore concentricity and propeller maximum swept diameter in the built parts. Record a full unpowered 360° rotation clearance check and shaft runout. Check the actual custom propeller dimensions; the `T200` CAD name does not prove a commercial T200 rotor is fitted.
3. If the built axes match the export, align the motor mount to the duct axis or revise the mount/duct geometry with a stated minimum running clearance. Do not treat simply reducing software output as a clearance fix.
4. Update the final CAD mate transforms and regenerate the action-line/allocator geometry. Moving a motor changes the force lever arm; record the revised CAD hash and physical channel mapping together.
5. Repeat the exact CAD check and bench inspection before powered wet testing.

## Acceptance criteria

- [ ] Actual motor, propeller, and duct dimensions and shaft offsets recorded for all seven assemblies.
- [ ] Required minimum radial clearance defined from manufacturing tolerance, runout, deformation, and intended operation; not copied from the nominal `0.9 mm` CAD gap without evaluation.
- [ ] Full unpowered rotation shows no contact on the two affected built assemblies.
- [ ] Updated CAD has no propeller/duct positive intersection over a sufficiently dense full-turn sweep, with a clearance calculation that includes the chosen tolerance budget.
- [ ] Revised propeller centreline geometry, signs, and ESC mapping reconciled with Mongla/Srot allocation configuration.
- [ ] Low-power water test logs current, vibration, and RPM/available telemetry for each independently exercised thruster.

## Artifacts

`cad_inventory.json`, `propeller_clearance.json`, `check_propeller_clearance.py`, `clearance_validation.log`, and `transverse_propeller_clearance.png` contain the measurements, reproduction procedure, and diagram. No fabrication file or runtime configuration was changed by this audit.
