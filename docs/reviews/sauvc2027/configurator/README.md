# Seven-thruster commissioning through the four-channel flasher

This proposal adds a vehicle commissioning manifest and bank workflow for seven physical thrusters while preserving the real four-channel flasher limit. It binds each labelled unit to its controller output, exact firmware/settings, and separate physical qualification evidence.

Canonical target: [`Compasless/srot-esc-configurator`](https://github.com/Compasless/srot-esc-configurator). Reviewed source: [`3c3f7bb84d706e8bf0c0262f920a25f94c00e15f`](https://github.com/Compasless/srot-esc-configurator/tree/3c3f7bb84d706e8bf0c0262f920a25f94c00e15f), audited on 30 November 2026. This is a **transferable documentation proposal**, not a runtime patch, an installed configuration, or evidence of hardware readiness.

## Why the proposal is in Mongla

Actual attempts to create a review branch and issue in the canonical repository were rejected with **`403 Resource not accessible by integration`**. The user explicitly authorized placing work that cannot be submitted to a target repository in Mongla for later transfer. This separate Mongla review branch preserves a concrete, reviewable result without changing a main branch or bypassing access controls.

Tracked by [Mongla issue #511](https://github.com/fh1m/mongla_ws/issues/511). Related: [RPM direction provenance #509](https://github.com/fh1m/mongla_ws/issues/509), [ESC qualification #510](https://github.com/fh1m/mongla_ws/issues/510), and [commissioning manifest #511](https://github.com/fh1m/mongla_ws/issues/511).

## Review and transfer

Read [SAUVC_2027_VEHICLE_COMMISSIONING.md](SAUVC_2027_VEHICLE_COMMISSIONING.md) for the exact evidence, implementation slices and acceptance criteria. To transfer, create a review branch in the canonical repository at the reviewed SHA, copy this proposal under its documentation tree, reconcile any subsequent source changes, and open a PR. No source patch or flash action is embedded here.

The final hull contains **seven motors total, including both added roll thrusters**. Physical output mapping, motor polarity, pole count and force bounds still require verification. Do not substitute the old eight-motor default mixer or infer physical mapping from CAD ordering.

## Artifact provenance

| Item | Identity |
|---|---|
| Canonical reviewed source | `3c3f7bb84d706e8bf0c0262f920a25f94c00e15f` |
| Proposal document SHA-256 | `d1729c3594176a3920518fd541e25cf62db2bedd0330964dae641866a5ac2316` |
| Related Hengla baseline | `db3004740a2a509f9cf39f7a74219f4a6fff8eae` |
| Related ESC source baseline | `35ba14dc82552187a7e480828ea9adf29e3837b0` |
| Related configurator baseline | `3c3f7bb84d706e8bf0c0262f920a25f94c00e15f` |
| Physical flasher source baseline | `c30b843be4f7ffdf4eddaf360af30e1237712d01` |
| Configurator-pinned released ESC source | `b0de285effa00e2010c9559fe23ba9d9d3d453be` |
| Configurator-pinned release | `v0.4.0` |
| Released ESC archive SHA-256 | `8f833c0ee72594d5aca2d0d8c714133ce6c6150f1d408e1b766bdd135d517452` |

The released artifact source is distinct from the current reviewed ESC main SHA. A passing source test does not identify the binary installed in an ESC. Preserve the exact target HEX digest, layout/MCU/deadtime/PWM, settings bytes/readback and physical-unit identity when the procedure is implemented. [verification.json](verification.json) records commands, observed results, source identities, publication constraints and unperformed work.

## Verification boundary

`npm ci` and `npm run build` passed. `npm test` passed **seven test cases**, with checks covering the **1,008-target firmware catalog**. These simulate protocol, flash/readback and target validation. `npm run qa` failed before browser launch because the Playwright Chromium executable was absent; retrying with `SROT_BROWSER_PATH=/usr/bin/chromium` also failed because `/usr/lib/chromium/chromium` was absent. **Visual UI QA was not completed.**

No physical ESC flash, serial interface, motor energization, load-cell measurement, thermal run, external camera-trigger measurement or water test was performed by this review. Software integrity and simulated readback do not establish installed wiring, enclosed thermal behavior, loaded reversal or mission performance.
