# Seven-thruster vehicle commissioning and firmware provenance

Reviewed configurator: [`Compasless/srot-esc-configurator@3c3f7bb84d706e8bf0c0262f920a25f94c00e15f`](https://github.com/Compasless/srot-esc-configurator/tree/3c3f7bb84d706e8bf0c0262f920a25f94c00e15f). Reviewed flasher dependency: [`Compasless/srot-esc-flasher@c30b843be4f7ffdf4eddaf360af30e1237712d01`](https://github.com/Compasless/srot-esc-flasher/tree/c30b843be4f7ffdf4eddaf360af30e1237712d01). Date: 2026-11-30.

## Current implementation and the missing vehicle layer

The configurator deliberately supports one to four ESC channels per connected four-way interface. `src/app.js:6–8,119–122` stores four slots and rejects interface counts outside 1–4. The flasher actually has four outputs: `src/esp32_4way/Global.h:3` and `Global.cpp:4–7` map them to ESP32 GPIO16/17/18/19. **Do not change the UI count to seven or eight to represent this AUV.** Seven installed thrusters require labelled commissioning in multiple banks through the existing four-channel bench tool.

`src/app.js:197` currently exports `{channel, settings, exported_at}`. This does not preserve which physical hull thruster was on bench channel 1, what controller output it later occupies, which binary was programmed, or which thrust qualification applies. The needed addition is a vehicle commissioning manifest and bank workflow, not a new motor-control feature in the web app.

Existing flashing protections were inspected and should be preserved:

- `src/protocol.js` matches hardware layout, MCU signature and timing/deadtime tag; checks firmware SHA-256, Intel HEX structure/range, embedded identity, version, layout revision and fixed direction field.
- Flash preflight uses force and migration disabled; the flash operation performs readback verification.
- Settings edits normalize `MOTOR_DIRECTION=3`. Although `app.js:175` adds an explicit direction readback assertion, the pinned upstream `FourWay.writeSettings` already compares the complete settings bytes (`src/utils/FourWay.js:739–741,766–768` in the fetched dependency). It would be incorrect to report that only direction is verified.
- `upstream.lock.json` pins ESC Configurator source commit `21b407a3f30aaff1b079496f4d13d82544c667c4`, archive digest, firmware ZIP digest, firmware source commit `b0de285effa00e2010c9559fe23ba9d9d3d453be`, and release v0.4.0. Keep those distinctions visible in exported provenance.

No verified functional flashing defect was found in this focused review. The improvement below closes the physical-unit and release traceability gap.

## Proposed commissioning record

Use a versioned JSON schema with explicit incomplete/unverified states. A draft example deliberately leaves unknown physical mappings blank:

```json
{
  "schema": "mongla.thruster-commissioning/1",
  "vehicle_id": "REQUIRED",
  "cad_geometry_sha256": null,
  "configuration_generation": null,
  "configurator_commit": "3c3f7bb84d706e8bf0c0262f920a25f94c00e15f",
  "flasher_commit": "c30b843be4f7ffdf4eddaf360af30e1237712d01",
  "controller_output_slots": 8,
  "expected_installed_thrusters": 7,
  "units": [
    {
      "physical_label": null,
      "cad_occurrence": null,
      "bench_bank": null,
      "bench_channel": null,
      "controller_output": null,
      "enabled": true,
      "layout": null,
      "mcu_signature": null,
      "deadtime_code": null,
      "pwm_khz": null,
      "firmware_source_commit": null,
      "firmware_hex_sha256": null,
      "firmware_archive_sha256": null,
      "settings_readback_sha256": null,
      "settings": null,
      "motor_pole_pairs": null,
      "positive_force_verified": false,
      "qualification_artifact_sha256": null,
      "commissioning_state": "incomplete"
    }
  ],
  "disabled_controller_outputs": [],
  "assembly_verification": "pending"
}
```

Physical labels must be unique across all banks. Bench channels are scoped to a bank/session and are not globally unique. Controller outputs must be unique, in the controller's documented numbering convention, and account for all eight slots: seven enabled units plus one explicit disabled slot once the actual wiring has been verified. Do not populate guessed slot numbers from CAD order.

Separate a software readback state from physical qualification. `firmware_verified` means the supported write/readback checks completed; `positive_force_verified` and `qualification_artifact_sha256` require separate test evidence. Importing a JSON record must never turn an unverified motor into a qualified one or trigger hardware writes. Never store the phrase “water-tested” automatically after a successful flash.

## Workflow

1. Create a vehicle record with the final CAD hash and seven physical labels. Select the first bench bank and label each disconnected unit before connecting it to a flasher channel.
2. Read each channel independently. Preserve raw settings/identity and export a pre-change record. Reject incompatible targets using existing checks; never expose ignore-layout/force or automatic downgrade as a shortcut.
3. Program the matched target if required, read back, and attach artifact/settings hashes to that labelled unit. Retain failed/interrupted operations with their observed recovery state.
4. Disconnect and explicitly change banks. Clear channel selections and pending operations so bank A channel 1 cannot inherit bank B's record. Re-enumerate identities; do not infer identity from the connector position.
5. Join all seven units into the vehicle record. Record the verified controller-output mapping and the unused slot. Apply field updates to existing physical identities, never by a bare global `channel` number.
6. Complete external polarity, neutral/reversal, thrust/current/temperature and fault tests. Import signed or hashed results as evidence without energizing motors from the configurator.
7. Export the complete manifest, board parameters and exact firmware bundle for the vehicle release. Mongla and Hengla should check the profile/calibration hash and enabled mask when approving the corresponding autonomy profile.

The flasher is an off-vehicle bench tool; it is not a MAVLink participant. Keep live thrust tests in the explicitly controlled vehicle/bench procedure. There is no need to add a motor slider to the firmware web configurator.

## Focused dependency observations

The flasher's full-page receive fix is present: `4Way.cpp:284–300` requests up to 260 bytes into a 300-byte buffer for a 256-byte read with ACK/CRC, and guards short replies. Preserve immediate receive after transmit and the non-yielding bit-bang sampling rules. The interface mode starts as ARM and is corrected by `DeviceInitFlash` (`4Way.cpp:8–23,104–170`); keep protocol preflight requiring successful identity initialization before erase/write. This review did not fully validate every raw-flasher command sequence or malicious-client input path.

Bondor and the LoRa bridge at `srot-ground-station@444f29a87c4eaaa9370c56784e842e355421de2a` mirror command and movement constants in `bondor/src/shared/protocol.ts`. Add display support for profile identity, disabled outputs, RPM age/sign confidence and trigger/clock diagnostics when the firmware schema lands. Use the direct companion link for high-rate timing/vision, not the four-Hz LoRa slot. Bondor's bench wildcard of `FS_GCS_COMPID=0` must remain visibly distinguishable from the companion-specific flight configuration; saving it persistently affects later failsafe identity.

## Implementation acceptance

- Schema rejects duplicate physical labels/controller outputs, missing enabled units, unaccounted output slots, invalid channel/bank identities, inconsistent target identity, and unsupported schema versions.
- Read-only import is side-effect free. A stale or incomplete record cannot authorize flashing or declare qualification.
- Bank changes, USB disconnect, re-scan and partial failures invalidate stale pending selections. A new unit on the same bench channel receives a new identity association.
- Exports include exact source/artifact/settings identities, actual readback state and unresolved physical evidence. Test a two-bank seven-unit fixture with one unused controller slot and a partially failed bank.
- All existing target/layout/MCU/CRC/readback protections and the four-channel hardware bound remain enforced. Do not add force mode, ignore-layout, arbitrary firmware trust or motor energization.

## Verification performed

`npm ci`, `npm run build`, and `npm test` completed. Build checked the pinned archives and catalog of **1,008 firmware targets**. **Seven test cases passed**, including target checks, incompatible-target rejection before writes, simulated H/X flash/readback, USB write failure cleanup, and stock configurator flash/reflash coverage across the catalog.

`npm run qa` could not start because the Playwright browser binary was absent. A supported retry with `SROT_BROWSER_PATH=/usr/bin/chromium` also failed because the wrapper's `/usr/lib/chromium/chromium` executable is missing. No visual UI QA was completed. No physical serial interface, ESC flashing or motor test was performed.

The tests establish the covered software behavior only. They do not certify the attached flasher's electrical timing, each physical ESC layout, water-loaded reversal, or the installed vehicle mapping.
