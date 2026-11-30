# Offline fault reproducers

These are negative evidence probes: successful execution means the documented defect was reproduced. They do not assert safe firmware behavior or measure real hardware timing.

Prepare two local checkouts: authoritative main at `db3004740a2a509f9cf39f7a74219f4a6fff8eae`, and the same base with the exact recovered64-file patch from MonglaPR512 applied (tree `de061a532ff6f81719537b8e92acb2fe0153ec9d`). The recovered tree supplies the explicit host-only Arduino/FreeRTOS shim. Then run:

```sh
python3 run_frozen_output.py --main /path/to/main --recovered /path/to/recovered
python3 run_calibration_lock.py --main /path/to/main --recovered /path/to/recovered
```

The first probe includes the complete production output-task translation unit and mocks its external I/O. It stops the control producer or makes the thruster mutex unavailable, changes authoritative arm state at 250 simulated milliseconds, and records the commands sent through5000 simulated milliseconds. It does not model a complete RTOS, the Pico, ESC electronics or physical motor response.

The second extracts the exact production `LoopIn` and `readInputs()` code, compiles it with the actual mixer/thrust-trim modules, and injects a calibration mutex miss after one successful snapshot. It records the actual DShot band change under unchanged input.

The JSON evidence includes source and excerpt hashes, compile commands and results. No production firmware logic is rewritten in the fixtures. The clock advancement and mutex misses are explicit test assumptions. Compiled host executables are deliberately omitted from the publication package; regenerate them from these sources.
