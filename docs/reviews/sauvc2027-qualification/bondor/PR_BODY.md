## Why

Bondor can display a companion heartbeat as vehicle arm state, accept another client's command ACK, carry cached parameters across boards and continue an import after reconnect. Delayed callbacks from a retired link can stop its replacement heartbeat. On UDP, deliberately sharing an occupied port can steal the companion's telemetry. The bench-mode banner also incorrectly promises that reboot restores a parameter which the paired board saves immediately.

## Changes

- Scope decoded telemetry, addressed ACKs and async import/save work to the reviewed vehicle/session. Invalidate cached evidence when that session retires, and reject delayed import/save IPC in main.
- Retire old parser/link callbacks before close. Close a serial descriptor that finishes opening after cancellation without asserting DTR.
- Refuse an occupied UDP port and use an exclusive final bind; protect UDP callbacks/timers from retired sockets.
- Restore renderer connection state through a race-safe status snapshot. Track retained ACK/status evidence by sequence instead of capped array length.
- Correct bench persistence wording using the actual board setter; retain an explicit restore instruction.
- Add source-backed behavioral/integration tests, raw validation logs, source inventory and a bounded qualification report.

## Validation

`npm run typecheck`, `npm run build`, `npm test`, and `npm run rebuild` pass. The 15-case behavioral suite passes under Node 24.22.3 and Electron 33.4.11's Node 20.18.3 runtime. The same suite against unchanged baseline 444f29a fails 13 cases and passes 2. Two cases use real UDP sockets and actual MAVLink codecs; store/serial tests label their simulated boundaries. A compiled probe of the exact board parameter setter shows immediate wildcard persistence with a modeled successful Preferences backend.

## Qualification limits and issue ownership

No full graphical Electron run, physical USB/LoRa operation, installed-device identity, MCU/radio timing or vehicle test is claimed. The desktop native smoke was environment-blocked, and bridge Arduino framework mirrors returned HTTP 403. The single bridge target and pinned source are documented for compiler CI.

Addresses #5, #8, #10 and parts of #9/#13, and corrects the persistence premise in #1. Keep #1's motor-test cleanup, #9's heartbeat/UI lifetime and #13's auto-reconnect requirements open. Sensor freshness (#2), radio command expiry/priority (#7), gamepad fail-neutral (#12), durable/monotonic recording (#14), UDP auto-learn and other #15 items remain. A connection generation does not authenticate a physical board; legacy untargeted ACKs/save status remain ambiguous.

Evidence and reproduction: `docs/reviews/bondor-20261130/README.md`. Main, preload and renderer must be deployed from one build because internal IPC now carries provenance. No board firmware or MAVLink wire constants change.
