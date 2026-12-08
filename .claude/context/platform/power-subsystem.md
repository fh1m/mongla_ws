# SROT power subsystem — Hall switch and battery telemetry

The firmware team maintains
[Compasless/srot_power_subsystem](https://github.com/Compasless/srot_power_subsystem):
the ESP32-C3 power-distribution board that switches thruster power locally and
sends the thruster-pack voltage and kill indication to Hengla over ESP-NOW.
It is a separate repository from the SROT flight controller, Pico output
co-processor, Bondor and ESC tooling.

## Where it joins Mongla

```mermaid
flowchart LR
    Hall[A3144 Hall sensor] --> Power[ESP32-C3 power board]
    Pack[Thruster battery divider] --> Power
    Power -->|local GPIO3 enable| FET[MOSFET and thruster power]
    Power -->|ESP-NOW channel 1, 4 Hz| Hengla[SROT / Hengla]
    Hengla -->|USB MAVLink 2, 115200| Manager[auv_manager_node / SrotFC]
    Manager --> Battery["/mongla/thruster_pack"]
    Manager --> Safety["/mongla/safety"]
    Hengla -->|parallel USB or LoRa| Bondor[Bondor]
```

Only `auv_manager_node` reads the Hengla USB port. Mongla does not open the
C3's diagnostic USB port, run an ESP-NOW listener or move the switch into
mission logic. The local Hall/MOSFET cut does not depend on the companion
heartbeat. The existing >=1 Hz heartbeat requirement still applies to
Hengla's independent companion failsafe.

The power board is an alternative to the legacy AS5600 rotary `second-board`
sender. Use one sender at a time; the existing receiver does not select by
source MAC. The Pico and ESC tools keep their existing roles and links.

## Installed wiring and behavior

| Board label | GPIO | Signal |
|---|---|---|
| D0 | 2 | Analog thruster-battery divider, ADC1_CH2 |
| D1 | 3 | Active-HIGH MOSFET enable |
| D2 | 4 | Active-LOW A3144 output |

The bare A3144 is supplied at 5 V, but its open-collector output is pulled
to **3.3 V**, not 5 V. Fit and qualify a physical gate pulldown to hold the
MOSFET off while the MCU is resetting/unpowered. Board labels are not raw GPIO numbers.

Power starts OFF. A magnet must assert the Hall input continuously for
50 ms before enabling power; an absent sample cuts it on the next loop pass.
Voltage is sampled every 10 ms and averaged over 500 ms. Serial diagnostics
run at 115200 baud, 4 Hz, without waiting for a monitor. The installed
divider factor is **9.2346**, calibrated against a **14.34 V** meter reading;
it is not a new host multiplier or a universal value for all power modules.

## Existing protocol, existing ROS surfaces

The six-byte `espnow_proto.h` packet stays unchanged: magic 0x53, uint8 kill
code (0 live, 1 cut), little-endian float32 thruster-pack volts. Channel 1,
4 Hz, broadcast, no encryption or reception ACK. The Hall sender never
emits the old encoder-fault code 2.

Hengla receives the frame, applies `PM2_VMULT` and exports the existing
MAVLink messages. Mongla already consumes them:

| Input / surface | Existing interpretation |
|---|---|
| `BATTERY_STATUS`, id 0 | PM1, electronics pack |
| `BATTERY_STATUS`, id 1, `voltages[0]` in mV | PM2, thruster pack |
| `NAMED_VALUE_FLOAT` `KILL` | 0 live, 1 cut; cross-checked against instance-1 availability |
| `SrotFC.telemetry().thruster_voltage` | PM2 volts |
| `/mongla/thruster_pack` (`sensor_msgs/msg/BatteryState`) | PM2 voltage; NaN and `present=false` when unavailable |
| `/mongla/safety` (`MonglaSafety`) | Kill UNKNOWN=0, CLEAR=1, TRIPPED=2 |
| `/mongla/state.battery_voltage` | PM1, not PM2; its recorded message shape is unchanged |

Source: `fc/srot_telemetry.py`, `fc/srot_arming.py`,
`mongla_manager/node_setup.py` and `node_telemetry.py`. Keep
`srot_protocol.py` as the only companion copy of wire constants. No new ROS
message, parameter selector or motion controller is required by this board.

`SrotFC.check_thruster_power()` refuses known CUT and, by default, UNKNOWN.
The `allow_unknown_kill_switch` override is for deliberate bench use; the
new sender does not require it. Hengla's own kill indication does not gate
its arming, so this host gate and the physical cut have distinct owners.

## Freshness and invalid voltage

Hengla expires the ESP-NOW frame after 2000 ms. The host's
`get_batteries(max_age_s=5.0)` has a separate cache window: allow both timeouts
when testing sender loss. Do not call a cached last voltage a new reading.

Invalid ADC input causes the C3 to send 0 V while retaining its kill byte.
Hengla then marks PM2 unavailable, suppresses direct-USB battery instance 1
and `KILL`, and disables the low-voltage check for that absent measurement.
Voltage compensation keeps the value it had while armed and lets go of it
when disarmed (firmware from srot #143); before that it switched off in one
tick, a step in every thruster's duty. After cache expiry, Mongla reports the pack unavailable
and kill UNKNOWN. The physical switch still operates locally.

Bondor can consume the same MAVLink data through USB or the independent
LoRa bridge. The LoRa bridge emits a kill flag even without nonzero `aux_mv`;
a scalar `KILL=0` alone is never proof of live thruster power.

## Commissioning with Hengla

On Hengla select `PM2_SRC=2`, `ESPNOW_EN=0` (auto) or 1 (force on), and
initially `PM2_VMULT=1.0`. `ESPNOW_EN=-1` forces the radio off. A calibrated
standard 4S pack can use `MOT_BAT_V_MAX=16.8` if compensation is wanted and
qualified. Existing parameter units and tuning survive. Check the actual
low-battery threshold after installing/calibrating the new measurement.

With normal bring-up running and propulsion isolated:

```bash
ros2 topic echo /mongla/thruster_pack
ros2 topic echo /mongla/safety
```

Compare PM2 with a meter and the C3 serial reading; check both magnet states.
Stop only the power-board transmitter while keeping the companion heartbeat
running, then verify pack absence/kill UNKNOWN after receiver and host expiry.
Repeat with invalid voltage. Restoring a magnet restores physical power after
the enable delay; it is not a host arm/disarm command.

## Evidence and limits

The [firmware bench record](https://github.com/Compasless/srot_power_subsystem/blob/main/docs/VALIDATION.md)
records eight on-device logic tests, both Hall input levels, the operator's
operation check and the voltage calibration. Post-calibration serial samples
averaged **14.3476 V** against **14.34 V** (23 samples, 14.336–14.355 V).
The firmware [integration guide](https://github.com/Compasless/srot_power_subsystem/blob/main/docs/INTEGRATION.md)
names the receiver and bridge source paths.

These are power-board **BENCH** results. They do not establish a live
C3 → Hengla → Kutum ROS run, loaded MOSFET/current qualification, multi-point
calibration, or water operation under this stack. Existing companion coverage
for the reused path is in `test_srot_kill_switch.py`,
`test_battery_plausibility.py`, `test_srot_fc.py` and
`test_srot_protocol_drift.py`; run the drift tests against the selected Hengla
checkout with `SROT_FW_DIR` set. Their result is a software contract check,
not the physical acceptance run above.
