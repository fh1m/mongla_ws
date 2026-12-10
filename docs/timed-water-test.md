# Control-only water-test missions

Run the manager and the mission runner on the onboard Pi. Leave the Pi-to-SROT
USB cable connected. For an untethered run, put both processes in tmux on the
Pi, then remove the operator's network tether during the countdown.

```sh
ros2 launch mongla_manager bringup.launch.py vision:=false
ros2 run mongla_planner mission --file config/timed-water-test.json --check
ros2 run mongla_planner mission --file config/timed-water-test.json --countdown 15
```

The launch and mission commands run in separate Pi tmux panes. The example
is a complete file and uses the same JSON format as the Bondor Mission tab.
Set the manager's `shield_max_depth_m` for the surveyed lane before running a
file with a dive. Use a final `depth` step of zero to return to the surface
before the normal end-of-mission stop and disarm.

| Operation | Fields |
| --- | --- |
| `forward`, `backward`, `left`, `right` | `seconds` 0.1–120 and `thrust` above 0 through 1 |
| `wait` | `seconds` 0.1–120. The board holds depth and heading |
| `yaw` | Signed relative `degrees`, −360 through 360, excluding zero. Positive turns right |
| `depth` | Positive-down `meters` from 0 through 10, bounded by the manager depth guard |

Each step waits for the board's terminal result. A failed step ends the
sequence and invokes the existing stop and disarm path. The manager watchdog
stays attached until disarm is confirmed. Motion is timed in the water and
distance depends on the vehicle and conditions.

Individual commands remain available using `ros2 run mongla_planner mongla`.
For a five-second hold, use `wait --duration 5`. The standalone
`set_depth --target` continues to use negative metres below the surface.
