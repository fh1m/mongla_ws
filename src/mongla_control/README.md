# mongla_control — the verbs, and the line between us and the hardware

Every `/mongla/move` verb's implementation, and one class per flight controller behind a single interface. A library: it owns no ROS nodes.

**Full documentation:
[`.claude/context/packages/mongla_control/README.md`](../../.claude/context/packages/mongla_control/README.md)**

Start here for the system as a whole:
[The Shift](../../docs/the-shift.md) · [Capability Map](../../docs/capability-map.md) ·
[all packages](../../.claude/context/packages/README.md)

### Camera velocity for Hengla measured moves

A board that announces `FLOW_CAP = 1` receives fresh downward camera velocity
over direct USB as MAVLink message 103 from component 100. The sample describes
the effective capture midpoint on the board boot clock, with forward and
starboard velocity in body FRD and per-axis variances. The position uplink can
continue independently.

The downward camera requires an applicable calibration, a usable underwater
rectification and a known bottom scale. It can use direct tile height, a
surveyed floor with a fresh position, or an explicitly bounded pool depth
with fresh pressure. A short capture interval with coherent floor tracks can
report very small motion with increased variance. If the bottom slips out of
view or a required measurement becomes stale, the dedicated stream stops.
Older boards keep receiving the existing localization velocity.

`/mongla/vision/downward/velocity` feeds localization on its adaptive
displacement baseline. The board-control feed has its own anchor, measured
over 0.12–0.24 s, and publishes `/mongla/vision/downward/control_velocity`.
Both paths use the shared rectified planar fit. Control observations require
forward/backward-consistent tracks and use their own interval's gyro rates
in the covariance. Midpoint timestamping and forward/backward checking must
be enabled. Missing texture, expired requests, unknown scale, stale
tile height, and capture overruns stop control observations. The manager
reports frame refusals and rejects future, duplicate or over-age captures.

[Paired Hengla profile](https://github.com/Compasless/srot-control-board/pull/132)
