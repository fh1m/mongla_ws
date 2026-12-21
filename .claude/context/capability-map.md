# Capability Map

**The map lives at [`docs/capability-map.md`](../../docs/capability-map.md)**, published at
<https://compasless.github.io/arati_ws/capability-map.html>.

Every capability of the srot + Pi/Hailo platform, beside what the Pixhawk + Jetson stack
could do, with a file or a measurement as evidence for each row and one of five states:
WATER, RIG (the vehicle's own electronics fixed together and moved by hand against a truth),
BENCH, BUILT or BLOCKED. The WATER rows were earned on 2026-12-14 (driven by hand on ropes) and
2026-12-15 (Arati's own missions, four of them untethered); vision, localization and position
control have not run in water.
Section 7 is the blocked list, with what unblocks each item.

Numbers referenced there are maintained in [`measured-bars.md`](measured-bars.md), which is
read by tests, so a documented number cannot drift away from the code.

Related: [`the-shift.md`](the-shift.md) · [`ROADMAP.md`](ROADMAP.md) ·
[`measured-bars.md`](measured-bars.md)
