# Final-rig host integration audit and handoff

Reviewed on 30 November 2026 against `fh1m/mongla_ws@b112893ee5ae35587038a8e892e27bb26b6c735c`. Target: final roll-actuated Mongla, two Srot-triggered DECXIN AR0234 front cameras, one free-running GXVISION S1MO3 monochrome downward camera, SAUVC **2027**.

These files are a reviewable implementation plan and evidence record. They do not claim that stereo, trigger firmware or final-hull missions are deployed. They accompany the separately recovered host/board corrections and final CAD review.

| File | Purpose |
|---|---|
| [host_code_audit.md](host_code_audit.md) | Current implementation, pinned code paths, missing integration and explicit review limits. |
| [three_camera_integration_design.md](three_camera_integration_design.md) | Typed capture/target/clock/feedback contracts; timing/refraction/frame math; flow/stereo/estimator/control integration and acceptance gates. |
| [sauvc2027_mission_plan.md](sauvc2027_mission_plan.md) | Current official rule baseline, task capability matrix, whole-hull passage, monochrome handoff and first-water-week order. |
| [vision_research.md](vision_research.md) | Primary-source perception/estimation choices, prior experiment reconciliation, final-rig dataset and complete-workload evaluation. |
| [validation.md](validation.md) | Exact executed tests, environment-blocked ROS check, source audit and unavailable physical validation. |
| [issue_drafts.json](issue_drafts.json) | Eight scoped publication candidates with existing-issue dependencies and historical deduplication notes. Root publication records determine actual submitted issue URLs. |
| [reproduce_mission_gate.py](reproduce_mission_gate.py) | Offline source-body reproduction of the independent full-mission navigation-prerequisite defect, without hardware access. |
| [mission_gate_reproduction.json](mission_gate_reproduction.json) | Observed recorder results for failed and abandoned navigation on the reviewed baseline. |

**Implementation status: these integration proposals are not yet implemented. The accompanying source audit and reproductions describe the reviewed baseline; publication does not establish deployment or water validation. Existing negative experiment evidence remains in force.**

## Implementation order

1. Land and validate the recovered safety/data corrections; measure and freeze the final vehicle geometry/configuration.
2. Inventory the physical cameras and Srot electrical trigger contract, then implement three-camera capture/provenance and verified pairing.
3. Calibrate the assembled wet rig and full optical transforms; add stereo metric observations and revalidate downward flow under final roll/pitch motion.
4. Integrate acquisition-time estimation and capability-negotiated control consumers, with one owner for each estimator/control/link resource.
5. Add metric task actions, front color to downward geometry handoff, and a prerequisite-preserving SAUVC 2027 state machine.
6. Promote capabilities only from complete-workload and wet evidence tied to the exact installed generation.

Capture can be commissioned while disarmed. The near-term video and controlled-swim work should not be delayed by optional foundation models, full SLAM, acoustic localization or a pickup mechanism that is not fitted. Those remain separately gated development tracks.
