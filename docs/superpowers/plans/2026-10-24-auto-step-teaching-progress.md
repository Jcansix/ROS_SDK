# SDD ledger - plan: docs/superpowers/plans/2026-10-24-auto-step-teaching.md

Ruling: Work in the existing non-Git source workspace with deployment backups; a Git worktree/commit is not available. This is the user's authorized robot project.
Ruling: Use subagent-driven-development for the independent wizard task and review; primary implements the controller/ROS integration and deployment.

| Tasks | Shared interface or constraint | Check |
|---|---|---|
| 1 and 2 | step subprocess accepts ROS parameters, returns zero only after DONE | Wizard invokes `tag_distance_mission.teach_step_node.main`; compensation=false and two-ID route overrides |
| 1 and 3 | preserve normal mission defaults | compensation defaults true; existing control tests retained |
| 2 and 3 | no movement during install or startup | smoke test supplies q; first saved station needs explicit n |
| 1 | odometry-only terminal point after one segment | reflector mode with route=(current,next), reference only for current |
| 2 | last recorded Tag 1 advances to Tag 0 | automatic mode handles terminal arrival without capture |
| 3 | current reference data remains authoritative | retain saved Tag 16 and back up before deployment |

Task 1: implemented. Five pure controller tests and two actual ROS subprocess tests pass, including interruption and follower cleanup. The ROS harness was corrected to prepend, not replace, ROS PYTHONPATH. Normal control/reset tests pass.
Task 2: implemented by auto_teach_wizard. 26 auto-wizard tests pass; topic and tolerance forwarding added. Auto mode rejects non-reflector layouts. Report saved beside plan.
Task 3: in progress. Local whole suite: 135 tests, 124 passed and 11 skipped for unavailable ROS/POSIX. Whole-feature review dispatched; full robot regression and deployment pending.

Review fix: independent review found POSIX descendant cleanup and an overstrong physical-accuracy sentence. Added two inert descendant regressions, observed both fail on Linux, then fixed owned-group cleanup and wording. Linux process suite: 5 tests passed (10.945 s). Scoped re-review approved. Final local suite now 137 tests: 124 passed, 13 ROS/POSIX skips. Full Linux suite is running with physical sensors temporarily stopped; no real motion is being requested.

Task 1: complete; Task 2: complete. Whole Linux suite: 137 tests passed in 233.161 s, exit0. Task 3: compiling/installing, then source/install verification, no-movement wizard smoke test and sensor restart. Reference checksum is unchanged.

Task 3: complete. Package compiled successfully in 10.1 s. Verified 25 installed module/config/launch/doc files and 50 source files against final archive. Installed wizard p/q smoke test shows 1/16 with saved Tag16 and never launches motion. Reference SHA256 is unchanged. Sensors restored: 162 odometry, 402 valid-line samples, 171 images and 49 Tag15 poses in 8 s; zero cmd_vel publishers and zero measured velocity. Old trial controller is stopped. Final archive: wheeltec_auto_teaching_20261024_v2.tar.gz, SHA256 7434eb732a8dcd1af6acd179f872f068a178fcabf08ac4f5ff5d4f2f6267e504. Real automatic teaching motion remains for the user's explicit n/Enter workflow.
