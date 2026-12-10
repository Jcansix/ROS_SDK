# Static zero check and confirmed save

**Goal:** Extend the existing check_station_zero.py so operators can verify and update each surveyed station without driving the robot or losing other references.

**Approved workflow:** The existing command stays read-only. `--write` displays zero-check statistics and offers s=confirm/save, r=remeasure, q/Enter=exit without saving. Confirmation starts a new stationary capture; only this new, stable pose window is saved. Existing atomic per-station save supplies backup and concurrency checks. After saving, validate with another fresh window.

**Runtime behavior:** Add `/distance/reload_references` Trigger. It accepts only IDLE/DONE/ERROR with fresh confirmed standstill and one velocity publisher, validates complete station references and unchanged camera/layout settings, resets to IDLE and loads the new station data. No drive/start call is made. The checker only requests reload when the running node's reference path matches its selected file; failures must be reported as saved-but-not-applied.

- [x] Test and implement `zero_reference.commit_zero_reference`: confirmation required; stable full-pose average; valid timestamps and target/observation mapping; only selected station changes; backup exact prior file; reject stale concurrent edits.
- [x] Extend checker to retain raw pose matrices, support asynchronous confirmation while ROS callbacks continue, reacquire after confirmation, save, request safe reload and independently verify.
- [x] Add guarded runtime reload and ROS tests covering stationary success, active/moving rejection and calibration/missing-reference rejection.
- [x] Update operator instructions, run local regressions and isolated ROS tests, build/deploy, confirm live IDLE and one publisher. Do not alter the actual references during development tests; temporary files only.

## Verification

- Local174 tests passed with25 ROS/POSIX skips.
- On-robot19 new-feature tests passed in41.517s, using temporary files and isolated DDS domains. Includes explicit save, Enter cancellation, remeasurement, post-confirmation motion cancellation, per-point preservation/backups, safe reload guards and delayed-response uncertainty.
- Independent review findings on observation pairing and reload-timeout reporting were fixed and scoped re-review found no actionable issues.
- Build succeeded; source/install/root-tool bytes verified. Live reload service succeeded, state IDLE, one cmd_vel publisher and zero commands. Launch PID82868.
- Real references remained unchanged throughout deployment (SHA2566150774bc5d88632a305292be30cd60d848469fb449747309a5a8514ff6ec46f). No real driving or reference save was performed during feature testing.
- Ready evidence: /home/wheeltec/wheeltec_ros2/log/zero_save_ready_20261024.json.
