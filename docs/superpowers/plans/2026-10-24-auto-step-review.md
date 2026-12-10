# Automatic-step teaching review

Date: 2026-10-24. Reviewer scope: read-only review of the implementation and the automatic-step plan. No SSH, robot commands, hardware movement, source edits or whole-suite reruns were performed. The only file written by this review is this report. Assessment follows the requesting-code-review rubric.

## Assessment

**Ready: with one important cleanup fix.** The intended capture/save/advance/manual-alignment sequence is implemented coherently, including explicit use of the saved Tag16 reference and the final Tag1 to Tag0 segment. The forced subprocess-cleanup boundary does not yet guarantee that a follower descendant is gone before control returns to manual recovery. No critical defect was found in the normal execution path inspected.

The parent agent is separately running isolated ROS integration tests. Their final result was not available to this reviewer and is not asserted here. Software tests with an ideal odometry harness do not establish physical stopping accuracy or coast performance.

## Strengths and requirement alignment

- `teach_auto.py:89–147` keeps the physical route index separate from file progress. Startup, progress viewing and Enter on an already-saved station do not move. Explicit `n` authorizes advancement; redo cannot change presumed physical position.
- `teach_auto.py:148–166` requires a successful capture return, a changed station entry and valid saved progress before the cancellable two-second grace. A cancelled recorder that already saved cannot implicitly authorize movement.
- `teach_auto.py:175–189` calls one mover only; any nonzero result enters recovery. `teach_auto.py:118–125` requires explicit manual arrival confirmation and a separate later Enter. Final route arrival exits without a Tag0 capture at `teach_auto.py:93–95`.
- `control.py:16,39–43,319–324` adds a strictly validated boolean with the normal mission default still true. Teaching sets the target to the configured 0.50 m without subtracting visual longitudinal offset. Existing line, freshness, discontinuity, corridor, standstill and final-distance checks remain in the reused controller.
- `control.py:249–267` requires fresh stationary odometry over the configured settle duration and verifies the final odometric error before DONE. `teach_step_node.py:113–116` returns success only for DONE.
- `teach_step_node.py:32–48,88–112` explicitly owns its follower, points it at the resolved line/follower topics, sends final zero through the mission teardown, and waits for follower termination on normal completion and ordinary cancellation.
- `teach_auto.py:40–47` forwards selected odometry/line topics consistently and uses a distinct teaching follower topic. The ROS harness remaps chassis command, odometry, line, follower, status, services and Tag topics (`test_ros_teach_step.py:45–64`), and the follower inherits the resolved remapped topics; no real chassis topic is used by that harness.
- The new wizard tests cover actual temporary reference-file changes, save-then-cancel, unchanged redo, explicit saved-start movement, partial-movement recovery and terminal behavior rather than relying only on generated messages.

## Important — fix before relying on automatic teaching

### P2: Forced cleanup does not cover the motion process's descendants

**Evidence:** `src/tag_distance_mission/tag_distance_mission/teach_cli.py:52–66`; introduced motion ownership at `src/tag_distance_mission/tag_distance_mission/teach_step_node.py:47–48`; manual recovery at `src/tag_distance_mission/tag_distance_mission/teach_auto.py:182–185`.

`run_capture_process` starts a new session, then performs cleanup only while `process.poll()` reports the leader alive. It sends SIGINT to the process group, but the five-second escalation uses `process.kill()` on the leader alone. If both the step and its follower fail to exit promptly, that fallback kills only the step and can return with the follower still alive. If the step exits abnormally before cleanup, group cleanup is skipped entirely. The previous recorder use had no follower descendant; the new use requires a stronger lifetime contract.

This does not mean the leftover follower directly commands the chassis: it publishes to the intermediate teaching topic. It does violate the promised follower cleanup before manual adjustment, and a surviving follower can share that topic with a later step. The existing collision guard checks final `cmd_vel` publisher count, not intermediate follower publisher count.

**Focused evidence run:** a local in-memory subprocess/signal mock invoked the actual `run_capture_process` function, with no real child process, ROS or hardware. For a timeout followed by a failed graceful wait, output was `result=130`, `group_signals=[SIGINT]`, `leader_kill_calls=1`: no group SIGKILL occurred. For an already-exited leader, `result=1`, `group_signal_calls=0`. These prove the cleanup branches; they do not claim an observed live hardware orphan.

**Remedy:** give the motion runner an explicit process-group ownership/cleanup contract. On POSIX, bounded escalation must terminate the owned process group, not just its leader, and abnormal leader exit must still remove any surviving owned descendants before returning. Preserve the step's orderly zero publication and follower wait on normal exit. Add a focused POSIX test using inert subprocesses for (a) a stubborn descendant with a leader that times out and (b) a leader that exits while a descendant remains. Assert no descendant is alive before the runner returns; do not use ROS or chassis topics for this test.

## Minor

### P3: One documentation sentence overstates distance accuracy

**Evidence:** `src/tag_distance_mission/REFLECTOR.md:42` says the teaching step will “准确前进0.50m”. The controller's commanded target is 0.50 m, but zero is requested within `stop_allowance_m`, and completion permits a configured station tolerance (`control.py:260–267,340–347`; `config/mission.yaml:13–14`). The synthetic ROS plant immediately follows its commanded velocity (`test_ros_teach_step.py:89–99`), so it cannot validate this platform's known coast.

**Remedy:** say the step has a 0.50 m odometry target, is accepted only after standstill and configured error checks, and still requires manual physical alignment. Keep the existing documentation's explicit field-validation limitation (`TEACHING.md:107`).

## Verification boundary

The review inspected the plan, wizard report, all three implementation adapters, controller, reference/layout helpers, recorder and ROS lifecycle boundaries, follower executable parameters, new pure and ROS tests, existing process tests, package integration and teaching documentation. A targeted mocked cleanup probe was run as described above. No whole test suite was rerun. The reported earlier passing unit suites are useful context, but this report does not independently certify deployment, installed/source equality, sensor quality or physical parking accuracy.

## Scoped re-review — P2 and P3 resolved

Date: 2026-10-24, after the implementation agent's cleanup/documentation revision. This section supersedes the original outstanding P2/P3 assessment above; the original findings remain as review history.

**Scoped verdict: approved. No remaining P2/P3 finding in the revised code inspected.** Final Linux GREEN/full-suite results remain the parent agent's separately recorded verification responsibility; this reviewer did not use SSH, operate hardware, edit implementation or rerun broad tests.

- **P2 resolved:** `teach_cli.py:52–77` now enters cleanup whenever a process was created, uses owned-process-group SIGKILL for escalation, and applies final group cleanup even when the leader has already exited. Graceful SIGINT and bounded leader waits remain; Windows retains its bounded fallback. Normal step teardown still owns the ordinary zero-publication and follower-reap contract.
- **Regression coverage added:** `test_teach_process.py:32–88` creates real inert Python descendants for both named failure cases. The first leader exits after starting its descendant; the second leader and descendant both ignore SIGINT, exercising forced escalation. Assertions check the child is absent or a non-running zombie, and fixtures finally kill their own groups even if the test fails. No ROS topics, devices or motors are involved. The parent reports that both tests were observed failing against the old helper; this review inspected the tests but did not independently repeat that Linux run.
- **Focused verification repeated locally:** the actual revised helper was exercised with in-memory mocked processes/signals. Forced timeout returned 130 with group signals `[SIGINT, SIGKILL, SIGKILL]`; already-exited leader returned its status 7 with group `[SIGKILL]`. Both had zero leader-only `kill()` calls and all focused assertions passed. This confirms the changed branches without claiming a live POSIX process test on this Windows host.
- **P3 resolved:** `REFLECTOR.md:42` now describes a 0.50 m odometry target, standstill/error validation, required manual alignment and the explicit absence of verified real-ground/coast accuracy. It no longer claims exact physical 0.50 m travel.

The review's original physical-validation boundary remains unchanged: an ideal synthetic odometry test is not evidence of actual parking accuracy on the robot.
