# Auto-step teaching wizard implementation report

Date: 2026-10-24. Scope: the local capture/advance/manual-alignment wizard and its documentation. No SSH connections, hardware movements, reference-file edits, Git worktrees or commits were made by this task.

## Changed files

- `src/tag_distance_mission/tag_distance_mission/teach_auto.py` — new optional wizard, bounded single-step subprocess command, and mission-derived timeout.
- `src/tag_distance_mission/tag_distance_mission/teach_cli.py` — `--auto-step` / required `--from-tag`, dispatch while preserving manual default, and optional explicit recorder tolerance.
- `src/tag_distance_mission/test/test_teach_auto.py` — 26 file-based safety and CLI/command-boundary tests using temporary calibration/reference files and injected capture, movement and sleep boundaries.
- `src/tag_distance_mission/TEACHING.md` — automatic-step workflow, preservation of the existing Tag16 reference, saved-start `n`, current-only redo, cancellation, partial-movement recovery, final1→0 movement, and retained manual mode.
- `src/tag_distance_mission/REFLECTOR.md` — matching automatic teaching instructions and movement/visual-reference distinction at terminalTag0.
- This report. The primary plan and ledger were not modified.

## Behavior implemented

- Default CLI operation remains the existing manual teaching workflow.
- Automatic mode rejects every layout other than `reflector_next_tag` before capture, matching the single-step node's reference contract. Old `tag_station` mode continues through manual teaching.
- Automatic mode requires the operator to declare the actual current physical station with `--from-tag`; the reference file never chooses presumed physical position.
- Startup and discovery of an existing station never move. A saved current station requires `n` to advance, or `r CURRENT` then Enter to overwrite. The existing Tag16 reference is retained. Already saved following stations still require a separate explicit decision; they are never silently skipped.
- A capture must return0, produce a changed current-station entry and pass reference progress validation before it can authorize automatic movement. Only then does a two-second cancellable grace precede exactly one segment.
- Failed, unchanged or cancelled captures do not move, including a cancellation whose recorder already saved atomically. EOF or interruption at the prompt, recorder or grace exits without subsequent movement and retains saved data.
- Each completed segment returns to manual alignment and waits for a distinct Enter before the next capture.
- A nonzero motion result, timeout or process-start error enters manual recovery. Enter, `n` and arbitrary redo cannot retry the full segment. The operator must manually reach the expected following station and enter `c`; a separate Enter is then required to capture. `q` exits safely.
- After saving targetTag1 observingTag0, the wizard takes the final segment to terminalTag0 and finishes without capturingTag0. A failed final segment still requires manual-arrival confirmation or exit.
- Automatic-mode redo is restricted to the current physical station; returning to another station requires exit, actual manual repositioning and an explicit new `--from-tag`.

## Motion/capture integration

The command uses the current Python interpreter and invokes `tag_distance_mission.teach_step_node.main` through `run_capture_process`, preserving existing SIGINT/SIGTERM/SIGHUP child cleanup. It passes the mission parameter file, reference file, `[CURRENT,NEXT]` route and configured segment length; sets `compensate_station_offset:=false`, `intermediate_stop_m:=0.0`, and `max_start_error_m` to the mission station tolerance; isolates `/distance/follow_cmd` as `/distance/teaching_follow_cmd`; and forwards selected odometry/line topics via the odometry parameter and `/em_line` remap.

Child timeout is `tag_wait_sec + travel_timeout_sec + dwell_sec + settle_sec + 30`, rejecting negative/nonfinite durations. Current shipped defaults give125.5seconds. This allows configured acquisition/travel/stop waits and bounded teardown grace without an unlimited child process.

Auto capture explicitly passes the selected mission `station_tolerance_m` to the recorder. The manual runner's existing tolerance/default behavior is unchanged. Injected file-based capture runners retain their previous call signature.

The primary agent owns and must separately verify `control.py`, `teach_step_node.py`, actual follower ownership/zero commands, ROS tests, deployment and installed/source equality. This wizard treats movement return0 as the contract that the segment is DONE and stopped; every other outcome requires manual recovery. No real motion was used for the checks below.

## Tests and verification

Tests were written first. The initial auto suite failed because `teach_auto` and the opt-in flags were missing. The added custom-topic and tolerance tests were also observed failing before those forwarding changes were implemented; they then passed.

Final local commands and observed results:

```text
python -m unittest discover -s src/tag_distance_mission/test -p test_teach_auto.py
Ran 26 tests — OK

python -m unittest discover -s src/tag_distance_mission/test -p test_teaching.py
Ran 14 tests — OK

python -m unittest discover -s src/tag_distance_mission/test -p test_teach_process.py
Ran 3 tests — OK (skipped 1: POSIX SSH termination signals, Windows host)

python -m unittest discover -s src/tag_distance_mission/test -p test_reflector.py
Ran 11 tests — OK

python -m compileall -q src/tag_distance_mission/tag_distance_mission/teach_auto.py src/tag_distance_mission/tag_distance_mission/teach_cli.py src/tag_distance_mission/test/test_teach_auto.py
Exit 0
```

## User command after deployment

With the existing reflector reference file and the vehicle actually atTag16:

```bash
source ~/wheeltec_ros2/install/setup.bash
ros2 run tag_distance_mission distance_teach \
  --references-file ~/wheeltec_ros2/calibration/tag_distance_mission/stations_reflector_16_to_0.yaml \
  --auto-step --from-tag 16
```

The first action is a prompt. ExistingTag16 is preserved; `n` explicitly authorizes the first16→15 step. Before any `n` or successful capture, unrelated navigation, teleoperation and follower/mission owners must be stopped; sensors and vision can remain running as documented.
