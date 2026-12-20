# Rules

These are the standing rules Austin set for this car. They apply to anyone working on it,
including Claude sessions.

## Safety

1. **Hardware writes** (radar filter, comma firmware, any car module):
   - Before building or writing, check that the target is exactly what the build assumes:
     compare against the device's own original firmware or backup (version strings,
     startup and clock setup, board differences). Treat any mismatch, such as an unknown
     version, as a stop sign.
   - Take and verify a backup first, and have a tested restore plan.
   - Show Austin exactly what will be written, what was checked and the recovery path.
     Wait for his explicit "go" **right before** the write. Never continue past a promised
     stopping point.
   - Why: on 2026-10-22 a RetroPilot build was flashed to the filter without comparing it
     to the original and without the promised pause. It bricked the filter (recovered from
     the backup).
2. **Diagnostics are read-only.** No CAN sends, no setting or file writes, no process
   restarts, unless Austin approves that specific change.
3. **Never affect the car while driving.** No live monitoring scripts while driving (a
   10-minute live monitor on 2026-10-13 caused commIssue errors and lag). Analyze logs
   afterwards, with the car off.
4. **Car-off read-only jobs** may run at normal or high priority, but stop the moment the
   car turns on.
5. **Test car code with the exact runtime inputs** before offering it: feed real logged
   CAN through `can_capnp_to_list` (plain tuples `(address, dat, src)`), over full drives,
   and check for exceptions. For control changes, also score braking and FCW, not just
   distance. Why: radar reader v1 passed a replay with the wrong input type and crashed
   on the car.
6. **The -3.5 m/s² braking limit stays.** Advised against raising it. Stock PCS/AEB stays
   independent.
7. **Heat:** don't drive right after a heavy comma job; above 75 °C the comma blocks going
   onroad.

## How changes are made

8. **Every change is a pull request into `camry-se-2020`** for Austin's review. Merging is
   how it reaches the car (car-off update + reboot). Undo = revert the commit.
9. **Bench control changes before marking them ready**: `tools/camry/follow_bench.py`
   (FCW frames, crashes, braking below -2.5 m/s², steady gaps) in every distance mode.
10. Document each change in `CAMRY_CHANGES.md` (and these docs when the setup or rules
    change).

## Gaps

11. **Always quote and set the REAL gap**: bumper-to-bumper distance divided by speed,
    including the planner's 6 m stop distance (real = `t_follow` + 6 m / speed). Never call
    `t_follow` "the gap".

## Running jobs on the comma and the Mac

12. **Big processing runs as a script** on the comma or the Mac, and only a short summary
    comes back. Don't pull bulk data into a conversation (token use).
13. **Prefer the Mac** for heavy log processing (all cores): copy logs read-only, then
    process there. Use the comma only for what the Mac can't reach.
14. **Comma jobs** go through the test job wrapper, use multiple cores (split per
    segment), and run one at a time:
    `ssh comma@<ip> python3 /data/openpilot/system/hardware/test_job.py python3 - < script.py`.
    The parked learner (`camry_learnd`) is always running; check it and other jobs are
    not busy first.
15. **Give a time estimate** for anything running on the comma or the Mac, per stage, and
    update it if it changes.

## Things not to bring up

16. **SCC-V / SCC-M**: paused by Austin on 2026-10-28. Don't suggest fixes or re-enabling
    unless he raises it.
17. Austin chose to keep the real-gap table (1.1 / 1.1 / 1.2 s) knowing it benches worse
    on hard lead stops. Don't re-raise it.

## Access

18. Never accept a new comma SSH host key without checking it with Austin.
19. Remote Control on the Mac acts only on Austin's own messages.
