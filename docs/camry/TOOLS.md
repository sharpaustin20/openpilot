# Tools

All of these only read drives and write their own output files, unless noted. Run them
with the car off. On the comma, run them through the test job wrapper so they get all
8 cores at full speed:

```
ssh comma@<ip> 'cd /data/openpilot && PYTHONPATH=/data/openpilot python3 system/hardware/test_job.py \
  /usr/local/venv/bin/python3 tools/camry/<script>.py [args]'
```

One test job at a time: a second one is refused (exit 75) and the parked learner retries
10 min later.

## In this branch (`tools/camry/`)

| Script | What it does |
|---|---|
| `drive_review.py` | Review of recent drives: install check, following and real gaps, glide, braking for speed alone, takeovers with their cause, FCW, alerts, run-ups. `--last N` or route names |
| `flag_review.py` | For each flag-button press: 20 s before to 10 s after (speed, lead, real gap, closing speed, planner request, pedals, FCW, alerts) and a one-line guess. Writes `/data/camry_flags.json` |
| `follow_bench.py` | Closed-loop bench: the real planner against simulated leads (stops, cut-ins, approaches, overspeed) in all three distance modes. `--gate` compares two settings; `--table FILE` benches a settings file; `--lead radard` models the radar lead estimate. Reports crashes, FCW frames, braking, gaps, planner time per frame |
| `driver_profile.py` | Profiles how Austin drives (manual gaps, gas presses, brake takeovers, coasts) per distance mode |
| `suggest_long.py` | Turns the profile into suggested settings, then runs `follow_bench.py --gate` on them |
| `learnd.py` | The parked learner daemon (`camry_learnd`): runs `driver_profile` + `suggest_long` (+ `flag_review`) 10 min after the car is off, battery > 12.2 V, device < 60 °C; stops if the car turns on or > 65 °C |
| `offline_queue.py` | Runs a fixed list of read-only jobs one after another while parked, as one test job; stops on car on, low battery or heat |
| `overlay.py` | Lays a fetched branch over the installed tree under `/tmp`, so a branch can be benched on the comma without touching the installed code |
| `build_long_solver.py` | Regenerates and compiles the planner solver inside an overlay under `/tmp`, with the comma's own acados and clang. Never writes outside `/tmp` |
| `probe_3b7.py` | Looks for a live brake-light bit in 0x3B7 (none found on this car) |

`system/hardware/test_job.py` is the wrapper itself (see CAMRY_CHANGES item 3).

## On other branches (not merged)

| Branch | Script |
|---|---|
| `claude/project-thread-2xp6aa` | `tools/camry/brake_light_study.py`: model lead-braking vs radar timing and false alarms |
| `claude/project-thread-6386s8` | `tools/diag/parked_shutdown_check.py`: why the comma powered off while parked |

## Project files (`camry-long/` in the Claude project, not in git)

| File | Use |
|---|---|
| `comma_diag.sh`, `drive_timeline.py`, `route_events.py`, `set_window.py`, `rlog_scan.py` | Early read-only diagnostics of the cruise fault (2026-10-13/14) |
| `acc_type2.patch`, `acc_type2_replay.py` | The original hand-applied ACC type 2 patch and its replay check (now commit `5e3bbd8`) |
| `startup_check.py` | Radar 0x343 startup sequence over cold starts (filter type research) |
| `sng_check.py` | Firmware versions and low-speed radar/PCM behavior (stop-and-go research) |
| `scc_check.py` | Curve speed control check (paused) |
| `brake_light_study.py` | Copy of the brake-light study |
| `parked_shutdown_check.py` | Copy of the parked shutdown check |
| `probe_3b7.py` | Copy of the brake-light bit probe |
| `camry_radar_0x680.dbc`, `camry_radar_decode.md` | The radar target decode |
| `filter-type1/` | Draft stop-and-go filter firmware (unsigned, NOT flashed) |
| `planner-rebuild/` | The rebuilt solver zip, its MD5 list and a git bundle |
| `filter_boot0_map.png`, `filter_board_test_map.png` | Filter board pin maps for recovery |
| `HANDOFF.md`, `findings.md`, `fork_install_steps.md` | Older handoff notes (Oct 2026); these docs supersede them |
