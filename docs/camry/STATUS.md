# Status

Last updated 2026-12-20, from the branch at `f507a82` (PR #15) and the project notes.

## What works

- **Steering, gas and brake from sunnypilot** since 2026-10-23 (filter reflash + ACC type 2
  fix + Alpha Longitudinal on). Engage with the wheel buttons above about 25-28 mph.
- **Radar lead** from the filter's 0x680 target (PR #3, v3): first drives clean, radar led
  about 96% of the following time.
- **Personalized profile** with real gaps 1.1 s up to 40 mph, 1.2 s at 60 mph and up;
  glide, glide over set speed, ease into the gap, soft plan, learner (PRs #7, #8, #10, #11).
- **Brake assist** and the **rebuilt planner solver** (PRs #14, #15).
- **Flag button** on the driving screen and a parked review of each flag (PR #12).
- **Fan page** (PRs #1, #2) and **test job mode** (PR #6).
- **Stock Toyota emergency braking (PCS/AEB) is independent.** The comma never sends the
  pre-collision messages (0x283, 0x344, 0x411) and the filter only rewrites ACC_CONTROL.

## What the car can't do (hardware limits)

- **No stop-and-go.** The SE engine computer (PCM) refuses cruise below about 28 mph and
  drops it around 17 mph once engaged. The ABS unit on LE/SE trims ignores ACC brake
  requests below about 15 mph. See [Hardware](HARDWARE.md#stop-and-go-research).
- **Braking is capped at -3.5 m/s²** (planner, car port and panda safety). Deliberately
  not raised. Lead stops harder than that are left to the stock AEB.
- **No brake-light reading.** No message or model output tells the comma the lead car's
  brake lights are on, and the car's own 0x3B7 brake-light bit is not live.

## Known accepted trade-off

- The real-gap table (PR #11) benches worse than the table before it on hard lead stops
  (6 crashes / 549 FCW frames vs 3 / 255 on the bench, before brake assist). Austin chose
  to keep it on 2026-10-29. Brake assist (PR #14) brought it to 1 crash / 157 FCW frames.

## Open work

| Item | State |
|---|---|
| Drive the PR #11-#15 build | Merged; arrives at the next car-off update + reboot. Confirm it installed (`git log -1` on the comma) |
| Radar v3 | Needs 15+ min of traffic incl. highway to judge |
| Weird braking 2026-10-30 | Caused by Experimental Mode + Dynamic Experimental Control (DEC ignores the radar lead on this car). Suggested: Experimental Mode off on the highway, or a PR so DEC keeps ACC when a lead is detected. Awaiting Austin |
| commIssue soft-disable | Route 00000027 seg 3 at 235.85 s, offered for investigation |
| Brake-light idea | Study done (model sees lead braking ~1-1.4 s before radar); gas was never on at those moments, so the "no gas" cap was skipped. Next option: model-started brake assist. Script on branch `claude/project-thread-2xp6aa`, no PR |
| Stop-and-go filter firmware | Draft (28-byte change, type 2 -> 1 like Smartype) could lower the engage floor to ~17 mph. Unproven, NOT flashed |
| Stock AEB log check | Offered: confirm 0x283 frames still flow on bus 0 (car off) |
| Dashcam copy to the Mac | Waiting on Austin's disk and video quality choice |
| Parked shutdown diag | Script on branch `claude/project-thread-6386s8`; logs showed only the screen sleeps |
| Fan page on the device | Check the page and parked behavior |
| Test job mode | Fast cores were seen capped at 1.69 GHz |

## Paused

- **SCC-V / SCC-M (curve speed control)**: paused by Austin on 2026-10-28 ("too much
  trouble"). Don't suggest fixes or re-enabling unless he brings it up. Check script:
  `scc_check.py` in the project files.
