# History

## Pull requests into `camry-se-2020`

| PR | Merged | What |
|---|---|---|
| (commit `5e3bbd8`) | 2026-10-23 | ACC type 2 fix for TOYOTA_CAMRY with SMART_DSU |
| (commit `030f8fb`) | 2026-10-23 | `CAMRY_CHANGES.md` |
| #1 | 2026-10-23 | Fan settings page (Auto/manual, temps, commanded vs actual speed) |
| #2 | 2026-10-23 | Fan: no car-off cap, Auto (testing), manual never slower than Auto |
| #3 | 2026-10-23 | Radar track from the filter's 0x680 target (reader v3) |
| #4 | 2026-10-23 | "Use All CPU Cores (Car Off)" setting, **reverted by #5** the same night |
| #5 | 2026-10-23 | Revert of #4 |
| #6 | 2026-10-23 | Test job mode (8 cores full speed + testing fan curve while a script runs) |
| #7 | 2026-10-24 | Aggressive follows by speed (1.0 s in town, 1.45 s on the highway, `t_follow`) |
| #8 | 2026-10-24 | Personalized profile, glide in every mode, learning while parked |
| #9 | closed | Folded into #11 |
| #10 | 2026-10-28 | Glide over set speed, ease into the gap, Personalized label, comma tools |
| #11 | 2026-10-29 | Real follow gaps (1.1 s town, 1.2 s at 60+), "Personalized" in the popup and on screen |
| #12 | 2026-10-29 | Flag button on the driving screen + parked flag review |
| #13 | 2026-10-29 | Bench gate in planner terms, planner timing, change log for the 10-29 bench |
| #14 | 2026-10-29 | Brake assist on by default (Personalized, Standard), solver groundwork |
| #15 | 2026-10-29 | Rebuilt planner solver (tunable planned braking), distance button no longer snaps back |

## Timeline and lessons

- **2026-10-13/14: no gas/brake.** Root cause: the filter rewrote the radar's ACC type 2
  to 1 at power-up and this SE PCM rejects type 1. Ruled out: relay faults, missing CAN
  messages, comma overload (the lag that day was our own live monitor, so live monitoring
  while driving was banned).
- **2026-10-14: ACC type 2 patch** hand-applied on the comma. Couldn't work alone because
  the filter latched type 1 first.
- **2026-10-22: filter flash.** A RetroPilot gateway build bricked the filter (flashed
  without comparing to the original or pausing for the go-ahead). Recovered by ROM DFU
  from the backup. Then OneClone's own firmware with just the 3 ACC-type instructions
  changed was flashed and worked. This is where the hardware-write rules come from.
- **2026-10-23: long control works.** First engagement on the road; logs confirmed
  sunnypilot was driving gas/brake. The stock updater wiped the hand patch twice, and a
  car restart didn't load changed code (needs a comma reboot). Fixed by moving the comma
  to this fork (updater follows the fork).
- **2026-10-23: radar reader.** v1 crashed the car process (CAN arrives as plain tuples,
  the replay fed objects): rule to test with exact runtime inputs. v2 was stable but its
  closing-speed estimate was noisy, giving hard brakes and an FCW: rule to score braking
  and FCW in replays. v3 (PR #3, Kalman filter on the lead's speed) is what ships.
- **2026-10-23: the comma "shuts off when parked".** It doesn't; only the screen sleeps.
- **2026-10-24 to 10-29: following tuning.** Gap tables went from `t_follow` to real gaps
  after confusion over the 6 m stop distance (rule: always quote real gaps). Austin chose
  1.1 s in town and 1.2 s at 60+, keeping it despite the worse hard-stop bench. Brake
  assist and the rebuilt solver then improved the hard-stop bench.
- **2026-10-28: SCC-V/SCC-M** curve control: logs showed they'd been switched off. Paused.
- **2026-10-29: stop-and-go research** (two locks: PCM ~28/17 mph, ABS ~15 mph) and
  brake-light study (no gas to cut, so no PR).
- **2026-10-29: stock AEB** confirmed independent from the code and the CAN comparison.
- **2026-10-30: weird braking** traced to Experimental Mode + Dynamic Experimental Control,
  not the fork's changes.

Detailed write-ups from that work are Claude artifacts in the project (review doc of
PRs #9-#12, stop-and-go research doc, filter type-1 research doc).
