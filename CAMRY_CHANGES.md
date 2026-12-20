# Camry SE 2020 branch

This is the technical change log. For an overview, setup, hardware, rules, settings and
history, start at [docs/camry/README.md](docs/camry/README.md).

Personal sunnypilot branch for one car:

- **Car:** 2020 Toyota Camry SE (4-cyl, TSS-P, limited-speed ACC)
- **Device:** comma 3X
- **Hardware:** OneClone radar filter (detected as smartDSU), with its
  firmware patched so it no longer rewrites ACC_TYPE 2 to 1
- **Base:** upstream sunnypilot `release-tizi`, v2026.002.002
  (`6a17f75`, built from source tag `v2026.002.002` / `c440933`,
  opendbc `380abecc`)

## Changes on top of v2026.002.002

1. **ACC type 2 cruise fix** (`opendbc_repo/opendbc/car/toyota/carstate.py`,
   `opendbc_repo/opendbc/sunnypilot/car/toyota/carstate_ext.py`)
   - With the SMART_DSU flag, sunnypilot always sends ACC_TYPE 1
     (full-speed range). The SE PCM rejects that: it flags a temporary
     cruise fault at every MAIN-on and ignores SET, so gas/brake never
     engage.
   - This branch sends ACC_TYPE 2 for `TOYOTA_CAMRY` with SMART_DSU and
     skips the LOW_SPEED_LOCKOUT == 2 fault for that case.
   - Effect: openpilot longitudinal works from the wheel buttons above
     ~25-28 mph. No stop-and-go (the PCM's low-speed lockout stays).
   - Without it on this car: "Cruise Fault: Restart the Car" (fails safe).

2. **Radar reader for the filter's 0x680 target**
   (`opendbc_repo/opendbc/car/toyota/radar_interface.py`)
   - With the radar filter, the car radar's in-path target shows up on
     bus 1 as 0x680 (10 Hz): distance and side position, no relative
     speed (reverse-engineered, unofficial).
   - Relative speed is estimated from distance with a Kalman filter on
     the lead's own speed, using ego speed from SPEED (0xB4) so ego
     braking is not read as lead braking. A new target is held back
     0.5 s until its speed has settled.
   - radard only uses the track when it matches the camera lead, so the
     camera still decides what the lead is; otherwise it falls back to
     the camera lead as before. Any reader error also falls back to the
     camera instead of crashing card.
   - Only active for `TOYOTA_CAMRY` with the SMART_DSU flag.

3. **Test job mode** (`system/hardware/test_job.py`, `system/hardware/hardwared.py`,
   `system/hardware/tici/hardware.py`, `system/hardware/fan_controller.py`, Settings > Fan)
   - Run a script through the wrapper to mark it as a test job:
     `python3 /data/openpilot/system/hardware/test_job.py python3 my_script.py`
     (over SSH: `ssh comma@<ip> python3 /data/openpilot/system/hardware/test_job.py python3 - < my_script.py`).
   - While it runs with the car off: all 8 cores online, performance
     governor, full clock speed, and the fan never slower than the
     Auto (testing) curve. It switches back as soon as the script exits
     (the marker holds the PID and process start time, so a crashed job
     or a stale marker after reboot is ignored).
   - One test job at a time: while one runs, the wrapper refuses a second
     one (exit code 75) without touching the marker, so the running job
     stays marked. The parked learner retries 10 min later.
   - Car on: no effect, stock onroad CPU config (1689 MHz cap).
   - Once the device is overheated/critical (offroad this includes the
     stock 75 C offroad danger temp after 5 min), clocks drop to the
     1689 MHz cap for the rest of the job and the fan goes to 100%.
   - In the car, off below 12.0 V low-passed battery voltage. The 11.8 V
     low-voltage shutdown, battery-estimate shutdown and max offroad
     time are unchanged.
   - Fan page shows whether a test job is running and which cores are online.

4. **Personalized follow gap: real gaps** (`selfdrive/controls/lib/camry_personalized.py`, `long_mpc.py`)
   - Every gap here is the REAL gap: distance to the car ahead divided by
     speed, bumper to bumper (the driver's choice, 2026-10-29: "I want to
     set the real gap"). The planner itself keeps t_follow × speed + 6 m,
     so `t_follow_for_gap` converts: t_follow = gap - 6 m / speed, never
     under `MIN_T_FOLLOW` 0.7 s (below about 34 mph a 1.1 s real gap
     would need less, so there the gap ends up a little longer, 1.15 s at
     30 mph). Before this change the table was t_follow, so the 6 m came
     on top: PR #8's table felt like 1.2 s in town and 1.6 s at 55 mph.
   - The Personalized profile (item 5) in the Aggressive slot defaults to
     1.1 s up to 40 mph, the driver's choice (2026-10-25): far enough that
     cars don't cut in. It blends to 1.2 s at 60 mph and up (2026-10-28: a
     longer highway gap held back and made them press the gas). In t_follow
     terms that is 0.72 s at 35 mph, 0.76 s at 40 and 0.98 s at 60, closer
     than any table benched before. The learner can move each of the three
     points (35, 40, 60 mph) on its own, comparing the driver's real gaps,
     never closer than 1.0 s real (`tools/camry/suggest_long.py`
     `LEARN_MIN_FOLLOW_S`, also the driver's choice).
   - Stock Aggressive is a flat 1.25 s t_follow (about 1.5 s real at
     60 mph). History, in t_follow: PR #7 used 1.0 s up to 40 mph blending
     to 1.45 s at 60+; PR #8 used 0.8 s up to 35 mph, 1.0 s at 40, 1.45 s
     at 60+. A flat 1.1 s t_follow (1.32 s real at 60 mph) crashed on the
     bench when a lead brakes at 3.5 m/s² from 60 mph to a stop (1.25 s and
     1.45 s stop in time).
   - Comma bench of this table (2026-10-29, `follow_bench.py`, every mode):
     it holds 1.15 / 1.13 / 1.20 s real at 30 / 45 / 60 mph, but fails three
     lead-stop tests that the table before it (0.8 / 1.0 / 1.45 s t_follow)
     passes: a lead braking at 2.0 m/s² to a stop from 60 mph ends 0.3 m
     short with no warning (1.8 m before), and a lead braking at 3.5 m/s²
     to a stop from 45 mph or from 60 mph collides (1.6 and 2.0 m short
     before); 6 crashes and 549 warning frames over the whole set against
     3 and 255. The limit is the -3.5 m/s² brake cap (planner, car port and
     panda safety), which is not changed. Kept on purpose, the driver's
     choice on 2026-10-29 with that result in front of them; the stock
     emergency braking stays independent of all of this.
   - Standard and Relaxed are unchanged. `tools/camry/drive_review.py`
     reports real gaps and targets. Checked with `tools/camry/follow_bench.py`
     (real planner vs. simulated leads; tunes in `REAL` are converted the
     way the car does).

5. **Personalized profile: glide, soft plan, learning** (`selfdrive/controls/lib/camry_personalized.py`,
   `selfdrive/controls/lib/longitudinal_planner.py`, `long_mpc.py`, Settings > Personalized,
   `tools/camry/learnd.py`, `tools/camry/suggest_long.py`, `tools/camry/driver_profile.py`)
   - A **Personalized** profile replaces Aggressive in the distance button
     (Personalized, Standard, Relaxed): on by default, so the speed-based
     gap table from item 4 is what the Aggressive position drives right
     after the update. Its toggle is the way back to stock Aggressive
     (flat 1.25 s). Standard and Relaxed keep their stock gaps. Settings >
     Toggles > Driving Personality names the first position "Personalized"
     while the profile is on (it follows the wheel's distance button as before).
     The popup after a press of the wheel's distance button says "Driving
     Personality: Personalized" there too (`selfdrive/selfdrived/events.py`,
     `camry_personalized.mode_name`); it said "Aggressive" before.
     On the driving screen the current mode's name sits under the MAX box:
     bright for 4 s after each press of the wheel's distance button and at
     the start of a drive, dim otherwise
     (`selfdrive/ui/sunnypilot/onroad/driving_mode.py`).
     The popup is stock openpilot: it only shows while engaged. A press now
     sticks even when the disk is slow (`selfdrive/selfdrived/personality_hold.py`).
     selfdrived re-reads the saved mode every 0.1 s, and on 2026-10-29 the
     save took 0.16-2.7 s to land, so every press snapped back to the old
     mode within 0.1 s and the "Personalized" popup never stayed. After a
     press, selfdrived ignores the old saved value until the new one reads
     back, for at most 20 s.
   - **Glide** (own toggle, on by default, in every distance mode): behind
     a lead in the same lane, small braking requests are raised to the
     car's coast decel while the gap is a little under the current mode's
     target (coast zone), braking is capped in a light zone below it, and
     the planner's output passes through unchanged below that, when
     closing fast (time to collision under the limit), when the lead brakes
     harder than -1.0 m/s², right after a cut-in, below 11 mph, or for
     anything that isn't the lead. It only ever asks for less braking;
     FCW and stopping are untouched.
   - **Glide over set speed** (Settings > Personalized, default 3 mph, 0 =
     off): over your set speed or the speed limit target with nothing else
     limiting the plan (no lead, curve, stop or end-to-end request), the
     planner's braking is lifted to the car's own coast on that grade
     (never a throttle request) while within the allowance. Past it,
     braking ramps in linearly over 5 mph and is capped at -1.0 m/s², so
     speed alone never brings hard braking. Curve slowdowns, leads, stops
     and FCW are as before; the Glide toggle switches it off with the rest.
     `tools/camry/drive_review.py` (car off, read-only) shows how much of
     a drive's braking was for speed alone and what an allowance covers.
   - **Ease into the gap** (approach taper, own toggle, on by default):
     closing on a slower lead, the acceleration request is tapered off
     once arriving at the lead's speed right at the target gap would need
     more than a quarter of the closing-in decel (default 0.5 m/s², the
     page's "Closing-In Decel"), down to no acceleration at all when it
     would need all of it: the car stops gaining speed early and eases
     into the gap instead of running up and braking. It only ever lowers
     a positive acceleration request, never below zero; braking requests,
     FCW and the glide safety gates are untouched. The closing speed it
     uses is filtered over 1 s (a noisy estimate on this car). Off below
     11 mph; switching it off applies mid-drive like Glide and Soft Plan.
   - **Soft plan** (on by default): while glide may act, the planner's
     weight on holding the exact distance is lowered (a runtime weight, no
     solver rebuild), so the plan itself glides. The too-close penalty is
     unchanged. The learner tunes the strength: one step firmer after
     brake takeovers inside the glide band, one step softer after an hour
     engaged without one (never below 0.2).
   - **Settings** live in `/data/camry_long.json` (not a Params key, as with
     the fan page), read once per drive; only switching Glide, Soft Plan or Ease
     Into The Gap off applies mid-drive. Every value is validated and clamped; the gap
     table can't go below 0.8 s or above 1.75 s, and the glide ranges stay
     inside what the bench has covered: coast decel -0.6 to -0.1 m/s², TTC
     gate 5-10 s, coast margin 0.05-0.5 s, light braking -1.5 to -0.5 m/s²,
     glide over set speed 0-10 mph, closing-in decel 0.3-1.0 m/s² (the page
     offers the same choices). Status for the page in
     `/dev/shm/camry_long_state.json`.
   - **Learning** ("Learn After Drives", on by default): `camry_learnd`
     (manager, offroad only) runs `driver_profile.py` + `suggest_long.py`
     through `test_job.py` at lowest priority once the car has been off
     10 min, the battery is above 12.2 V and the device below 60 °C; it is
     stopped if the car turns on or the device passes 65 °C; a run takes the
     20 newest unlearned drives, so a backlog is worked off in batches. It writes only
     `/data/camry_long_suggested.json` and `camry_long_learned.json`. The
     page shows each suggested change with its evidence (gas presses,
     brake takeovers, your manual gaps, your coasts), and interventions
     per engaged hour. **Apply** moves each value at most one step (0.1 s
     gap, 0.2 m/s²) and keeps the last 5 versions for **Revert**. Nothing
     changes without a tap unless **Apply Automatically** (off by default)
     is on; then the learner applies the same limited step itself after
     each parked run and the page says so. Before a suggestion is offered,
     `suggest_long.py` runs `follow_bench.py --gate` on the candidate
     settings against the current ones (the full scenario set, in the same
     test job; in Standard and Relaxed too when a glide or soft plan value
     changes). The rule is strict: more collision-warning frames in any
     scenario, a crash, braking below -2.5 m/s² or a gap under the 0.6 s
     glide floor (planner terms: the real gap minus 6 m / speed) where
     the current settings had none, or a missed steady gap, in any mode,
     fails the candidate. If the whole set fails, the glide/soft plan
     changes and the gap-table change are benched separately and the
     group that passes is offered; the rest is shown as dropped with the
     bench's reason. Apply, manual or automatic, only accepts a
     suggestion the bench passed. The PCM brake-light check (0x3B7
     `BRAKE_LIGHTS_ACC`) is wired but inactive: `tools/camry/probe_3b7.py`
     found no bit of 0x3B7 that tracks braking on this car (2026-10-24).
   - Bench: `tools/camry/follow_bench.py` runs glide on/off through the
     real planner in all three distance modes (`--table FILE` benches a
     settings file before Apply), including overspeed scenarios (over the
     set speed on flat, downhill and uphill road, a set speed drop, and
     with a slower lead far ahead) and approach scenarios (closing on a
     slower lead from 80-150 m back at 30-60 mph: peak accel, jerk and the
     overshoot under the target gap). `tools/camry/overlay.py` lays a fetched
     branch over the installed tree under /tmp so it can be benched on the
     comma without touching the installed code. Each run also prints the
     planner's mean time per 20 Hz frame for every tune (the 3X budget is
     50 ms; about 5 ms with everything on).

6. **Flag button** (`selfdrive/ui/sunnypilot/onroad/flag_button.py`, `selfdrive/ui/onroad/augmented_road_view.py`,
   `tools/camry/flag_review.py`)
   - A flag button at the bottom right of the driving screen: one tap marks
     "I didn't like what the car just did". It turns green with the drive's
     flag count for 2 s; taps within 2 s count once. It sends the same
     message as the sidebar's flag (which needs the sidebar opened first),
     so the log gets a userBookmark, "Bookmark Saved" shows and loggerd keeps
     the segment (the deleter keeps the newest 5 flagged segments).
   - Nothing else runs while driving. `tools/camry/flag_review.py` (car off,
     through `test_job.py`, one worker per segment) reads only the flagged
     segments and their neighbors and prints, per flag, 20 s before to 10 s
     after: speed, lead and real gap (distance / speed), closing speed, the
     planner's request, the driver's pedals, FCW, alerts and a one-line guess
     at what happened. Summaries and 0.5 s timelines are kept in
     /data/camry_flags.json even after the drive itself is deleted. The
     parked learning job runs it on each batch of new drives.

7. **Brake assist** (`selfdrive/controls/lib/camry_personalized.py`, `long_mpc.py`, `longitudinal_planner.py`,
   Settings > Personalized > Brake Assist)
   - In Personalized and Standard, while the radar lead brakes harder than
     1.5 m/s² (radard's filtered estimate, lead probability over 0.5) and for
     1 s after: the planner expects that braking to last (the lead's
     `aLeadTau` capped at `lead_brake_tau` 0.3 s instead of radard's 1.5 s,
     which assumes the braking fades) and ramps its own braking in faster
     (its accel-change and jerk weights times `brake_ramp` 0.25). So it starts
     braking sooner and needs less at the end. The -3.5 m/s² limit, FCW and
     the stock emergency braking are unchanged. On by default; off (the
     toggle, or `brake_assist` false) is the stock planner. Switching it off
     applies mid-drive.
   - Comma bench (2026-10-29, `follow_bench.py`, real-gap defaults): with
     the bench's exact lead, it clears the three lead-stop tests item 4
     fails (2.0 m/s² from 60 mph, 3.5 m/s² from 45 and 60 mph: 3.6-4.3 m
     left, no FCW). Over the whole set, crashes go from 6 to 1 and FCW frames
     from 549 to 157 (the car before PR #11: 3 and 255). With the lead
     estimated the way radard does (`--lead radard`): 3.5 m/s² stops have no
     FCW (5, 38 and 56 frames before). Over the set, FCW frames drop from 552 to
     400. Crashes stay at 3, all lead stops at 5.0 m/s², which every
     setting and the car before PR #11 also crash: that is past the
     -3.5 m/s² limit. Glide, cut-ins and approaches are unchanged (it
     doesn't act there). Of six settings benched, this one ("firm") is the
     best that passes the strict gate (no new FCW frame anywhere) with both
     lead models.
   - Standard with the defaults (glide and brake assist) against the stock
     planner: FCW frames 276 to 0 and crashes 3 to 0 with the exact lead,
     340 to 198 and 2 to 1 with the radard-like lead; gate PASS. Relaxed
     fewer warnings too (182 to 85 frames, radard lead), but there a lead
     braking at 2.0 m/s² to a stop from 45 mph got -2.60 m/s² where the
     stock planner stays above -2.5, which the gate fails, so Relaxed keeps
     the stock reaction (`BRAKE_ASSIST_OFF_IN`); its stock gap is the
     longest anyway.

8. **Planner shaping, rebuilt solver** (`long_mpc.py`, `longitudinal_mpc_lib/c_generated_code/`,
   `tools/camry/build_long_solver.py`, Settings > Personalized > Planned Braking)
   - The MPC formula takes four more runtime parameters in place of
     compiled constants: the comfort brake its desired distance plans for
     (stock 2.5 m/s²), and a piecewise-linear shape of the distance error (a
     weight on a gap longer than desired, and a band under it the planner may
     plan to coast through). Stock values give openpilot's cost exactly.
   - The committed solver (`libacados_ocp_solver_long.so` and its generated
     code, 10 parameters) was rebuilt from this formula on the comma itself
     (2026-10-29, `build_long_solver.py` in an overlay under /tmp, the
     installed acados 0.2.2 and clang; library md5 c3157065…). With stock
     values it benched identical to openpilot's solver. The acados
     libraries and the Cython wrapper are unchanged. The planner reads the
     parameter count from the library it loads and sends the extra four only
     when it has them, so reverting the solver files alone is also safe.
   - Default: while brake assist acts (item 7), the planner plans for
     2.0 m/s² instead of 2.5 (`assist_comfort_brake`), so it starts braking
     a little earlier for a hard-braking lead. Everything else stays stock.
     Comma bench on top of item 7: FCW frames 157 to 143 with the exact lead
     and 400 to 380 with the radard-like lead, and a lead braking 5.0 m/s²
     to a stop from 45 mph goes from 12 FCW frames to none. Following, closing
     in and cut-ins are exactly as before, and the strict gate passes with
     both lead models. 1.5 cut more (140 and 346) but braked past -2.5 m/s²
     in three moderate-braking scenarios with the radard-like lead, which the
     gate fails.
   - "Planned Braking" (`mpc_comfort_brake`, every distance mode) is on the
     page at stock 2.5. 1.5 benched safer (140 and 345 FCW frames, gate
     PASS) and closes in more gently, but takes longer to settle in behind a
     slower car (60 to 50 mph: 56 s instead of 38) and brakes a little
     firmer for cut-ins (-1.36 instead of -1.22 m/s²). The glide band and
     the far-gap weight did not help on the bench and stay off.

9. **Fan settings page** (`selfdrive/ui/sunnypilot/layouts/settings/fan.py`, `system/hardware/fan_mode.py`,
   `system/hardware/fan_controller.py`, `system/hardware/hardwared.py`, Settings > Fan; PRs #1 and #2)
   - Fan Mode: Auto (stock logic, stored as -1), Auto (testing) (the larger of
     stock and 0% at 40 °C rising to 100% at 90 °C, stored as -2), or manual
     0-100% in 20% steps. Stored in `/data/fan_mode` (not a Params key: the
     prebuilt release deletes unknown keys at boot); missing or invalid = Auto.
   - The stock 30% fan limit with the car off is removed in every mode.
   - Manual levels never run slower than Auto at any temperature and never
     under 30% while driving. Overheated/critical forces 100%; thermal
     shutdowns are unchanged.
   - The page shows commanded % and actual RPM, thermal status and the
     CPU/GPU/memory/PMIC/modem temperatures.

## Updating

This branch is pinned to v2026.002.002. To move to a newer sunnypilot
release, rebase these commits onto the new `release-tizi` and re-test
before installing.
