# Settings this fork adds

All of them are files under `/data` (not Params keys; see [Setup](SETUP.md#new-settings-cant-be-params-keys)).
Every value is validated and clamped; a missing or broken file means defaults.

## Settings > Fan (`/data/fan_mode`)

| Mode | Meaning |
|---|---|
| Auto (default, `-1`) | Stock fan logic, minus the stock 30% limit with the car off |
| Auto (testing) (`-2`) | The larger of stock and a straight line from 0% at 40 °C to 100% at 90 °C |
| 0-100% in 20% steps | Manual, but never slower than Auto at any temperature, and at least 30% while driving |

Overheated or critical always forces 100%; thermal shutdowns are unchanged. The page shows
the commanded %, the actual RPM, thermal status, the temperatures, and whether a test job
is running and which cores are online.

## Settings > Personalized (`/data/camry_long.json`)

Read once per drive. Only switching Glide, Soft Plan, Ease Into The Gap or Brake Assist
**off** applies mid-drive. Live status: `/dev/shm/camry_long_state.json`.

| Setting | Default | Range | What it does |
|---|---|---|---|
| Personalized Profile | On | on/off | Replaces Aggressive in the distance button. Off = stock Aggressive |
| Follow Gap (real) | 1.1 s to 40 mph, 1.2 s at 60+ | 0.8-1.75 s | Real gap table; learner never suggests under 1.0 s |
| Glide | On | on/off | Coast instead of braking a little under the target gap, in every mode |
| Coast Zone Starts | 0.2 s | 0.05-0.5 s | How far under the target gap coasting may start |
| Light-Brake Zone Width | 0.25 s | 0.1-0.5 s | Width of the light-braking zone under the coast zone |
| Light Braking Limit | -0.8 m/s² | -1.5 to -0.5 m/s² | Strongest braking in the light zone |
| Coast Decel | -0.3 m/s² | -0.6 to -0.1 m/s² | What "coasting" asks for |
| Glide Only Above TTC | 6 s | 5-10 s | No glide when time to collision is under this |
| Glide Over Set Speed | 3 mph | 0-10 mph | Coast instead of braking when only over the set speed; braking past it ramps in over 5 mph, max -1.0 m/s² |
| Ease Into The Gap | On | on/off | Tapers acceleration when closing on a slower lead |
| Closing-In Decel | 0.5 m/s² | 0.3-1.0 | How firmly to close in |
| Soft Plan | On | on/off | Lower planner weight on exact distance while gliding |
| Soft Plan Strength | 0.3 (then learned) | 0.1-1.0 (learner floor 0.2) | 1.0 = stock |
| Brake Assist | On (Personalized, Standard) | on/off | Reacts sooner when the lead brakes harder than 1.5 m/s². Relaxed keeps the stock reaction |
| Planned Braking, Car Ahead Braking Hard | 2.0 m/s² | 1.5-3.0 | Comfort brake the planner plans for while brake assist acts (stock 2.5) |
| Planned Braking | 2.5 m/s² (stock) | 1.5-3.0 | Comfort brake the planner plans for in every mode |
| Learn After Drives | On | on/off | Parked learner suggests changes |
| Apply Automatically | Off | on/off | Learner applies its one-step suggestions itself |

Hard-coded safety limits (`selfdrive/controls/lib/camry_personalized.py`): never glide closer
than 0.6 s (planner terms), no glide below 11 mph, while the lead brakes harder than
-1.0 m/s², right after a cut-in, or for anything that isn't the lead. Glide only ever asks
for less braking; FCW and stopping are untouched.

**Apply** moves each value at most one step (0.1 s gap, 0.2 m/s²) and only accepts a
suggestion that passed the bench gate. **Undo Last Apply** keeps the last 5 versions.

File-only settings (no page control): brake assist `lead_brake_tau` 0.3 s and
`brake_ramp` 0.25; planner shaping `mpc_glide_band_s` 0, `mpc_glide_weight` 1,
`mpc_far_weight` 1 (stock; they did not help on the bench); glide `band` relative/fixed
with `fixed_coast_to_s` 1.25 and `fixed_light_to_s` 1.0.

## Other files the fork writes

| File | Written by | What |
|---|---|---|
| `/data/camry_long_suggested.json`, `/data/camry_long_learned.json` | parked learner | Suggestions and what has been learned |
| `/data/camry_flags.json` | `flag_review.py` (parked) | Summary and timeline of each flag-button press |
| `/data/test_job` | `test_job.py` | Marker: PID + start time of the running test job |
