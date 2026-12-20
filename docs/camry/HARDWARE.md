# Hardware

## The car

- 2020 Toyota Camry SE, 2.5 L 4-cylinder, FWD, TSS-P (not TSS2). sunnypilot platform
  `TOYOTA_CAMRY`, NO_DSU.
- Firmware versions read from the logs (2026-10-29):

  | Module | Version |
  |---|---|
  | ABS | F152606230 |
  | Engine (PCM) | 8966306Q4100 |
  | Radar / DSU | 8821F0608000 |
  | Front camera | 8646F0606100 |
  | EPS (steering) | 8965B33580 |

- The radar sends ACC_CONTROL (0x343) on bus 0. The cruise stalk goes straight to the PCM
  (`pcmCruise`).
- The PCM latches the "ACC type" from the first 0x343 frames after power-up. Stock radar
  startup: type 0 at ~0.3 s, type 2 at ~2.0 s. The comma's first 0x343 comes 7-9 s
  later, too late to set it. This SE PCM only accepts **type 2** (limited-speed ACC).
  Type 1 (full-speed) gives a temporary cruise fault at every MAIN-on and SET is ignored.

## The comma

- comma 3X. Device name on the network: `comma-7141d841.local`.
- Runs this fork's `camry-se-2020` branch (installed through
  `installer.comma.ai/sharpaustin20/camry-se-2020`).
- `/data` is about 90% full; keep scratch work under `/tmp` (cleared by a reboot).
- Indoors: power it with a **USB-A to USB-C cable and a wall charger** (a C-to-C PD laptop
  charger won't negotiate). Never plug the car harness's OBD-C cable into a phone or Mac:
  it carries 12 V.
- The screen sleeps when parked; the comma itself stays on (Max Time Offroad 1800 min =
  30 h). It powers down early only if the car battery drops below ~11.8 V or its own
  battery estimate runs out.

## The radar filter (OneClone, "SMART_DSU")

- A clone of comma's white panda (silkscreen "panda revC 12/21/17"), STM32F413RGT6, 16 MHz
  crystal. **Not** RetroPilot's Ocelot. Debug bootstub `v1.0.0-DEV-6e96d044`, accepts
  debug-signed apps, no read protection.
- It sits between the radar and the car, blocks the radar's ACC_CONTROL so the comma's is
  used, and sends heartbeats on 0x2FF (that is how sunnypilot detects SMART_DSU). It puts
  the radar's in-path target on bus 1 as **0x680** (10 Hz).
- **What was wrong:** the original firmware rewrote every 0x343 frame to ACC type 1 and
  PERMIT_BRAKING (`00008300000000d1` -> `00004340000000d1`), which this PCM rejects.
- **Fix (flashed 2026-10-22 23:39 UTC by Austin):** OneClone's own firmware with only the
  three ACC-type rewrite instructions changed (at `0x08006C4C-0x08006C5C`), re-signed
  with the debug key. Only the 16 KB sector at `0x08004000` was written.

### Filter recovery

- Backups (Austin's Mac): `~/Desktop/radar_filter_backup/` (README inside),
  `~/filter_flash/backup_0x08000000_1MB.bin`, `~/filter_flash/backups/`.
- ROM DFU: FT232RL at 3.3 V, pin printed **"B"** (BOOT0) to 3.3 V and **"="** to GND, then
  plug in USB. It shows up as `0483:df11`. Board maps: `filter_boot0_map.png` and
  `filter_board_test_map.png` in the project files.
- Revert to the original: `enter_dfu.py`, then `dfu_write_sector1.py original` (in
  `~/filter_flash`). Patched again: `dfu_write_sector1.py patched`.
- **Never flash a RetroPilot gateway build to this board.** It bricked it on 2026-10-22
  (the gateway board file never sets the white panda's USB charger-chip pins). It was
  restored from the backup byte for byte.

### 0x680 radar target (reverse-engineered)

- DIST: Intel, start bit 8, 11 bits, × 0.0625 m.
- LAT_POS: Intel, start bit 22, 9 bits, signed, × 0.04 m (same sign as yRel).
- VALID: bits 60 AND 62.
- No relative speed: the reader estimates it from distance (see CAMRY_CHANGES item 2).
- 0x681-0x684 are undecoded (probably other objects).
- Present 100% of the time at every speed, including standstill.
- DBC: `camry_radar_0x680.dbc` in the project files.

## Stop-and-go research

Two locks keep this car from stop-and-go (research 2026-10-29):

1. **PCM:** 4-cylinder L/LE/SE have no full-speed cruise; it refuses below ~28 mph and
   drops around 17 mph once engaged. LOW_SPEED_LOCKOUT reads 2 at all speeds.
2. **ABS:** the LE/SE skid-control unit ignores ACC brake requests below ~15 mph. LE/SE use
   ABS actuator 44050-06400; XLE/XSE use 44050-06380/06381. A swap is unproven.

Options looked at: Smartype-style filter firmware (type 2 -> 1 only, keeps the startup
type 0 frames; draft in `camry-long/filter-type1/`, unsigned, not flashed), which could
lower the floor to ~17 mph but needs sunnypilot to follow the PCM lockout and hand back
with an alert. Not recommended: comma pedal (gas only, no brakes), radar or TSS2 swaps,
ECM reflash, raising the -3.5 m/s² cap. Steering needs nothing (no minimum steer speed).
