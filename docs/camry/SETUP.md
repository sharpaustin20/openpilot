# Setup

## How the comma gets this code

- The comma was installed with `installer.comma.ai/sharpaustin20/camry-se-2020`. The
  installer clones `github.com/<user>/openpilot`, which is why the fork was renamed from
  `sunnypilot` to `openpilot`.
- The comma's updater follows `camry-se-2020`. So **merging a pull request is how a change
  reaches the car**: with the car off, the updater pulls it; then **reboot the comma**
  (Settings > Device > Reboot).
- A fresh install or an update resets settings. After one, check that **Alpha
  Longitudinal** is on (and ToyotaEnforceStockLongitudinal off). Without Alpha Long there
  is no gas/brake control.
- Why the reboot matters: the manager preloads Python at boot and forks the car process
  from it, so changed files on disk only take effect after a comma reboot, not a car
  restart. To prove a change is live, check that the manager start time is later than the
  update:
  ```
  ssh comma@<ip> 'cd /data/openpilot && git log --oneline -1 && git status -s | head && ps -o lstart= -p $(pgrep -f manager.py | head -1)'
  ```
- Before the fork install (until 2026-10-23), the ACC fix was a hand-applied patch and the
  stock updater wiped it twice. That is no longer an issue, since the updater follows the
  fork.

## Settings on the car

| Setting | Value |
|---|---|
| Alpha Longitudinal | On (required) |
| Enforce Stock Longitudinal | Off |
| Driving personality / distance button | Personalized, Standard, Relaxed |
| Experimental Mode + Dynamic Experimental Control | Both were on; they caused the 2026-10-30 "weird braking". Experimental Mode off on the highway is the suggestion |
| SCC-V / SCC-M | Paused (see [Status](STATUS.md#paused)) |
| Toyota PCS (car menu) | Keep on |

## SSH to the comma

- `ssh comma@<ip>` with Austin's GitHub key (`sharpaustin20`).
- The IP changes with the network: phone hotspot `172.20.10.7`, home Wi-Fi
  `192.168.1.157`, other network `192.168.1.114`. Find it with mDNS:
  `comma-7141d841.local`.
- Connect with the known host key, never accept a new one blindly:
  `ssh -o HostKeyAlias=172.20.10.7 -o StrictHostKeyChecking=yes comma@<ip>`.
  The key only changes after a reinstall; check with Austin before accepting it.
- The comma must be on the same network as the Mac.

## The Mac

- Austin's MacBook runs the Claude desktop app with **Remote Control** (Claude Code
  2.1.302 or newer). Cloud threads start a Remote Control session there to SSH to the
  comma. Remote Control acts only on Austin's own messages, and an idle session sleeps
  until his next message.
- The Mac session has no access to the project files folder and can't open pull requests;
  cloud threads do that.
- The Mac's Claude Code safety check blocks writes that affect the car (firmware, car
  code). Austin runs those himself.
- Heavy log processing should run on the Mac (all cores): copy rlogs read-only, then
  process there. The Mac needs a one-time openpilot LogReader setup (still a stub as of
  2026-10-30, so analysis has been running on the comma through `test_job.py`).
- Working files: `~/radar_work` (with `HANDOFF.md`), `~/Desktop/Claude`, filter backups in
  `~/Desktop/radar_filter_backup/` and `~/filter_flash`.

## Undo

- **A code change:** revert its merge commit on `camry-se-2020` (a new PR), let the car
  update, reboot the comma.
- **A setting from the Personalized page:** Settings > Personalized > Undo Last Apply
  (keeps 5 versions), or delete `/data/camry_long.json` for all defaults.
- **The fan:** set Fan Mode to Auto, or `rm /data/fan_mode`.
- **Back to upstream sunnypilot entirely:** reinstall from
  `installer.comma.ai/sunnypilot/release-tizi`. Note: with the filter installed, upstream
  sunnypilot will show "Cruise Fault: Restart the Car" because it sends ACC type 1. This
  fails safe (no engagement).
- **The radar filter firmware:** see [Hardware](HARDWARE.md#filter-recovery).

## Changing the code

1. Branch off `camry-se-2020`, make the change, add tests where possible.
2. For any control change, bench it with `tools/camry/follow_bench.py` (FCW frames,
   crashes, braking) and replay real drives with the exact runtime inputs. See
   [Rules](RULES.md).
3. Open a PR into `camry-se-2020` and describe it in `CAMRY_CHANGES.md`.
4. Austin reviews and merges. The car picks it up at the next car-off update + reboot.

Cloud test recipe:
```
pip install pytest setproctitle zstandard pyserial pyzmq numpy pycapnp casadi
python3 -m pytest --noconftest -o addopts="" selfdrive/controls/tests/test_camry_personalized.py \
  selfdrive/controls/tests/test_camry_flag_review.py system/hardware/tests/test_test_job.py
```
The planner solver can only be regenerated on the comma's own toolchain
(`tools/camry/build_long_solver.py`); the solver `.so`, its JSON and the generated C code
must always ship together, or the planner crashes.

### New settings can't be Params keys

The release branch is prebuilt: Params keys are compiled into `params_pyx.so` and unknown
key files are deleted at boot. So this fork stores its settings as files in `/data`
(`/data/fan_mode`, `/data/camry_long.json`). Any future setting has to do the same.
