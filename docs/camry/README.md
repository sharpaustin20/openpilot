# Camry SE 2020 fork: start here

This branch (`camry-se-2020`) is a personal sunnypilot build for one car. Everything that
was changed, why, how it is set up, and the rules for working on it is written down in
this folder. Read the pages in this order:

| Page | What's in it |
|---|---|
| [Status](STATUS.md) | What works today, what the car can't do, what is open or paused |
| [Hardware](HARDWARE.md) | The car, the comma, the radar filter, its firmware and how to recover it |
| [Setup](SETUP.md) | Installing from the fork, how updates reach the car, SSH, the Mac, undo |
| [Rules](RULES.md) | Safety and working rules for anyone (person or Claude) touching this car |
| [Settings](SETTINGS.md) | Every setting this fork adds, where it is stored, and its default |
| [Tools](TOOLS.md) | The scripts in `tools/camry/` and the project files, and how to run them |
| [History](HISTORY.md) | Every pull request, plus the problems found along the way and their fixes |
| [CAMRY_CHANGES.md](../../CAMRY_CHANGES.md) | The detailed technical change log of the code (file by file) |

## In one paragraph

A 2020 Toyota Camry SE (4-cylinder, TSS-P) with a comma 3X and a OneClone radar filter.
Stock sunnypilot could not control gas and brake on this car, because the filter forced
an "ACC type" the SE's engine computer rejects. The filter's firmware was patched and
sunnypilot was changed to send ACC type 2, and since 2026-10-23 sunnypilot drives gas,
brake and steering above about 25-28 mph. On top of that the fork adds: a radar reader
for the filter's radar target, a "Personalized" following profile with real-gap timing,
glide (coast instead of brake), ease into the gap, brake assist for hard-braking leads,
a rebuilt planner solver, a learner that suggests tuning while parked, a fan page, a
test-job mode for heavy scripts on the comma, and a flag button on the driving screen.

## The three things to never forget

1. **Hardware writes** (radar filter firmware, any car module) need a verified backup, a
   check that the build matches the exact device, a tested restore path and Austin's
   explicit "go" right before the write. See [Rules](RULES.md).
2. **Every code change is a pull request into `camry-se-2020`.** Merging is how it
   reaches the car (car-off update, then reboot the comma). Undo = revert the commit.
3. **Gaps are always quoted as the real gap** (bumper to bumper distance / speed,
   including the planner's 6 m stop distance), never the planner's `t_follow`.

Repository: https://github.com/sharpaustin20/openpilot (renamed from `sunnypilot`; the
old URL redirects). Base: upstream sunnypilot `release-tizi` v2026.002.002.
