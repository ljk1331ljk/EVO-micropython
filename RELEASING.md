# Releasing EVO firmware

Users get firmware from GitHub releases and the firmware page on GitHub Pages.
Pushing a tag that starts with `v` publishes one (`.github/workflows/firmware_release.yml`).
Nothing else in this process publishes anything.

## Steps

1. **Change on a branch** and open a pull request to `master`.
2. **Automatic build check.** `EVO firmware build` compiles every board in
   `.github/firmware-release-matrix.json` and keeps the files as artifacts.
3. **Robot test.** Put the build on the test page: in GitHub, open Actions,
   `EVO firmware build`, Run workflow, and pick the branch (a merge to `master`
   does this by itself). Then open
   <https://ljk1331ljk.github.io/EVO-micropython/test/> in Chrome or Edge on a
   computer, flash the board and run the checklist below. Do not release before
   it passes. The page holds the latest test build only.

   Without a browser flasher:

       esptool.py --chip esp32s3 write_flash 0x0 bootloader.bin \
           0x8000 partition-table.bin 0x10000 micropython.bin

4. **Merge** to `master`.
5. **Beta release**, for people who opt in:

       git tag vX.Y.Z-beta.N origin/master && git push origin vX.Y.Z-beta.N

6. **Stable release**, once the beta has held up:

       git tag vX.Y.Z origin/master && git push origin vX.Y.Z

7. **Documentation.** Merge the matching pull request in
   `Evo-micropython-documentation` at the stable release.

Raise the first number for changes that break existing programs.

## Versions

A board reports its MicroPython version, such as `2.0.0 on 2026-12-24`. A
release takes it from its tag. A test build is `2.0.0-test.45`: the next
release, from `.github/evo-version`, and a number that goes up with every build.
After a release, set `.github/evo-version` to the next one.

## Robot test checklist

For each board that the change can affect:

- [ ] It boots, and `from evo import *` works.
- [ ] Each motor turns the right way with `run()`, and `angle()` counts up going forward.
- [ ] `run_angle()` and `run_target()` stop on target.
- [ ] `EvoMotorPair`: `straight(500)`, `turn(90)` and `turn(-90)` match a tape and protractor.
- [ ] Servos, buttons, light, speaker, screen, battery voltage and the sensors you use respond.
- [ ] Ctrl-C and a soft reset stop the motors.
- [ ] Uploading a program over USB and Bluetooth still works.

The EvoX1EV2 also needs RP2354B firmware 1.3 or newer.

## Warnings

- Running `Firmware release` by hand (workflow_dispatch) on a branch publishes a
  **stable** release and moves `latest`. Use tags only.
- Do not copy upstream MicroPython tags into this repository: their names start
  with `v`, the same as release tags.
