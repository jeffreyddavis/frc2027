# Desktop validation Â· December 6, 2026

Run `.\validate.ps1` from the project root on Windows with JDK 25. The [README](README.md) covers setup, simulation and replay. Use the [commissioning checklist](COMMISSIONING.md) before enabling either chassis.

## Build and tests

The clean build passed. All 29 JUnit tests passed with zero skips, including the original 14 and 15 migration tests. The run resolved 14 Systemcore release archives and passed the deployment dry run. A separately extracted source package also built and tested offline with the populated Gradle cache. No robot was connected or deployed.

Coverage includes identity checks, hardware constants, delayed observations, two-camera agreement, pipeline switching, QuestNav client startup and mount conversion, field slew and path bypass, partial odometry, retry after a failed constructor, transient reads, pose precedence, ignoring library resets and loading every shipped path and auto through the pinned library.

## Simulation and replay

The alpha 8 wrapper reports that `simulateJava` was removed. Validation uses `run -Psmoke` to supply finite simulated Driver Station packets, then `run` to replay each log. A separate `run -Psmoke -PsimGui` check loaded the WPILib GUI extension. The DS offered Hold, both checkout autos and Drive. The selected file auto was visible while disabled.

Each scenario ran the absolute checkout, relative checkout, a teleop turn, joystick loss and disable. Peak forward velocity was approximately 0.50 m/s. All ended at zero commanded velocity. Values below are metres in blue coordinates. Timing and final positions vary slightly between live runs.

| Scenario | Seed at auto | X after file auto | Final X | Final Y | Matching pose / velocity change times |
|---|---|---:|---:|---:|---:|
| Blue, camera off | AUTO_FALLBACK | 2.480 | 2.979 | 2.000 | 183 / 151 |
| Blue, camera on | VISION while disabled | 2.492 | 2.992 | 2.001 | 255 / 156 |
| Red, camera off | AUTO_FALLBACK | 14.060 | 13.561 | 6.070 | 184 / 153 |

Replay matched all pose and limited velocity components within 1e-9 at the union of the original and replay change timestamps. Logs in `logs/` contain the active trajectory and target pose for AdvantageScope. The tests inspect WPILOG data directly. Log files are excluded from the source archive.

## Invalid auto and reset checks

In a disposable copy, a malformed `Broken.auto` produced a logged skip alert and stayed out of DS options. Both valid routines still ran. Setting both reset-related fields in the copied checkout auto produced the ignored-reset log entry. The shipped example leaves both false.

## Remaining checks

* Check the editor visually by opening and saving a copy with the pinned PathPlanner GUI. The files were checked against its serialization source and loaded by the real Java library. AdvantageScope rendering was not visually inspected.
* PathPlanner warns about the absent navgrid. Confirm the actual field dimensions and symmetry before absolute field use. Measure bumper clearance and TEST dynamics. Tune GUI graph tracking separately from the P = 5 standard controller.
* QuickBuf 1.4 emits a JDK 25 warning about a deprecated Unsafe method. The QuestNav client test passed. Recheck before upgrading Java or the library.
* Verify controller identity, firmware, bus recovery and timing, licensing, the applied 60 A steer limit, encoder calibration, direction and stopping on each chassis. Check real DS selection, camera timestamps, pipelines, headset alignment and replay from hardware. No desktop result establishes physical readiness.

## Original blue run investigation

![Measured pose and target](docs/blue-vision.svg)

The original vision log (22-21-56) showed a constant waypoint target (2.5, 2, 0°) and a measured endpoint X of 2.492 m. The editor rotates the centre-origin frame by 180°. Subtracting (6.27, 2.035) from half the field dimensions and adding 180° gives the blue start (2, 2, 0°). The original graph controller already used pose feedback. The new controller tracks a moving point on the active segment with P = 5 on translation and yaw. The offset scenario tests convergence independently.
