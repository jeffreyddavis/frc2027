# Systemcore installation and migration checklist

Use the [build and deployment guide](README.md) with this checklist. Record the physical port, firmware, controller identity, module alignment and first good log for each robot. Neither chassis has been run with this software.

## Before installing either controller

- Back up SPARK, CANcoder, Talon, Pigeon and camera settings before changing firmware. Photograph wiring and label module corners. Preserve both original robot projects for rollback on their original controllers.
- Check the [WPILib compatibility table](https://github.com/wpilibsuite/SystemcoreTesting), [Phoenix firmware and CANivore packages](https://github.com/wpilibsuite/SystemcoreTesting/blob/main/CTR-Phoenix.md), [REV notes](https://github.com/wpilibsuite/SystemcoreTesting/blob/main/REV.md) and [logging notes](https://github.com/wpilibsuite/SystemcoreTesting/blob/main/AdvantageKit.md). The tested software targets the alpha/beta 14+ image family. Confirm the delivered board revision supports the chosen image. Use compatible 2027 Driver Station software, team 7768 and Phoenix 26.70.X device firmware. Confirm SPARK firmware in REV's tools. Both robots use CTRE sensors.
- Keep all drive motors, steering motors, four absolute encoders and the Pigeon together on one drive network. Check power, termination at both ends, cable continuity, unique IDs and the configured bus mode. Reserve another native CAN network for mechanisms. Label it consistently on both robots.
- Select the actual Systemcore port using WPILib `CAN_S0` through `CAN_S4` after checking the board and port configuration. The code passes the `CANPort` enum directly to REV and Phoenix. These are possible API selections. Availability and pin configuration must be verified on the installed controller. Motioncore D ports are outside these profiles. No roboRIO aliases, wildcard CANivore selection or automatic fallback are used.
- For COMPETITION with CANivore, install the USB package for the exact image and verify `Steve` in Phoenix Tuner X Preview. Use `driveBus=CANivore:Steve`. To move to native CAN, rewire the entire drive network and set its confirmed S port. Check bus utilization and licensing again.
- With mechanisms absent leave `motor=OFF` and `mechanismBus=NONE`. When installed use a separate S port. The same numeric IDs may be reused on physically distinct networks. Maintain one mechanism ID list and check for collisions as new devices are added.
- Confirm each controller's machine ID is stable and unique. Provision its local file as described in the README. Enable a reduced `speedFraction` for checkout. Keep cameras empty and `testAuto=false`. Deploy to one connected target at a time. Confirm the printed identity, port, optional devices and USB log creation while disabled. Stop on startup errors, unexpected IDs or stale measurements.

## Wiring and calibration from the reference projects

IDs are drive / steer / absolute encoder. Signs refer to drive inversion. Read offsets in rotations.

| Corner | TEST | COMPETITION | Competition magnet offset |
|---|---|---|---|
| Front left | 2 / 3 / 4, + | 1 / **30** / 3, + | 0.01611328125 |
| Front right | 5 / 6 / 7, − | 4 / 5 / 6, − | 0.454345703125 |
| Back left | 11 / 12 / 10, + | 7 / 8 / 9, + | 0.2158203125 |
| Back right | 8 / 9 / 13, − | 10 / 11 / 12, − | 0.194580078125 |
| Pigeon 2 | 14 | 13 | Verify positive counterclockwise yaw |

### TEST · REV

Source revision `frc2026-testbot` at `0d26a33`, especially `Constants`, `Drivetrain`, `SwerveModule` and `RobotContainer`. Both old projects used Java 17, GradleRIO 2026.2.1, roboRIO deployment and Commands v2. TEST used a custom periodic pose estimator and a no-motion autonomous placeholder.

- Check all eight brushless SPARK MAX devices and their saved settings. The original steering controller configuration and CANcoder offsets were on the devices. No measured numeric TEST offsets were in Java. Restore those calibrations if firmware updates reset them. Check steering direction, drive encoder units of motor rotations and RPM, and magnet alignment before enabling.
- Verify module centres at ±0.432 m in each axis, 6.75 drive reduction and 0.3191858136 m wheel circumference. Forward rolling should produce positive distance **and velocity** at all four corners. The migrated velocity calculation corrects the old missing right-side sign.
- Verify drive brake mode, zero controller ramp, signed `12 × wheel m/s ÷ 5.2` voltage scaling, continuous negative steering PID output with gains 1/0/0, optimization and cosine compensation. The original drive loop used voltage scaling. The steering PID still runs in the robot loop.
- Check the 4.4196 m/s and π rad/s normal ceilings. The checkout had an unused fast-spin helper and commented limiter code. No active asymmetric acceleration tuning was present. Review optional slew settings with drivers. Verify native WPILib CAN counters and the REV current readings against the vendor tool.

### COMPETITION · Phoenix

Source revision `frc2026` at `1ab551d`, especially `generated/TunerConstants`, `ModuleIOTalonFX`, `PhoenixOdometryThread`, `Drive`, `DriveCommands` and the vision classes.

- The original real container constructed AdvantageKit Talon modules and Pigeon IO from Tuner constants. The generated native drivetrain subclass was unused. The port keeps that active architecture, Phoenix on-device `VelocityVoltage` and `PositionVoltage`, continuous steering wrap and one WPILib estimator. Running a second native drivetrain would compete for the same devices.
- Check ±13.75 in module coordinates, 2 in wheel radius, 5.357142857142857 drive reduction, 18.75 steering reduction, inverted steering and counterclockwise-positive CANcoders. Verify each offset above with wheels straight. This adapter writes CANcoder configuration. The generated 3.125 coupling ratio remains recorded. The original active module code applied no separate coupling correction.
- Compare drive P 0.3 and V 0.124, steering P 20, D 0.5, S 0.1 and V 2.33, brake mode, 70 A drive supply and 120 A drive stator settings. The generated template also declares a 60 A steering limit. The original active adapter built a fresh steering configuration and did not apply that template limit. **This port now applies the 60 A steer stator limit from TunerConstants.** Read it back on each device and check steering response under load.
- Confirm FusedCANcoder licensing and status on all modules. Resolve unsupported feature faults before enabling. Verify Pigeon mounting and calibration. Check the 5.76 m/s ceiling and geometry-derived angular ceiling.
- Inspect `Drive/Times`, `Dropped`, `Fault`, measured states and CAN diagnostics. Expect a requested 250 Hz blocking sample rate on FD CANivore and 100 Hz polling on native or non-FD buses. Actual rates depend on bus load, firmware and synchronization. Each queued sample contains all four positions and gyro yaw, with mean signal latency removed from monotonic time. The 64-sample queue counts overflow and empty samples. Check per-signal validity, queue losses and yaw fallback. Measure loaded bus timing on the actual network.

## Deployment and diagnostic checks

* Run `.\gradlew.bat listDeployFiles` and `.\gradlew.bat deploy --dry-run`. Use `-Ppathplanner=false` on build and deploy for standalone operation. Expect the planner-off alert and verify Drive, Hold and the optional built-in checkout. A dry run cannot verify the remote filesystem.
* **On the first real deployment, inspect `/home/systemcore/deploy/pathplanner` on the robot.** Compare autos, paths and settings against the printed destinations. All of `src/main/deploy` is sent. Back up controller edits. The planner artifact deletes retired files under this subtree. Verify removal on hardware. The deploy task leaves unrelated files in place. Keep the identity file outside this tree.
* Compare `Drive/PhoenixFaultWords` with Tuner on the installed firmware before relying on decoded names. The bit assignments are provisional. COMPETITION logs Pigeon first, then drive, steer and encoder for each corner. TEST logs Pigeon then four encoders. Check hardware and sensor alerts after 0.5 s. Inspect `Drive/Faults` and rising-event counts under `Drive/FaultCounts` for current limits, undervoltage and brownout even when the DS is quiet. Check the example motor's telemetry and hardware faults if installed.
* Confirm Pigeon and Talon optimization follows configuration retries. Recheck odometry and diagnostic rates after configuration changes. On TEST, check that loss of bus traffic appears in `Drive/Incomplete` and clears after recovery.
* Secure TEST with wheels clear. Verify that an invalid absolute encoder stops both motors at that corner after 0.5 s and leaves other corners commanded. Verify 0.5 s of continuous valid feedback before resumption. Check `Drive/StoppedModules`. Steering zeros immediately on invalid angle. CTRE closes steering locally and has no equivalent software cutoff.

## First motion and acceptance on each robot

1. Select **00 Hold**. Secure the chassis with wheels clear, a clear perimeter and a person at disable. Confirm the controller profile, logger, neutral stick and expected sensors. Rotate wheels by hand. Fix identity, syntax and file errors and restart. They inhibit startup. A hardware alert alone permits motion.
2. While disabled, test delayed bus availability and one missing device under controlled bench conditions. Check `Drive/Incomplete` names, retry and recovery without a program restart. Configuration can finish while enabled. Resolve incomplete configuration, licensing, brownout, current and communication warnings before driving. Review individual named alerts and CAN counters. On TEST verify immediate zero steering on invalid angle, followed by the debounced drive stop. Do not rely on a fault to stop motion.
3. Verify corner order, steering convergence, small forward, lateral and positive yaw requests, immediate disable and joystick loss. Center the stick before reconnecting. Verify the Pigeon loss alert and wheel-based yaw, then continuity on reconnect. Check a measured metre of straight travel with one missing wheel signal under controlled conditions. The estimator infers the missing delta from responding wheels and rebases on reconnection. Expect degraded accuracy. Loss alerts wait 0.5 s. Raw invalid data is excluded immediately.
4. On the floor, start at reduced `speedFraction`. Compare requested, limited and measured motion and stopping distance. Driver slew defaults off on both robots. Optional `acceleration`, `braking` and `angularAcceleration` act in the field frame. Disable, stop and loss of driver requests clear slew history. Check the transition back from paths. Paths bypass slew and can demand more speed than the reduced wheel ceiling allows. Set low path speeds directly. Check field axes and disabled button 8 on each alliance. A tap changes heading only on release. A two-second hold requests full placement. Verify that a later trusted fix can seed and that fallback still works without one.
5. After drive checkout, set `testAuto=true`, restart and try **Checkout 0.5 m (relative)** on a clear floor. Verify travel along the current heading and stop. Select Hold afterward. Turning the option off hides only the relative checkout. File autos remain selectable in the planner build.
6. Add one fixed Limelight at a time. The 2026 TEST container ran left and right vision (300, linear 0.02, angular 0.06) and QuestNav. COMPETITION defined factor 60 and 0.02/0.04 but did not construct shared Vision in its active container. Measure mounts, check tag layout and blue origin, then compare raw fiducials, timestamp, latency, noise and rejected frames. Leave moving mounts out. Confirm on each Limelight which pipelines are AprilTag pipelines. Leave switching off until the configured calibration pipeline and both configured mode pipelines produce usable tag poses. A connected camera without a valid disabled pose for 10 seconds raises an alert. Use `/Tunables/Vision/CalibrateLimelights`. Exercise calibration (calibrationPipeline.NAME defaults to 0, IMU 1), clear the dashboard toggle, then check `enabledPipeline.NAME` (default 0), IMU 0 and continuous orientation publishing for optional MegaTag2. Check translation-only fusion.
7. If using `quest=on`, verify the installed headset app against the pinned library and measure the mount. Compare `Pose/ResetCount` and `Quest/AlignedReset` after seeding, repeated button presses and enabled recovery. Check that delayed Limelight frames still fuse after newer Quest frames. Check enabled tracking, timestamp alignment, axis signs and recovery from tracking loss before trusting the 0.02/0.02/0.035 weighting. Disconnect during a stationary test and verify wheel and camera estimates continue. The desktop client test does not check a headset.
8. For each match, select alliance and auto while disabled. Inspect `Pose/SeedState`, `LastFixAge`, `CameraCount`, `ErrorToAutoStart` and heading. Verify a trusted absolute fix can seed from a large initial error. Compare against tape marks. Correct bad placement before enabling. Check `Pose/FreshVision` for this disabled period. A prior VISION label alone cannot prevent fallback. Move the disabled robot and check correction after five agreeing trusted frames. Hold and relative checkout have no placement target.
9. Test **Test - Forward 0.5m** on a clear measured reference. First restart with cameras off and place exactly at the specified start. Verify AUTO_FALLBACK, alliance flip and stop. Repeat with vision on and verify VISION survives enable and placement error is logged. Repeat the same file twice without restarting. Then hide tags for one disabled period and verify fallback. Review target, measured motion and `pathFeedforwardScale` (TEST 0.5, COMPETITION 1 by default). Check an isolated enabled outlier is rejected and investigate every re-seed. Teleop without a seed retains odometry. The notice is informational without cameras.
10. Verify placement protection in simulation first. Defaults warn beyond 0.5 m or 15°. With a fresh misplaced pose, `autoStartMode=hold` must stay stationary. Default `run` limits corrections to 1 m/s and 90°/s until near the segment. Inspect `Pose/AutoHeld`, `StartOutsideTolerance` and `CorrectionLimited`. Without vision the robot assumes physical placement, so check it manually even in hold mode. PathPlanner must never reset odometry. Review moving re-seeds against the capture-time offset.
11. Save and replay a real log from each robot. Compare faults, pose, transitions and actual versus requested velocities in AdvantageScope. Archive the validated profile, firmware versions, matching deploy files and calibration. Repeat after transfers.

## Making a new auto

Install [PathPlanner v2027.0.0-alpha-7-dev-12](https://github.com/JosephTLockwood/pathplanner/releases/tag/v2027.0.0-alpha-7-dev-12) for the pinned Commands v3 -2 library. Open the project root, verify the drawing dimensions and field symmetry, draw a slow blue path, set its auto start and leave Reset Odometry off. Save the 2027.1 files. Follow the [authoring and simulation steps](README.md#making-a-new-auto) before deployment. Check both alliances in simulation and test with the actual chassis. GUI graph tracking uses the team adapter with translation and yaw P = 5. Compare the moving target and actual pose. The editor preview can differ. Measure TEST planning parameters and both bumper envelopes. The reference field is provisional. Check the controller for obsolete files after deploying. Verify the intended OpMode appears while disabled.

Compare each Phoenix fault with Tuner X on the bench. The pinned source exposes
named signals but no verified aggregate bit map. Raw words and TentativeBits
are diagnostic only. Alerts use device-specific named signals. Check diagnostic
traffic and immediate zero REV steering on stale absolute angle, then the
0.5 s stop and recovery debounce. Verify Quest epoch acknowledgement after
each push. Without it, translation agreement within 0.10 m or questResetWait
(default 0.25 s of capture time) releases the guard. Test with the app version in use.

## Move cameras and Quest between robots

Disable both robots. Back up their private properties separately. Preserve each
controller identity, buses and drive calibration. Remove names and all associated
camera options from the donor, set cameras empty and quest off. On the receiver
list the names and copy their tuned linear, angular, factor, MT2 and pipeline
settings. Measure each robot-to-camera transform on the receiver, especially
COMPETITION. Replace all six placeholders. A device mount stays on the camera
and may be wrong after a move. Measure questMount separately and enable quest.
Restart both. Check MountSource, heartbeat, tag agreement and Quest reset alignment
against a known blue pose. TEST defense needs no auto or sensors. Leave speedFraction
at one for normal driving.

While disabled, tap 8 to set alliance heading on release. Hold for two seconds
to use the selected alliance start. Hold with 00 Hold leaves pose unchanged.
Under /Tunables/Pose, pulse SetToAutoStart or write Manual [x m,y m,deg] in blue
coordinates and pulse ApplyManual. Writing a configured name to Preset applies it
immediately. Actions clear after polling and are ignored while enabled. MANUAL,
including explicit boot startPose, lasts through this enable for fallback selection.
Trusted vision can supersede it. A later auto without fresh placement uses its start.

## Controller checkout

1. Plug the driving joystick into DS port 0. Stay disabled.
2. Press only the physical button labeled **8**. Check the raw `Joystick/Buttons` mask in AdvantageScope. Expect **128** and then zero on release.
3. If it reads **256**, verify the hardware label and DS mapping. Change the single conversion in `Controls.labelToBit` to match the observed numbering. Update the mask test and simulation input. Repeat the check before driving.
4. Record the stick model, printed label, raw mask, result, `Joystick/Type` and `Joystick/Gamepad` in the commissioning log at the first DS session.

Xbox buttons on port 1 use the pinned WPILib zero-based values directly.

| Physical control | Raw input | Test |
|---|---|---|
| A / B | Bits 0 / 1 | Point modules straight / sideways |
| X / Y | Bits 2 / 3 | Relative checkout / checkout with alignment |
| LB / RB | Bits 9 / 10 | Set remembered auto start / toggle calibration |
| View + Menu (Back + Start) | Bits 4 and 6 together | Set blue zero for calibration |
| Left trigger and left stick | Axis 4 above halfway, axes 0 and 1 | Hold for slow robot-relative translation |


For the Xbox calibration check, face blue +X at a surveyed mark. View + Menu must read 0° on either alliance. Compare camera and Quest orientation there. The driver’s printed 8 resets to alliance forward instead. A large disabled tap clears current manual or vision placement. Verify the start again.

Verify USB 0 exposes axes 0–2. The default `driverStick=any` warns and permits driving for an unexpected type or gamepad flag. Use `driverStick=strict` to require UNKNOWN and gamepad=false. Both policies reject recognized Xbox controllers. Verify USB 1 reports Xbox 360 or One. Check raw button numbers, wrong-port warnings and replay. On blocks select Utility / Test controls. Verify neutral arming, steering, cancellation, mode exit and calibration restore. Test travel only on a clear floor. Check teleop lockout, deliberate opt-in, speed cap and deadman release. Restore testController=false and unplug the pad before matches. Verify field lockout in simulation. See the [developer guide](docs/DEVELOPER.md).

## Pre-match checklist

* Select, deselect and reselect an auto while disabled. Confirm the DS changes
  without enabling. Verify Hold and unknown alliance with a file auto. With a complete drive and no FMS, Drive, Test controls and an empty selection show neutral TELEOP. Under FMS those selections must show red until an auto is selected. Incomplete drive always takes priority. Check the
  colored readiness line and verify each incomplete drive device by name.
* Compare error and MOVE against measured offsets on blue and red. Confirm fix
  age, last tag count, camera count, Quest and manual state. With no sensors
  expect CHECK and verify the physical start. Confirm the configured placement guard.
* In Elastic back up the current layout and import dashboard/elastic-layout.json
  with Ctrl+O. Check Robot and Start against the blue-origin display. Verify Start
  disappears on Hold. Set the correct field image and robot dimensions.
* On enable verify the short mode, pose, warnings and alignment display. Review
  the recorded selection and placement after replay.
