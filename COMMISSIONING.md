# Commissioning checklist

"Commissioning" means checking, one piece at a time, that a robot and this program work together **before** anyone drives it for real. Neither robot has run this program yet, so every box below needs a tick on each robot.

How to use this page:

* This page lists **what** to check. The [developer guide](docs/DEVELOPER.md) shows **how**, step by step. Each section below says which part of the guide to follow.
* Print it or copy it, and tick the boxes for one robot at a time. Write down anything that doesn't match.
* If a check fails, **stop** and fix it before moving on. Don't skip ahead to driving.
* Keep a notebook (or a shared doc) for each robot with: firmware versions, the controller ID, which CAN port the drive uses, the wheel offsets, and the name of the first good log file. Don't put controller IDs or logs in the public GitHub repo.

## Safety rules

* One person stands at the Driver Station ready to disable (Enter or spacebar) the whole time.
* The first enable on any robot is **on blocks**, with all four wheels off the ground.
* Start at reduced speed (`speedFraction=0.2` in the profile).
* Pick the **00 Hold** auto whenever you aren't testing an auto.
* A warning in the Driver Station does **not** always stop the robot. If something looks wrong, disable it yourself.

## Wiring reference

Both robots keep all drive motors, steering motors, the four CANcoders and the Pigeon on **one** CAN bus. Mechanisms go on a different bus.

IDs are listed as drive motor / steering motor / CANcoder. "+" or "−" is whether that corner's drive motor is inverted. Competition offsets are in rotations.

| Corner | TEST | COMPETITION | COMPETITION wheel offset |
|---|---|---|---|
| Front left | 2 / 3 / 4, + | 1 / **30** / 3, + | 0.01611328125 |
| Front right | 5 / 6 / 7, − | 4 / 5 / 6, − | 0.454345703125 |
| Back left | 11 / 12 / 10, + | 7 / 8 / 9, + | 0.2158203125 |
| Back right | 8 / 9 / 13, − | 10 / 11 / 12, − | 0.194580078125 |
| Pigeon 2 | 14 | 13 | Turning counterclockwise must count up |

Note the COMPETITION front left steering motor is **30**, not 2.

## 1. Before touching either robot

Guide: [developer guide Part 1](docs/DEVELOPER.md) (laptop setup).

- [ ] `.\validate.ps1` passes on your laptop.
- [ ] Settings are backed up from every SPARK MAX (REV Hardware Client), Talon, CANcoder and Pigeon (Phoenix Tuner X), and every camera.
- [ ] Wiring is photographed and each module corner is labeled FL, FR, BL, BR.
- [ ] Our 2026 robot programs are kept, so we can go back if needed.
- [ ] Leave `motor=OFF` for COMPETITION. ID 50 gives a warning and stays off. Remove old `testController=true` lines. Xbox tests only work in Utility off the field.
- [ ] If startup fails, compare `Setup/Properties` and `Configuration/Error` in the private log. Keep the file and logs off GitHub.
- [ ] Systemcore image 2027.1.x, WPILib 2027.1-1.0-beta, FIRST Driver Station 2027.1.0-beta, Phoenix firmware 27.0.x, matching CANivore packages and SPARK firmware 27.0.1 match the [Systemcore compatibility table](https://github.com/wpilibsuite/SystemcoreTesting). Also read the [CTRE](https://github.com/wpilibsuite/SystemcoreTesting/blob/main/CTR-Phoenix.md), [REV](https://github.com/wpilibsuite/SystemcoreTesting/blob/main/REV.md) and [AdvantageKit](https://github.com/wpilibsuite/SystemcoreTesting/blob/main/AdvantageKit.md) notes there. The Driver Station is set to team 7768.
- [ ] The drive CAN bus has power, termination at both ends, good cables, and no duplicate IDs.
- [ ] You know which Systemcore CAN port (CAN_S0 to CAN_S4) the drive bus plugs into. Check the board. Don't guess.

## 2. Profile and first boot (each robot)

Guide: developer guide Part 4.2 (TEST) or Part 5.1 (COMPETITION).

- [ ] `/etc/machine-id` reads the same value after a reboot, and it is different on the two robots.
- [ ] The profile has this robot's ID, the right `robot=` name and the right `driveBus=`.
- [ ] COMPETITION only: the CANivore package matching the image is installed, and Tuner X shows the bus named exactly **Steve**.
- [ ] `speedFraction=0.2`, `cameras=` empty, `quest=off`, `motor=OFF`, `testAuto=false`.
- [ ] After deploying, the Driver Station console shows `Team 7768` and the right robot and bus, with no `Startup inhibited` message.
- [ ] An uncompressed `.wpilog` file appears on the robot's USB stick. Open it in AdvantageScope v27.0.0-beta-2 with the blue wall origin.
- [ ] `Drive/Incomplete` in AdvantageScope is empty, and there are no drive warnings.

## 3. Sensors and wheels (on blocks, disabled)

Guide: developer guide Parts 4.3 and 4.4 (TEST) or Part 5.2 (COMPETITION).

- [ ] TEST uses motor rotations and RPM. Confirm one wheel revolution reads about 0.319 m, with positive speed going forward. Check the stored steering settings. Confirm the integrated Kraken motor models on COMPETITION against Tuner X.
- [ ] Rolling each wheel forward by hand makes its distance go **up**, on all four corners.
- [ ] Turning the robot counterclockwise (seen from above) makes the heading go **up**.
- [ ] With all wheels pointed straight ahead, each module angle reads about 0°.
- [ ] TEST: if an angle was wrong, it was fixed with the CANcoder's magnet offset in Tuner X. TEST has no wheel offsets in Java.
- [ ] COMPETITION: the offsets in [TunerConstants](src/main/java/frc/robot/TunerConstants.java) match the table above, or were re-measured and committed.
- [ ] COMPETITION: Tuner X shows every steering motor with a FusedCANcoder license and a 60 A stator current limit after the program starts.
- [ ] Firmware and IDs in Tuner X (and the REV Hardware Client on TEST) match the wiring table.

## 4. First enable (on blocks)

Guide: developer guide Part 4.5.

- [ ] A tiny push forward: all four wheels point the same way and spin forward.
- [ ] A tiny push left: all wheels turn sideways and spin the same way.
- [ ] A tiny counterclockwise twist: the wheels make a circle and the robot would turn counterclockwise.
- [ ] Disabling stops everything at once.
- [ ] Unplugging the joystick stops the wheels.
- [ ] Check `Heading/SignalDrops` and `Heading/RejectedSteps` during normal driving. They should stay flat. `Heading/UsingWheelYaw` should be false after startup with a healthy Pigeon.
- [ ] On TEST, check `Drive/StaleEncoderReads` in front left, front right, back left, back right order. Each count should stay flat. A steering reading over 100 ms old stops steering at that corner for the loop. Yaw still has a 30 ms limit.
- [ ] Unplugging the Pigeon shows the "Disconnected gyro" warning, and the robot keeps a heading from the wheels. Plugging it back in clears the warning.
- [ ] With one device unplugged before power-up, `Drive/Incomplete` names it. Plugging it back in clears it without restarting the program.
- [ ] TEST only: unplugging one CANcoder turns that wheel's steering off at once and stops that corner after half a second ("REV module stopped"). The other corners keep working. It recovers half a second after plugging back in.

## 5. Driving on the floor

Guide: developer guide Part 4.6.

- [ ] At 20% speed: 1 m straight, 1 m sideways and one full turn each match `Drive/Pose` within a few centimetres.
- [ ] Stopping distance from top (reduced) speed is short and repeatable.
- [ ] The controls feel right from both the blue and the red driver station.
- [ ] Speed was raised step by step, and each step stopped cleanly.
- [ ] A saved log from this session replays on a laptop (see the [README](README.md)).

## 6. Test drive (relative checkout)

- [ ] With `testAuto=true`, **Checkout 0.5 m (relative)** drives half a metre straight ahead and stops, on a clear floor.
- [ ] Set `testAuto=false` again afterward.

## 7. Cameras (one at a time)

Guide: [developer guide Part 6](docs/DEVELOPER.md).

- [ ] The camera has a unique name and the right AprilTag field map uploaded **to the camera**.
- [ ] The AprilTag pipeline number is written down.
- [ ] The mount numbers are measured, entered, and the camera shows in the right place in the Limelight web page's 3D view.
- [ ] Disabled on a known spot: POSE says VISION, `MountSource` says `config`, and `Drive/Pose` is within a few centimetres of the real spot.
- [ ] On both alliances compare `botpose_wpiblue` and, if enabled, `botpose_orb_wpiblue` against a tape mark measured from the blue corner. Check the heading sent to MegaTag2, capture latency and map version on the installed firmware. WPILib now uses field center for its own layouts.
- [ ] After a quarter turn in place, the position still matches.
- [ ] After 60 seconds sitting still, `Pose/RefineResets` is 0 or 1.
- [ ] Covering the camera for 10 seconds while disabled shows "connected but no valid disabled pose". Unplugging it shows "missing heartbeat" after 2 seconds.
- [ ] If pipeline switching is used: all three pipeline numbers are checked on the camera before setting `switchModes=true`, and calibration mode switches and switches back (Xbox RB or `/Tunables/Vision/CalibrateLimelights`).
- [ ] The second camera passes the same checks, and the two cameras agree (no "Check calibration and mounts" warning).
- [ ] The [practice tests](PRACTICE.md) are done.

## 8. QuestNav

Guide: [developer guide Part 7](docs/DEVELOPER.md).

- [ ] The headset app matches the [pinned QuestNav version](third_party/questnav/README.md).
- [ ] The mount is measured and entered, and `quest=on`.
- [ ] Disabled: POSE shows `Quest yes`. `Quest/Push` updates about four times a second.
- [ ] After every position reset, `Quest/AlignedReset` catches up with `Pose/ResetCount`.
- [ ] A measured 1 m drive and a full turn track correctly.
- [ ] Covering the headset shows the QuestNav warning, and the position stays sensible.

## 9. Autos and pre-match routine

Guides: [developer guide Part 9](docs/DEVELOPER.md) and the [field setup card](docs/FIELD_SETUP.md).

- [ ] Picking, un-picking and re-picking an auto while disabled updates the Driver Station each time.
- [ ] With Drive selected, check for TELEOP off the field. On the field, no auto before the match shows red NOT_READY. After auto, Drive shows TELEOP during the pause.
- [ ] MOVE and ERROR match a tape-measured offset on both alliances.
- [ ] With no cameras, READY is yellow and the placement was checked by eye.
- [ ] **Test - Forward 0.5m** with cameras off: placed exactly on its start, POSE becomes AUTO_FALLBACK, and the robot drives 0.5 m and stops. Repeat on red.
- [ ] The same auto with cameras on: POSE stays VISION through enable.
- [ ] Placed 1 m off the start: the robot slows its corrections (or stays still with `autoStartMode=hold`).
- [ ] Nothing in the log says `Auto/Reset` was used. PathPlanner must never reset the position.
- [ ] Elastic (optional): the team layout loads, the robot and start appear in the right places, and Start disappears when 00 Hold is picked.

## 10. Final sign-off

- [ ] A log from each robot replays on a laptop and matches.
- [ ] The working profile, firmware versions, wheel offsets and deploy files are written down and backed up for each robot.
- [ ] `speedFraction` and `testAuto` are back to their match values.

## Controller checkout

Guide: [developer guide Part 3](docs/DEVELOPER.md). Do this the first time on each Driver Station laptop.

- [ ] At the first Driver Station session, try each device alone in USB 0. Write down `Joystick/Name`, `Joystick/Type`, `Joystick/Gamepad` and the axis order for the real T.16000M and Xbox. Check 0 X, 1 Y, 2 twist and 3 slider on the T.16000M. Check left X, left Y and right X on Xbox.
- [ ] For a spare stick, add its model to `driverStickNames` and check `Configuration/DriverStickNames`. Verify the axes and buttons before enabling.
- [ ] With reduced `speedFraction` and a spotter, check `Driver/Selected` with the flight stick alone, then Xbox on 0, then a second Xbox on 1. USB 1 Xbox wins. Verify actual names, types, axis masks and button masks.
- [ ] On a flight stick in slot 0, button 8 reads 128 and 2 reads 2 under `Joystick/Buttons`. Test forward, left and turn. Check red and blue forward with Xbox A, TEST stick 2 and COMPETITION stick 8. After a large disabled change, confirm placement again.
- [ ] Record both Xbox sticks at rest. On TEST, check that values inside 0.08 let the robot start without creeping. A tilted stick should show “Centre the sticks to start driving” after one second in Drive.
- [ ] Confirm zero drive on disconnect and with the replacement tilted or reset held. Center and release for 100 ms, including after enabling. Check the same behavior switching back.
- [ ] Compare `Speed/PeakCommandMps` with `Speed/PeakMeasuredMps` after settling at 0, 25, 50, 75 and 100% slider. Repeat with combined turn and translation. Xbox ignores slider and triggers. Verify braking before increasing the profile limit.
- [ ] Select an auto while disabled. Hold Xbox Menu or joystick 8 for two seconds. Check that POSE says MANUAL. Release the button before enabling. In Utility, View + Menu must only set blue zero.
- [ ] In Drive, A aligns heading and no Xbox button starts pit actions. In Utility → Test controls off FMS, USB 1 Xbox A and B point the wheels straight and sideways. Release stops. Two actions together cancel.
- [ ] In Utility on a clear floor, X drives half a metre, Y also turns 90° and LT plus left stick drives slowly. Back + Start sets blue zero on either alliance. Check FMS lockout.
- [ ] Check the repaired Pigeon power connection with power off. Confirm USB recording or live capture, loop period near 20 ms, CAN timestamps and camera times. Monitor `Heading/PigeonDeg`, `Heading/ContinuousDeg` and `Heading/EstimatedDeg`. Stop on unreliable heading. Use simulation for fault injection.
- [ ] Recheck measured module geometry, actual gearing and wheel radius against the planner. Run the short auto on each alliance at reduced speed, then verify team paths and registered actions. Keep spindexer ID 50 disabled.

The following table applies only in Test controls. The Xbox buttons use WPILib's own numbering directly:

| Button | Raw input | Test |
|---|---|---|
| A / B | Bits 0 / 1 | Point wheels straight / sideways |
| X / Y | Bits 2 / 3 | Relative checkout / checkout with alignment |
| LB / RB | Bits 9 / 10 | Set remembered auto start / toggle calibration |
| View + Menu (Back + Start) | Bits 4 and 6 together | Set blue zero for calibration |
| Left trigger and left stick | Axis 4 above halfway, axes 0 and 1 | Slow robot-relative driving |

## Move cameras and Quest between robots

Guide: [developer guide Part 8](docs/DEVELOPER.md). This is done by editing the two profiles. **No code changes.**

- [ ] Both robots are disabled and both profiles are backed up.
- [ ] Each robot keeps its own controller ID, CAN bus and wheel calibration.
- [ ] Donor robot: `cameras=` empty, `quest=off`, and every setting for the moved cameras and `questMount` removed.
- [ ] Receiver robot: the camera names listed, their trust and pipeline settings copied, and **new mount measurements** taken on this robot. `questMount` is measured on this robot too.
- [ ] Each profile was sent to its own robot with only that robot turned on.
- [ ] The receiver passes sections 7 and 8 again.
- [ ] The donor drives normally with no sensor warnings. TEST as a defense robot needs no cameras and no autos. Its `speedFraction` is back to 1.

### Setting the position by hand from the dashboard

Under `/Tunables/Pose` in AdvantageScope or Elastic, while disabled:

* Set `SetToAutoStart` to true to use the selected auto's start.
* Or type `[x, y, degrees]` (blue origin) into `Manual` and set `ApplyManual` to true.
* Or type the name of a `posePreset` from the profile into `Preset`.

These clear themselves after use and do nothing while enabled. A manual position lasts through the next enable, unless the cameras replace it first.

## Reference: where the settings came from

These notes record what the 2026 programs did, so you can compare if something looks wrong.

**TEST (REV)**, from our 2026 testbot code at commit `0d26a33`:

* Module centers are ±0.432 m from the robot center. Drive reduction 6.75. Wheel circumference 0.3191858136 m.
* Steering offsets and steering controller settings were saved on the devices, not in Java.
* Drive used brake mode and voltage control of `12 × wheel speed ÷ 5.2`. Steering PID 1/0/0, run in the robot loop.
* The driver scale is 5 m/s and π rad/s, with optional 4π turn. Planning and heading checks use 4.4196 m/s. Measure the top speed on TEST to replace that estimate. Rolling forward must give positive distance **and** speed on all four corners. The old code had a sign mistake on the right side, which is fixed here.

**COMPETITION (CTRE)**, from our 2026 competition code at commit `1ab551d`:

* Module centers ±13.75 in. Wheel radius 2 in. Drive reduction 5.357142857142857. Steering reduction 18.75. Steering inverted. CANcoders count up counterclockwise.
* December drive voltage slot P 0.06, I and D zero, S 0.26267 V and V 0.65899 V per wheel rotation/s. Steering P 20, D 0.5, S 0.1, V 2.33. Brake mode. Drive current limits 70 A supply, 120 A stator.
* The 2026 code didn't apply the 60 A steering limit from its own settings file. **This program does**, so check it in Tuner X.
* Nominal 5.76 m/s. At 18.05 wheel rotations/s the calculated forward feedforward is about 12.15 V before saturation. The Talon applies the reduction once. Verify this slot after Tuner regeneration and measure actual speed.
* With CAN FD on the CANivore the code asks for 250 samples per second. On a plain CAN bus it uses 100. Check `Drive/Times` and `Drive/Dropped` on the real bus.

The checked-in competition planner file uses the same 0.0508 m radius, reduction, ±0.34925 m module coordinates, 120 A limit and nominal 5.76 m/s as Java. TEST uses its separate runtime model. Confirm wheel wear, mass, inertia and center spacing before tuning paths. The included checkout does not call `Shoot` or `AutoAimOn`. Register and verify actual mechanisms before reusing old autos that call those names.

## Reference: deploy checks

* `.\gradlew.bat deploy --dry-run` shows what would be sent without sending it. Use `-Ppathplanner=false` to deploy without PathPlanner.
* The first time you deploy, look in `/home/systemcore/deploy/pathplanner` on the robot. Deploying deletes old files in that folder only. Other deploy files are left alone. Keep the profile outside the deploy folder.
* CTRE fault names are still being checked. Compare `Drive/PhoenixFaultWords` with what Tuner X shows before trusting the named faults. `Drive/Faults` and `Drive/FaultCounts` show current limiting, low voltage and brownouts even when the Driver Station is quiet.
