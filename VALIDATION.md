# Validation results

This page explains the automatic checks that run on a laptop, and records the latest results. **Passing them doesn't mean the robot is ready.** They don't use any real hardware. Each robot still needs [commissioning](COMMISSIONING.md) and [practice tests](PRACTICE.md).

Latest run: December 7, 2026, on the round 6 code. No robot was deployed to or tested.

## How to run it

On Windows with JDK 25, in PowerShell, from the project folder:

```powershell
.\validate.ps1
```

It takes several minutes. The [README](README.md) explains setup. Run it after any code change, any library upgrade, and before deploying to a robot. If it fails, fix the **first** error it shows.

## What it checks

`validate.ps1` does these things, in order. It never sends anything to a robot.

1. **Builds four versions of the program**, with PathPlanner on or off and QuestNav on or off. The robot must work in all four, so a missing library can never stop us from driving.
2. **Runs all the tests** (JUnit) in each version. These check things like the profile rules, the controller buttons, the readiness display, camera math and the guides.
3. **Lists what deploy would send**, and does a "dry run" of deploying without actually sending anything.
4. **Runs seven simulated matches.** Each one starts the program on the laptop, feeds it pretend Driver Station input (choose an auto, enable, drive, unplug the stick, disable) and records a log.
5. **Replays each log** and checks that the replay produces exactly the same positions and speeds as the original. This proves the code only depends on what it logged, so a real match log can later be replayed to find a bug.

## Latest results

### Builds and tests

All passed. Each build reruns the shared tests, so the counts overlap. One test is skipped on purpose in each build: the comparison against the official 2027 field, which isn't released yet.

| PathPlanner | QuestNav | Tests passed |
|---|---|---:|
| On | Vendored | 85 |
| Off | Vendored | 79 |
| On | Off | 83 |
| Off | Off | 77 |

### Deploy dry runs

Both passed. In the robot's `/home/systemcore/deploy/pathplanner` folder deploy would send `settings.json`, `navgrid.json`, the **Test - Forward 0.5m** auto and its path. Old files are deleted from that folder only. Check this on the first real deploy.

### Simulated matches

Every run ended with teleop, a joystick unplug, a disable and zero speed. Positions are in metres from the blue corner. Exact counts change a little from run to run.

| Scenario | X at end of auto | Final X | Final Y | Replay matched (position / speed changes) |
|---|---:|---:|---:|---:|
| Manual placement and line-up | 2.500 | 2.500 | 2.000 | 229 / 193 |
| Blue, no cameras, auto run twice | 2.480 | 2.980 | 2.000 | 269 / 236 |
| Blue with cameras | 2.481 | 2.984 | 2.000 | 317 / 177 |
| Blue with cameras, started 0.30 m off to the side | 2.478 | 2.981 | 2.001 | 380 / 190 |
| Red, no cameras, rotated field | 14.059 | 13.559 | 6.070 | 209 / 178 |
| Red, no cameras, mirrored field | 14.060 | 13.560 | 2.000 | 209 / 177 |
| PathPlanner off, Hold then relative checkout | 0.000 | 0.500 | 0.000 | 149 / 116 |

What these show:

* The test auto drives about 0.5 m and stops, on both alliances.
* Starting 0.30 m off to the side, the cameras corrected the robot from Y = 2.308 to 2.004 during the auto.
* The manual run used a preset, typed coordinates and a 2-second button hold, then lined up with SUCCESS.
* Red works for both kinds of field. On a rotated field both X and Y flip. On a mirrored field only X flips, so Y stays at 2.0.
* In the line-up scenario, the Xbox test controls were running and then a simulated field (FMS) connected. The test stopped at that exact moment, with the Xbox button still held.
* Replay matched the original to within 0.000000001 at every change.

### Controllers and guides

* Holding the button printed 8 in simulation logged `Joystick/Buttons` as 0, then 128, then 0. A test rejects 256.
* A log recorded before the button fix (round five) still replays correctly.
* The guide tests check that the button tables in the guides match the code, that every link works, and that every "line N" link points at the right line. Run `.\gradlew.bat buttonDocs` after moving code they point at.
* The example code in the developer guide (the Mark named command and both button examples) was compiled together in a separate copy, and the controller and guide tests passed there.

## What these checks can't tell you

The simulation drives perfectly: no wheel slip, no real camera delay, no current limits. These still need real hardware:

* **Controllers:** real USB types, button numbers, axis directions, unplugging, wrong-slot warnings, and every Xbox test control on the real Driver Station. LB uses the right auto, RB restores the camera mode, and teleop opt-in stays off for matches.
* **Cameras:** the field map on each camera, the timing, MegaTag2 trust, how often it resets while standing still, the pipeline numbers, and the two cameras agreeing on both robots. The Driver Station colors, Elastic display and alliance directions. See [practice tests](PRACTICE.md).
* **Field:** real 2027 dimensions, symmetry and drawings, path clearances, and the TEST robot's planner numbers (mass and inertia are still estimates).
* **Drive hardware:** CTRE fault names compared with Tuner X, bus rates, retries, encoder recovery, steering current limits, and feedforward on both robots. A fake device tests the TEST wheel-stop timing, but only a bench test proves the motors do it.
* **QuestNav:** the real headset, its resets, and replay from a real log. The QuestNav library prints a Java "Unsafe" warning. Check it at the next upgrade.
* **Deploy:** the first real deploy, and removing old autos. Keep controller IDs, profiles and logs out of the public repo.

## Field geometry

Not done yet. It waits for the official 2027 field release. When it comes out:

1. Install the new field files as described in [developer guide Part 13](docs/DEVELOPER.md).
2. Save an independent official field layout (WPILib Field JSON) at `src/test/resources/official-2027.json`. Use the layout that ships with WPILib 2027 if there is one.
3. Turn on `FieldConstantsValidationTest` by deleting its `@Disabled` line.
4. That test compares every AprilTag ID, position (within 1 cm) and angle (within 1°), plus the field length and width. Make it pass.
5. Check every field element the code uses against the official drawings, to about 1 cm. Fix any navgrid size difference over 1 cm.
6. Check by hand: both alliance flips (rotated or mirrored), the field map on each camera, every path, and the Elastic field picture.
7. Record here: the drawing revision, the layout used, the provider version, any differences found, and who checked it.

No 2027 field positions are assumed anywhere in the code yet.

## Technical notes (for programmers)

### Where the time stamps come from

The code uses one clock everywhere, so camera, wheel and QuestNav data line up.

* In [WPILib alpha 8](https://github.com/wpilibsuite/allwpilib/tree/v2027.0.0-alpha-8), the robot's monotonic time, NetworkTables' local time stamps and AdvantageKit's log time all come from the same steady clock in nanoseconds. No offset is needed. Replay restores the logged loop times.
* CTRE samples subtract their average signal delay. REV and simulation use the loop time.
* The [Limelight](https://docs.limelightvision.io/docs/docs-limelight/apis/complete-networktables-api) puts its total delay (capture plus processing, in ms) at index 6 of its pose array. The code subtracts it once from the time the value was published. `ArrivalSeconds` is when the robot read it, and `AgeSeconds` is the difference.
* QuestNav (commit 172dc43) sends a capture time in nanoseconds, which the code converts to seconds. The robot must host NetworkTables. Older headset apps without capture times fall back to receive time, which is less accurate.
* `ClockTest` and `QuestClientTest` check the units with made-up values. Real firmware, network jitter, CTRE sample ages and QuestNav timing still need checking on the robots.

### Auto selection and the dashboard

* In [alpha 8](https://github.com/wpilibsuite/allwpilib/blob/v2027.0.0-alpha-8/wpilibj/src/main/java/org/wpilib/framework/OpModeRobot.java), picking an OpMode in the Driver Station creates it, and un-picking closes it. The name is also logged so replay can look up the auto's start. Keep the auto files with any log you plan to replay.
* [DriverStationDisplay](https://github.com/wpilibsuite/allwpilib/blob/v2027.0.0-alpha-8/wpilibj/src/main/java/org/wpilib/driverstation/DriverStationDisplay.java) shows the text lines. Replay skips it. Check the real colors and line lengths on the Driver Station.
* The alpha 8 installer includes Elastic v2027.0.0-alpha10. The team layout was checked against that version's file format, and the validator checks the tab, field topic, blue-wall coordinates and Ready box. Importing and how it looks still need checking by hand.

### Replay fix for AdvantageKit alpha 7

In one camera run, AdvantageKit alpha 7 reached the end of the log before handing over the last cycle. [CompleteReplay](src/main/java/frc/robot/CompleteReplay.java) delivers that last cycle once. With it, that log matched all 266 position and 174 speed changes. Recheck this when upgrading AdvantageKit.

### The "four-metre error" that wasn't (before round four)

![Measured field pose and logged target from the original blue run](docs/blue-vision.svg)

An early blue run looked four metres off. The robot actually drove from (2, 2, 0°) to X = 2.492 m, almost exactly the 2.5 m target. The PathPlanner editor saves positions measured from the field **center** and rotated 180°, so (6.27, 2.035, 180°) in the editor is (2, 2, 0°) from the blue corner. Comparing numbers from the two systems made it look wrong. The library converts them correctly.
