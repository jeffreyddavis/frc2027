# Validation results

This page explains the automatic checks that run on a laptop, and records the latest results. **Passing them doesn't mean the robot is ready.** They don't use any real hardware. Each robot still needs [commissioning](COMMISSIONING.md) and [practice tests](PRACTICE.md).

Desktop validation ran on December 27, 2026 with JDK 25 and the WPILib 2027.1-1.0-beta stack. No robot was deployed to or tested.

## How to run it

On Windows with JDK 25, in PowerShell, from the project folder:

```powershell
.\validate.ps1
```

With the pinned jar present the script runs every configuration below. If the jar is missing it warns, builds both standalone variants and checks startup and checkout replay. The full run takes several minutes. The [README](README.md) explains setup. Run it after any code change, any library upgrade, and before deploying to a robot. If it fails, fix the **first** error it shows.

## What it checks

`validate.ps1` does these things, in order. It never sends anything to a robot.

1. **Builds four versions of the program**, with PathPlanner on or off and QuestNav on or off. The robot must work in all four, so a missing library can never stop us from driving.
2. **Runs all the tests** (JUnit) in each version. These check things like the profile rules, the controller buttons, the readiness display, camera math and the guides.
3. **Lists what deploy would send**, and does a "dry run" of deploying without actually sending anything.
4. **Checks a startup typo and runs seven simulated matches.** The startup check confirms the raw setting and parse error survive replay with a good local file. Each one starts the program on the laptop, feeds it pretend Driver Station input (choose an auto, enable, drive, disconnect the driver controller, disable) and records a log.
5. **Replays each log** and checks that the replay produces exactly the same positions and speeds as the original. This proves the code only depends on what it logged, so a real match log can later be replayed to find a bug.

## Latest results

### Builds and tests

All passed. Each build reruns the shared tests, so the counts overlap. One test is skipped on purpose in each build: the comparison against the official 2027 field, which isn't released yet.

| PathPlanner | QuestNav | Tests passed |
|---|---|---:|
| On | Vendored | 110 |
| Off | Vendored | 103 |
| On | Off | 108 |
| Off | Off | 101 |

All six PlannerTest cases and the binary contract test passed with the pinned fork. They check the deployed graph, model, replacement controller, reset guard and alliance transforms. The [fork notes](third_party/pathplanner/README.md) list two unsupported code paths outside our graph workflow. There is no official beta PathPlanner release yet.

### Deploy dry runs

Both passed. In the robot's `/home/systemcore/deploy/pathplanner` folder deploy would send `settings.json`, `navgrid.json`, the **Test - Forward 0.5m** auto and its path. Old files are deleted from that folder only. Check this on the first real deploy.

### Simulated matches

Every run ended with teleop, a controller disconnect, a disable and zero speed. Positions are in metres from the blue corner. Exact counts change a little from run to run.

| Scenario | X at end of auto | Final X | Final Y | Replay matched (position / speed changes) |
|---|---:|---:|---:|---:|
| Manual placement and line-up | 2.500 | 2.500 | 2.000 | 215 / 197 |
| Blue, no cameras, auto run twice | 2.480 | 2.980 | 2.000 | 256 / 241 |
| Blue with cameras | 2.475 | 2.983 | 2.000 | 306 / 181 |
| Blue with cameras, started 0.30 m off to the side | 2.479 | 2.976 | 1.995 | 318 / 195 |
| Red, no cameras, rotated field | 14.060 | 13.560 | 6.070 | 195 / 183 |
| Red, no cameras, mirrored field | 14.060 | 13.560 | 2.000 | 195 / 183 |
| PathPlanner off, Hold then relative checkout | 0.000 | 0.500 | 0.000 | 136 / 121 |

What these show:

* The test auto drives about 0.5 m and stops, on both alliances.
* Starting 0.30 m off to the side, the cameras corrected the robot from Y = 2.299 to 2.005 during the auto.
* The manual run used a preset, typed coordinates and a 2-second button hold, then lined up with SUCCESS.
* Red works for both kinds of field. On a rotated field both X and Y flip. On a mirrored field only X flips, so Y stays at 2.0.
* In the line-up scenario, the Xbox test controls were running and then a simulated field (FMS) connected. The test stopped at that exact moment, with the Xbox button still held.
* In the standalone scenario an Xbox drove on USB 1 with the flight stick slider fully back. Holding B in Drive never activated Utility. Both the original run and its replay checked the selection and lockout.
* Replay matched the original to within 0.000000001 at every change.

### Round 7 profile checks

The focused profile counts below include `PracticeTest` and `RoundSevenTest`. They overlap because seven practice tests and five Round 7 scenarios exercise both robots. The two extra TEST checks cover steering freshness and the physical heading bound. The extra COMPETITION check verifies the disabled motor and retired controller setting.

| Profile | Passed in each build |
|---|---:|
| TEST | 14 |
| COMPETITION | 13 |

The FMS pause test runs once per build outside those counts. With PathPlanner enabled a separate test checks that TEST and SIM plan at 4.4196 m/s and COMPETITION stays at 5.76 m/s. TEST still uses 5 m/s for driver commands.

* An 80 ms loop at 180°/s preserved the expected 14.4° change using fresh yaw or cumulative wheel travel when yaw was stale. Reset evidence dropped the step. An empty batch did not count as a signal drop until more than 100 ms had elapsed.
* The Xbox armed at 0.07 with zero wheel commands. A flight stick at 0.07 stayed disarmed and showed the notice after one second. A configured spare stick drove on both profiles.
* Disabled Xbox Menu set the selected start with both devices connected. Utility View + Menu only aligned to blue zero.
* A deliberately misspelled setting appeared with its error in both the original log and the replay.

### Controllers and guides

* The same tests run with TEST and COMPETITION configurations and fake hardware. They exercise invalid input, device priority, neutral handoff, reset isolation, all five slider marks, combined wheel caps, direct path commands and TalonFX voltage calculations. Utility actions remain blocked in Drive even with legacy opt-in.
* The December fixture in `src/test/resources/heading-events.csv` supplies 11 drops, 19 indications and six alignment times. Each profile runs 54,001 synthetic 4 ms samples through the drive and estimator. These events do not establish the number of physical reboots, measured accuracy or actual REV sampling frequency.
* Separate tests cover a silent yaw jump, wrap, missing and non-finite yaw, unusable timestamps and large wheel steps. Old single-port logs retain printed-button conversion. Historical motion can differ with new response curves and handoff timing.
* A mixed batch on both profiles starts at 75°, adds 10° from the wheels through a dropout and zeroed return, then accepts a trusted 5° change for 90°. X and Y stay fixed.
* The beta simulated Driver Station test checks the gamepad flag, Xbox One type, axis mask and 64-bit button mask through logging and replay, including bit 63. Printed flight stick button 8 maps to bit 7.
* The guide tests check that the button tables in the guides match the code, that every link works, and that every "line N" link points at the right line. Run `.\gradlew.bat buttonDocs` after moving code they point at.

## What these checks can't tell you

The simulation drives perfectly: no wheel slip, no real camera delay, no current limits. These still need real hardware:

* **Controllers** require in-person confirmation of Driver Station names, Xbox types, signs, USB priority, neutral handoff, speed limits, braking, reset direction and Utility actions on both robots.
* **Cameras:** the field map on each camera, the timing, MegaTag2 trust, how often it resets while standing still, the pipeline numbers, and the two cameras agreeing on both robots. The Driver Station colors, Elastic display and alliance directions. See [practice tests](PRACTICE.md).
* **Field:** real 2027 dimensions, symmetry and drawings, path clearances, and the TEST robot's planner numbers (mass and inertia are still estimates).
* **Drive hardware:** CTRE fault names compared with Tuner X, bus rates, retries, encoder recovery, steering current limits, and feedforward on both robots. A fake device tests the TEST wheel-stop timing, but only a bench test proves the motors do it.
* **QuestNav:** the real headset, its resets, and replay from a real log. The QuestNav library prints a Java "Unsafe" warning. Check it at the next upgrade.
* **Deploy:** the first real deploy, and removing old autos. Keep controller IDs, profiles and logs out of the public repo.

## Field geometry

The official 2027 field is still pending. A synthetic layout checks an elevated, tilted tag through live loading, JSON and replay. A beta WPILib position (x, y, yaw) becomes (length/2 − x, width/2 − y, yaw + 180°) at the blue corner. The raw layout stays centered. The tag lookup uses the blue corner on both alliances. Only an alliance-specific target gets a red flip.

The [Limelight API](https://docs.limelightvision.io/docs/docs-limelight/apis/complete-networktables-api) describes both wpiblue topics as blue-origin. The tests feed both camera formats and round-trip a Quest mount on blue and red. Confirm actual firmware, map and MegaTag2 orientation on the robot. Quest uses our most recent reset as its reference.

When the official field comes out:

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

* In [WPILib beta 1](https://github.com/wpilibsuite/allwpilib/tree/v2027.1-1.0-beta), the robot's monotonic time, NetworkTables' local time stamps and AdvantageKit's log time all come from the same steady clock in nanoseconds. No offset is needed. Replay restores the logged loop times.
* CTRE queues wheel positions and yaw in the same sample with one timestamp and individual validity bits. The average delay includes only valid, finite signals aged −2 to 30 ms, with small negative delays clamped to zero. Non-increasing sample times break yaw continuity. REV and simulation use the logged loop time. The real scheduler retains normal timing. Only replay disables pacing. The drive uses measured loop seconds for discretization.
* Reset indications apply to the whole sampled batch. The software ignores raw yaw in that batch, integrates plausible wheel rotation and establishes a new sensor baseline. A gap above 50 ms with reset evidence discards the rotation step. Otherwise a slow loop keeps a plausible wrapped yaw change or uses cumulative wheel travel. During the next 80 ms it uses wheels and rejects implausible changes above 2° plus twice the physical angular speed times elapsed seconds. The physical bound uses nominal wheel speed divided by chassis radius, independent of the slider.
* For power checks, compare `Drive/PhoenixReset` and `Drive/UptimeDropped` against `Heading/PigeonUptimeSec` and `Heading/UptimeValid`. Check `Heading/PowerDataValid` before interpreting Pigeon voltage and sticky faults. Compare controller voltage and brownout state. A full process restart loses the in-memory heading.
* The [Limelight](https://docs.limelightvision.io/docs/docs-limelight/apis/complete-networktables-api) puts its total delay (capture plus processing, in ms) at index 6 of its pose array. The code subtracts it once from the time the value was published. `ArrivalSeconds` is when the robot read it, and `AgeSeconds` is the difference.
* QuestNav (commit 172dc43) sends a capture time in nanoseconds, which the code converts to seconds. The robot must host NetworkTables. Older headset apps without capture times fall back to receive time, which is less accurate.
* `ClockTest` and `QuestClientTest` check the units with made-up values. Real firmware, network jitter, CTRE sample ages and QuestNav timing still need checking on the robots.

### Auto selection and the dashboard

* In [beta 1](https://github.com/wpilibsuite/allwpilib/blob/v2027.1-1.0-beta/wpilibj/src/main/java/org/wpilib/framework/OpModeRobot.java), picking an OpMode in the Driver Station creates it, and un-picking closes it. The name is also logged so replay can look up the auto's start. Keep the auto files with any log you plan to replay.
* [DriverStationDisplay](https://github.com/wpilibsuite/allwpilib/blob/v2027.1-1.0-beta/wpilibj/src/main/java/org/wpilib/driverstation/DriverStationDisplay.java) shows the text lines. Replay skips it. Check the real colors and line lengths on the Driver Station.
* The validator checks the Elastic tab, field topic, blue-wall setting and Ready box. The robot publishes Pose2d values directly. Set AdvantageScope v27.0.0-beta-2 to blue wall too. Check both viewers by hand.
* The active OpMode now runs its periodic callback before robotPeriodic. Our start callback queues the command until the logged controls, alliance and selection have been read. The scheduler still runs once before outputs. On disable, disabledStart cancels commands and stops the motors.

### Replay with AdvantageKit 27.0.0-beta-1

We explicitly keep uncompressed `.wpilog` for recording and replay. Logger and LogTable use `getTimestampNanos()`. WPILib data records still use `getTimestamp()` in nanoseconds. Keep CTRE signal latency in seconds. The [beta reader](https://github.com/Mechanical-Advantage/AdvantageKit/blob/v27.0.0-beta-1/akit/src/main/java/org/littletonrobotics/junction/wpilog/WPILOGReader.java) still fills the last table and returns false at EOF. [CompleteReplay](src/main/java/frc/robot/CompleteReplay.java) delivers it once. Replay waits for the receiver queue. CheckLog compares the full list of cycle timestamps, including the final one, plus selection, pose and velocity. It also compares Elastic's robot pose with the estimator at every change.

In new logs look for `DriverStation/RobotMode`, `DriverStation/GameData`, `DriverStation/Joystick1/IsGamepad` and `ButtonsAvailable`, `RealOutputs/Logger/DataReceivers/QueuedCycles`, `SystemStats` and `RealOutputs/AlertGroups`. The validator still uses Enabled and FMSAttached plus our own Xbox inputs. AdvantageKit handles WPILib Tunables automatically. Our raw NT panel entries still go through logged inputs and stay closed in replay. Power distribution logging is opt-in. We have no configured power module, so it stays off.

### The "four-metre error" that wasn't (before round four)

![Measured field pose and logged target from the original blue run](docs/blue-vision.svg)

An early blue run looked four metres off. The robot actually drove from (2, 2, 0°) to X = 2.492 m, almost exactly the 2.5 m target. The PathPlanner editor saves positions measured from the field **center** and rotated 180°, so (6.27, 2.035, 180°) in the editor is (2, 2, 0°) from the blue corner. Comparing numbers from the two systems made it look wrong. The library converts them correctly.
