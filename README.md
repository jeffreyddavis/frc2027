# Team 7768 · 2027 robot code

[Developer guide](docs/DEVELOPER.md) · [Field setup card](docs/FIELD_SETUP.md) · [Driver guide](docs/DRIVER.md) · [Commissioning](COMMISSIONING.md) · [Practice tests](PRACTICE.md) · [Validation results](VALIDATION.md)

This is the 2027 robot program for FRC Team 7768. One Java program runs **two different robots**, and it can also run on a laptop as a simulation with no robot at all:

| Name in the code | Robot | Drive hardware |
|---|---|---|
| TEST | Our practice and defense robot | REV SPARK MAX motor controllers, CTRE CANcoders and Pigeon 2 |
| COMPETITION | Our match robot | CTRE Kraken (Talon FX) motors on a CANivore named "Steve", CTRE CANcoders and Pigeon 2 |
| SIM | A simulated robot on your laptop | None. It copies the TEST robot's size |

It uses the new **Systemcore** controller and the 2027 WPILib **beta 1** release. Other teams are welcome to read it and borrow ideas.

> **Status:** the code builds, and all of its desktop tests and simulations pass ([results](VALIDATION.md)). It has **not** been run on either real robot yet. Before driving, follow [commissioning](COMMISSIONING.md). For the first enable, put the robot on blocks with the wheels off the ground and pick the **00 Hold** auto.

## Which document do I need?

| You are… | Read |
|---|---|
| Setting up a laptop, a robot, cameras, autos or buttons | [Developer guide](docs/DEVELOPER.md) (step by step) |
| Checking a robot before its first drive | [Commissioning checklist](COMMISSIONING.md) |
| Testing cameras and driving on a practice field | [Practice tests](PRACTICE.md) |
| Placing the robot before a match | [Field setup card](docs/FIELD_SETUP.md) |
| Driving | [Driver guide](docs/DRIVER.md) |
| Wondering what the automatic tests check | [Validation results](VALIDATION.md) |
| An AI coding assistant | [AGENTS.md](AGENTS.md) |

## Quick start

The installer asks for 64-bit Windows 11. You need **JDK 25**, the [WPILib 2027 beta 1 tools](https://github.com/wpilibsuite/allwpilib/releases/tag/v2027.1-1.0-beta) and an internet connection the first time (to download libraries). The [developer guide](docs/DEVELOPER.md) has the full install list.

Open PowerShell in this folder and run:

```powershell
.\gradlew.bat build
.\validate.ps1
```

`build` compiles the code and runs the tests. `validate.ps1` does a much bigger check: it builds four different versions of the program, runs seven simulated matches and compares each one against a replay of its own log. It never sends anything to a robot. See [VALIDATION.md](VALIDATION.md) for what it checks.

To drive the simulated robot on your laptop:

```powershell
.\gradlew.bat run -PsimGui
```

`run` starts the simulation and `-PsimGui` opens the WPILib simulation window, where you can pick an OpMode and enable the robot.

## Software versions

FRC software for 2027 is still in early testing, and versions must match each other exactly. These are the versions this code is built and tested with. Don't upgrade one piece on its own.

| Software | Version | Notes |
|---|---|---|
| WPILib, GradleRIO, Commands v3 | 2027.1-1.0-beta | [WPILib changes](https://docs.wpilib.org/en/latest/docs/yearly-overview/yearly-changelog.html) |
| Phoenix 6 (CTRE) | 27.0.0-beta-1 | [CTRE Systemcore notes](https://github.com/wpilibsuite/SystemcoreTesting/blob/main/CTR-Phoenix.md) |
| REVLib | 2027.0.0-beta-1 | [REV notes](https://github.com/wpilibsuite/SystemcoreTesting/blob/main/REV.md) |
| AdvantageKit | 27.0.0-beta-1 | [Release](https://github.com/Mechanical-Advantage/AdvantageKit/releases/tag/v27.0.0-beta-1) |
| AdvantageScope | v27.0.0-beta-2 | Select the blue wall origin for our logs |
| PathPlannerLib | 2027.0.0-alpha-7-commandsv3-2 | A community build for Commands v3. See [the PathPlanner notes](third_party/pathplanner/README.md) |
| QuestNav | Source pinned to commit 172dc43 | No 2027 library was published yet. See [the QuestNav notes](third_party/questnav/README.md) |

Things to know about these versions:

* Use Systemcore image **2027.1.x**, FIRST Driver Station **2027.1.0-beta**, Phoenix firmware **27.0.x**, SPARK firmware **27.0.1** and CANivore packages matched to the image. See the [Systemcore compatibility table](https://github.com/wpilibsuite/SystemcoreTesting).
* WPILib installs in the `2027` folder. The project and vendor files use `2027.1-1`. Keep all four beta vendordeps together.
* Before upgrading anything, check that table, the controller image, motor firmware, Driver Station and CANivore package together. Then run `.\validate.ps1` again.
* There is no official beta PathPlanner release yet. Our pinned fork passed the graph auto tests with our controller. Keep the checked-in Kraken GUI settings and use only the matching graph editor. See the [known limits](third_party/pathplanner/README.md). The program also works **without PathPlanner**. Add `-Ppathplanner=false` to any build, run or deploy command to leave it out. You still get driving, 00 Hold, vision, logging and the built-in test drive.
* QuestNav can be left out the same way with `-Pquestnav=off`.
* Neither of our 2026 robot programs is needed to build this one.

## How the program knows which robot it is on

The same program is deployed to both robots. Each robot has a small **profile** file that says which robot it is and what is plugged in. The profile lives on the robot at `/home/systemcore/7768.properties`. Deploying code doesn't change it.

* Templates are in the config folder: [TEST.properties](config/TEST.properties) and [COMPETITION.properties](config/COMPETITION.properties). Copy one to `config/TEST.local.properties` or `config/COMPETITION.local.properties` and edit the copy. Git ignores the `.local` copies.
* Each profile contains the robot controller's unique ID (from `/etc/machine-id`). If the ID doesn't match the controller, the program refuses to start. That stops a TEST profile from being used on the COMPETITION robot by mistake.
* The program also refuses to start if a setting is misspelled, listed twice, or has a bad value. The Driver Station shows `Startup inhibited:` and the reason.
* The templates ship **unfinished on purpose** (the ID says `REPLACE_WITH_ETC_MACHINE_ID`), so nobody can deploy them without filling them in.
* There is no automatic robot detection. The person who writes the profile chooses the robot.

[Developer guide Part 4](docs/DEVELOPER.md) walks through making and sending a profile. In short:

```powershell
ssh systemcore@robot.local 'cat /etc/machine-id'
# Put that ID in config\TEST.local.properties, then:
scp .\config\TEST.local.properties systemcore@robot.local:/home/systemcore/7768.properties
.\gradlew.bat deploy
```

## How driving works

* Pick **Drive** for teleop and **00 Hold** for an auto that stays still.
* Drive is field-relative. The left Xbox stick or flight stick moves the robot, and right X or twist turns it. Translation flips once for red. Unknown alliance defaults to blue.
* TEST uses flight stick deadbands of 0.025 radial and 0.02 turn or 0.08 for both on Xbox, cubic blending and two layers of rate limiting. COMPETITION uses a 0.1 deadband, squared response and 0.7 turn input. The [developer guide](docs/DEVELOPER.md) explains the rates.
* Inside our program and in our logs, field coordinates always start at the **blue** alliance wall: +X points away from blue, +Y points left when standing at blue, and positive angles are counterclockwise. Wheel modules are always listed front left, front right, back left, back right.
* The robot stops driving if it is disabled, loses the Driver Station, loses the selected driver in teleop, or gets a bad command. Center the stick before plugging it back in.
* **A fault does not shut down the whole drivetrain.** If one device fails, the others keep working, and the code keeps trying to set up the missing one. Watch the Driver Station warnings and disable yourself if the robot isn't safe.
* On the TEST robot only, if a wheel's angle sensor stops working for half a second, that wheel stops itself. It starts again after half a second of good data.
* Speed and acceleration can be limited in the profile. See [Settings](#practice-settings).

## How the robot knows where it is

Before a match the robot sits on the field, powered and disabled, for about a minute. During that time the cameras look at AprilTags and work out where the robot is. The auto's starting position is only a backup.

The Driver Station POSE line shows where the current position came from:

| Source | Meaning |
|---|---|
| UNSEEDED | Nothing has set the position yet. Driving still works. |
| MANUAL | Someone set it by hand: by holding Xbox Menu or active flight stick button 8 for 2 seconds while disabled (uses the selected auto's start), with a `startPose` in the profile, or from the dashboard. |
| VISION | The cameras set it. This beats MANUAL. Five camera frames that agree within one second are needed first. |
| AUTO_FALLBACK | When autonomous started, there was no fresh camera or manual position, so the robot assumed it was exactly on the auto's start. |

More details:

* **PathPlanner never resets the robot's position.** If an auto asks to reset odometry, the request is ignored and logged as `Auto/Reset`.
* Using Xbox A, TEST stick 2 or COMPETITION stick 8 sets which way is "forward" (0° on blue, 180° on red). A tap while disabled that changes the heading more than 10° also clears any camera or manual position, so it must be set again.
* While enabled, cameras keep correcting the position. A big jump is only accepted after several frames agree.
* **Placement guard.** If the robot is more than 0.5 m or 15° from the auto's start when autonomous begins, it either slows its corrections (the default, `autoStartMode=run`) or stays still (`autoStartMode=hold`). See `Pose/StartOutsideTolerance` and `Pose/AutoHeld` in the log.

Both profiles use one field pose. The software heading integrates wheel rotation while yaw is missing or settling after a reboot. It resumes using yaw differences after 80 ms of stable data. No hardware zero is needed. Wheel slip can still cause drift.

COMPETITION ignores `motor=50` with a warning. The spindexer stays off. Startup logs include `Setup/Properties` even if parsing fails. Keep these logs private.

## Controllers

| Controller | USB slot | Used for |
|---|---|---|
| Xbox | 1 preferred, then lowest Xbox slot | Drive on or off FMS. Full configured speed regardless of slider or triggers |
| Configured joystick | First matching slot when no Xbox is present | Drive using axes 0–2 and axis 3 for the live wheel cap |
| Xbox | 1 only | Utility → Test controls, off FMS only |

* Center translation and turn within 0.06 on the flight stick or within the Xbox deadband (0.08 TEST, 0.10 COMPETITION) and release reset and Xbox Menu or stick 8 for 100 ms after connecting, changing devices or entering Drive. Invalid input stops manual motion. Check `Driver/Selected` and `Driver/CenteredAndReady`.
* With the slider fully back, centered or fully forward the limit is 0%, 50% or 100% of the configured maximum. Autonomous ignores driver controls.
* Flight stick labels start at 1. Button 8 alone reads 128. Xbox A uses bit 0.
* The button tables live in the [driver guide](docs/DRIVER.md#joystick-buttons) and [developer guide](docs/DEVELOPER.md#part-10-the-xbox-test-controller). They are generated from the code. After changing a button, run `.\gradlew.bat buttonDocs`.

## Making a new auto

The [developer guide, Part 9](docs/DEVELOPER.md) has the step-by-step version. The key facts:

1. Use the [PathPlanner GUI v2027.0.0-alpha-7-dev-12](https://github.com/JosephTLockwood/pathplanner/releases/tag/v2027.0.0-alpha-7-dev-12) from the Commands v3 fork. Other GUI versions save files this library can't read. Avoid the `-1` build, the v2 vendordep and old 2025 files.
2. Open this project's root folder in the GUI. It reads [settings.json](src/main/deploy/pathplanner/settings.json).
3. Draw on the **blue** side. The code flips paths for red. Keep **Reset Odometry off**.
4. Files save to `src/main/deploy/pathplanner/paths` and `autos`. Each auto becomes its own OpMode in the Driver Station list.
5. Run `.\validate.ps1`. It loads every path and auto. Then test in simulation on both alliances before trying it on a robot.
6. Deploy. Deploy deletes old files in the robot's pathplanner folder, so removed autos disappear.

Built-in test routines:

* **Test - Forward 0.5m** starts at (2, 2, 0°) on blue and drives forward 0.5 m at about 0.5 m/s.
* **Checkout 0.5 m (relative)** and **Checkout align 0.5 m** only appear when `testAuto=true`. They drive half a metre from wherever the robot is. The align version then turns 90° and holds. None of the test routines check for obstacles.

How paths are followed: our replacement controller uses a holonomic controller with P = 5 for position and heading. Compare `Auto/TargetPose` with `Drive/Pose` in the log. The planner's robot model (mass, inertia, motor and gearing) is set in `Paths.model`. The COMPETITION numbers come from Tuner X. The TEST numbers are still estimates and need measuring.

## Cameras, QuestNav and logs

Both robots start with **no cameras and QuestNav off**. Either robot must work without them. Cameras and QuestNav are developed on TEST and then moved to COMPETITION by changing the two profiles only. [Developer guide Parts 6 to 8](docs/DEVELOPER.md) explain how.

* Each Limelight is listed by name in `cameras=` and gets a line `camera.NAME=trust,forward,side,up,roll,pitch,yaw` (metres and degrees). The code sends that position to the camera. Check it in the Limelight web page's 3D view.
* `mt2.NAME=true` also uses the Limelight's MegaTag2 mode.
* `quest=on` turns on QuestNav, with `questMount=` for where the headset sits. QuestNav follows the robot's motion but can't find the robot on the field by itself.
* The robot warns when a camera stops talking for 2 seconds, or sees no usable tags for 10 seconds while disabled.

**Logs.** The robot logs everything with AdvantageKit to a USB stick (default `/U/logs`). We keep uncompressed `.wpilog` files. In AdvantageScope v27.0.0-beta-2 choose the **blue wall** coordinate system for both alliances. Simulation logs use unique `akit_sim_*.wpilog` names in the `logs` folder so Windows never needs to rename an open file. **Replay** reruns the code against a saved log, which lets you test a fix without the robot:

```powershell
$env:AKIT_LOG_PATH = (Resolve-Path '.\my-match.wpilog').Path
.\gradlew.bat run
Remove-Item Env:AKIT_LOG_PATH
```

Replay writes a new file ending in `_replay.wpilog`. Use the same code version and auto files as the original match. Use beta logs for this build. Replay of alpha or 2026 logs is unsupported.

## Adding a mechanism

[ExampleMotor](src/main/java/frc/robot/ExampleMotor.java) is a pattern to copy. It is one SPARK MAX on its own CAN bus, turned off unless the profile says `motor=` followed by its CAN ID.

1. Copy the pattern: its own command requirement, logged inputs, a real version and a "not installed" version.
2. Put the CAN bus, IDs and limits in the profile, not in Java, so the mechanism can move between robots.
3. Keep mechanisms on a separate CAN bus from the drivetrain (`mechanismBus=`). Use the same bus and IDs on both robots where possible.
4. Only bind a button after checking current limits, direction and travel limits on the real mechanism.
5. Develop it on TEST. When it moves to COMPETITION, turn it off in the TEST profile, turn it on in the COMPETITION profile, and test at low power again.

## New season field

When the 2027 field is released, the field size and AprilTag positions need updating. Until then the code uses the navgrid's field size, or 16.54 × 8.07 m.

[Developer guide Part 13](docs/DEVELOPER.md) and the [field package notes](src/main/java/frc/robot/field/README.md) explain how to drop in Mechanical Advantage's FieldConstants file. Then check it against the official drawings using the steps in [Validation: Field geometry](VALIDATION.md#field-geometry). Also:

* Upload the new field map to every Limelight. Cameras use their own map.
* Check whether the field is rotated (the default) or mirrored. Set `fieldSymmetry` if needed.
* Update the Elastic field picture, regenerate the navgrid in the PathPlanner GUI, and check every path on both alliances.

## Lining up on a target (for programmers)

[Align](src/main/java/frc/robot/Align.java) drives to a target pose and reports how it went. Use `Align.toPose(drive, targetSupplier, drive.config.align())`, then `Align.thenIfAligned(align, next)` to run the next action only if alignment succeeded. The outcome is SUCCESS, TIMEOUT, INTERRUPTED or NO_LOCALIZATION. With cameras configured, SUCCESS also needs a recent camera fix. Without cameras it can succeed on wheel odometry alone (`Align/OdometryOnly`), which may not be accurate on the real field.

## Practice settings

All of these go in a robot's profile. Leave them out to use the default. **Each setting may appear only once.** When you remove a camera from `cameras=`, also remove every setting ending in that camera's name.

These defaults are starting points. Change them only after looking at logs from practice ([PRACTICE.md](PRACTICE.md)).

**Driving and testing**

| Setting | Default | What it does |
|---|---|---|
| `speedFraction` | 1 | Top speed as a fraction (0.2 = 20%). Use a low value for first tests |
| `acceleration`, `braking` | TEST 7 and 15, COMPETITION off | Driver translation rates in m/s² |
| `angularAcceleration` | TEST 12, COMPETITION off | Driver turn rate change in rad/s² |
| `fastTurn` | false | TEST and SIM only, selects 4π instead of π rad/s |
| `driverStickNames` | T.16000M,T16000M | Comma-separated parts of device names. Matching ignores case. Check `Configuration/DriverStickNames`. |
| `driverStick` | any | Both policies require a configured name match. `strict` additionally requires UNKNOWN and gamepad false |
| `testController` | retired | A true value shows a startup notice. Test functions always require off-field Utility |
| `testSpeedFraction` | 0.25 | Speed limit for Xbox test driving, from more than 0 up to 1 |
| `testAuto` | false (true in SIM) | Shows the two relative checkout autos |

**Starting position and autonomous**

| Setting | Default | What it does |
|---|---|---|
| `startPose` | none | A fixed blue-origin start, `x,y,degrees` |
| `posePreset.NAME` | none on robots | Named positions for the dashboard, `x,y,degrees`. SIM defines `Side` |
| `autoStartMode` | run | `run` slows corrections when placement is off. `hold` stays still |
| `autoStartMetres`, `autoStartDegrees` | 0.5, 15 | How far off is "off" |
| `autoCorrectionMps`, `autoCorrectionDegPerSec` | 1, 90 | Correction speed limits while off |
| `correctionAcceleration`, `correctionAngularAcceleration` | 3 m/s², 6 rad/s² | How fast autonomous corrections may grow |
| `pathFeedforwardScale` | 0.5 TEST and SIM, 1 COMPETITION | How much of PathPlanner's motor torque estimate to use, 0 to 1 |
| `fieldSymmetry` | from the field file (rotational) | `rotational` or `mirrored` |
| `readyFixAge`, `readyMetres`, `readyDegrees` | 2 s, 0.15 m, 5° | Limits for a green READY |

**Cameras** (replace NAME with the camera's name)

| Setting | Default | What it does |
|---|---|---|
| `cameras` | empty | Comma-separated camera names |
| `camera.NAME` | required for each camera | Trust factor then forward, side, up, roll, pitch, yaw. `device` uses the position stored on the camera |
| `linear.NAME`, `angular.NAME` | 0.02, 0.04 | Base uncertainty in metres and radians. Bigger means less trust |
| `mt2.NAME`, `mt2Linear.NAME` | false, 1.0 | Use MegaTag2, and how much to trust its position |
| `switchModes.NAME` | false | Let the code change pipelines |
| `disabledPipeline.NAME`, `enabledPipeline.NAME`, `calibrationPipeline.NAME` | 0 | Pipeline numbers 0 to 9 |

**Vision tuning** (advanced)

| Setting | Default | What it does |
|---|---|---|
| `visionGateMetres`, `visionGateDegrees` | 2, 60 | While enabled, frames farther than this from the current estimate aren't blended in. Several agreeing frames can still trigger a big correction |
| `reseedMetres`, `reseedDegrees`, `reseedFrames` | 0.3, 10, 5 | How closely frames must agree before a big correction |
| `refineMetres`, `refineDegrees` | 0.05, 2 | Smallest correction while disabled and still |
| `refineMaxDistance`, `refineMinInterval`, `seedWindowSeconds` | 4 m, 1 s, 1 s | Tag distance limit, time between corrections, agreement window |
| `visionExpiry`, `visionFuture`, `visionHold` | 1, 0.02, 0.06 s | How old a frame may be (at most 1.5 s), how far in the future, how long to wait for late frames |
| `reseedMaxDegPerSec` | 90 | No big corrections while spinning faster than this |
| `visionSpinGain`, `visionAgeGain` | 0.25 per rad/s, 1 per s | Trust less while spinning or when frames are old |
| `singleTagHeading`, `mt2MatchSeconds` | 3, 0.010 s | Extra heading doubt for one tag, MegaTag2 matching window |
| `questLinear`, `questAngular`, `questResetWait` | 0.02 m, 0.035 rad, 0.25 s | QuestNav uncertainty and reset wait |

**Lining up** (`Align`)

| Setting | Default | What it does |
|---|---|---|
| `alignTranslationP`, `alignHeadingP` | 5, 5 | How hard it corrects |
| `toleranceMetres`, `toleranceDegrees` | 0.03, 2 | How close counts as lined up |
| `settleMps`, `settleDegPerSec`, `settleSeconds` | 0.05, 5, 0.25 | How still, and for how long |
| `alignTimeout`, `alignMaxFixAge` | 2, 1 s | Give-up time, and how old a camera fix may be |
| `alignMaxMps`, `alignMaxDegPerSec` | 1.5, 180 | Speed limits |

## Build options

| Option | Values | Default |
|---|---|---|
| `-Ppathplanner=` | `true`, `false` | `true` when the [pinned PathPlanner jar](third_party/pathplanner/README.md) is present |
| `-Pquestnav=` | `vendored`, `off`, `vendordep` | `vendored`. `vendordep` is reserved for a future official library |

Add them to any `gradlew.bat` command, for example `.\gradlew.bat deploy -Ppathplanner=false`.
