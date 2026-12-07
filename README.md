# Team 7768 · 2027 Systemcore robot

One Java application runs the REV test chassis and the CTRE competition chassis. The controller keeps its own identity and wiring file across code deployments. Desktop simulation starts without hardware.

**[Desktop validation passed](VALIDATION.md). Both chassis still need [commissioning](COMMISSIONING.md).** Start with wheels clear, optional devices off and **00 Hold** selected. A fault alert can appear while the robot continues driving.

## Build and run

Open this directory as the project. Use JDK 25 and the included Gradle 9.4.1 wrapper. Install the [WPILib alpha 8 tools](https://github.com/wpilibsuite/allwpilib/releases/tag/v2027.0.0-alpha-8) and the matching 2027 Driver Station for hardware work. A network connection is needed to populate a fresh Gradle cache.

```powershell
# On the original development PC a private Temurin JDK is already here.
# On another PC point JAVA_HOME at its JDK 25 instead.
$env:JAVA_HOME = (Resolve-Path '.tools\jdk-25.0.5.1+2').Path
.\gradlew.bat clean build verifySystemcore
.\validate.ps1
```

The default build enables PathPlanner when the [pinned local binary](third_party/pathplanner/README.md) is present. Force either mode with `-Ppathplanner=true` or `-Ppathplanner=false` on build, run or deploy. The wrapper never fetches the fork. Other dependencies still need a populated cache. Optional Java and tests live under `src/pathplanner` and `src/pathplannerTest`. Without the adapter, an alert reports PathPlanner is off. Drive, **00 Hold**, vision, logging and the gated relative checkout remain available.

`validate.ps1` selects the private JDK when present. It builds and tests both modes, lists deployment destinations, runs deployment dry runs, simulates five scenarios and compares every pose and velocity change against replay. It never deploys. See [results and the original target plot](VALIDATION.md).

Use `.\gradlew.bat run` for continuous desktop operation or add `-PsimGui` to request the simulation GUI. This GradleRIO removed `simulateJava`. Keep extensions off for replay. Clear `AKIT_LOG_PATH` to return to SIM.

### Pinned development stack

| Component | Version | Basis |
|---|---|---|
| WPILib, GradleRIO, Commands v3 | 2027.0.0-alpha-8 | [GradleRIO](https://plugins.gradle.org/plugin/org.wpilib.GradleRIO/2027.0.0-alpha-8) and [WPILib changes](https://docs.wpilib.org/en/latest/docs/yearly-overview/yearly-changelog.html) |
| Phoenix 6 | 26.70.0-alpha-2 | [CTRE Systemcore release and firmware notes](https://github.com/wpilibsuite/SystemcoreTesting/blob/main/CTR-Phoenix.md) |
| REVLib | 2027.0.0-alpha-9 | [REV release notes](https://github.com/wpilibsuite/SystemcoreTesting/blob/main/REV.md) and [vendor manifest](https://software-metadata.revrobotics.com/REVLib-2027.json) |
| AdvantageKit and AutoLog | 27.0.0-alpha-7 | [Official release and skeleton](https://github.com/Mechanical-Advantage/AdvantageKit/releases/tag/v27.0.0-alpha-7) |

Alpha 8 shares the `2027_alpha7` vendor compatibility directory. Keep that value in the preferences, settings and vendor manifests. The [Systemcore matrix](https://github.com/wpilibsuite/SystemcoreTesting) groups alpha 7 and 8 together. REV's newer alpha 9 manifest targets that same directory. The Phoenix version number is intentional. All 14 resolved release archives target `linuxsystemcore`, including both vendors and AdvantageKit. Use the regular Phoenix library. AdvantageKit handles replay.

These are development builds. Recheck the matrix, controller image, firmware, Driver Station and CANivore package together before installing or upgrading. Run validation after every stack change. Neither 2026 project is a build dependency.

## Select and deploy

* **TEST** starts from [TEST.properties](config/TEST.properties). Supply the native drive port.
* **COMPETITION** starts from [COMPETITION.properties](config/COMPETITION.properties). Verify the original CANivore name `Steve` or select a confirmed native port.
* **SIM** is automatic on desktop without a replay path. It uses TEST geometry and never constructs real devices.
* **REPLAY** uses the identity, limits, camera definitions and inputs in a log from this project. Desktop hardware outputs are disconnected.

Copy the appropriate template to `config/TEST.local.properties` or `config/COMPETITION.local.properties`. Local copies are ignored by Git. Both shipped templates deliberately fail validation until bound to a controller. Each controller must have a stable, distinct lowercase 32-digit hexadecimal `/etc/machine-id`. Verify this on the delivered image and again after reimaging. If missing or shared, leave the robot disabled and adapt the identity check to a verified unique controller identifier before use.

With only the intended team 7768 controller reachable, follow the [Systemcore SSH instructions](https://docs.wpilib.org/en/latest/docs/software/systemcore-info/systemcore-ssh.html). Substitute its verified address for `robot.local` if needed. Run the first command, finish editing the local file, then run the remaining commands. Change the profile filename for COMPETITION.

```powershell
ssh systemcore@robot.local 'cat /etc/machine-id'
# Set controller to that value and verify robot, driveBus and every optional setting.
scp .\config\TEST.local.properties systemcore@robot.local:/home/systemcore/7768.properties
ssh systemcore@robot.local 'cat /home/systemcore/7768.properties'
.\gradlew.bat deploy
```

Normal deploy sends the same application to either controller and leaves that file alone. Restart or redeploy after changing it. Verify the console and `Setup/Properties` before enabling. Missing files, duplicate or unknown keys, invalid ports, SIM on hardware and controller mismatches inhibit startup. There is no automatic chassis detection. The binding guards against copying another controller's file. The person provisioning the file must still select the right chassis. Never switch identities to diagnose a missing device.

## Drive behavior and faults

Select **Drive** for teleop and **00 Hold** for a stationary auto. Use USB 0. Negated axes 1, 0 and 2 request forward, left and counterclockwise turn. Red reverses translation. Unknown alliance uses blue. TEST keeps the linear 0.02 deadband. COMPETITION keeps the 0.1 radial deadband, squared magnitude and 0.7 twist scaling before deadband and signed squaring. The frame is blue origin, +X forward, +Y left, positive yaw counterclockwise. Module order is FL, FR, BL, BR.

* The Commands v3 scheduler renews requests each cycle. Disable, loss of DS attachment, missing requests, a disconnected teleop stick, nonfinite requests or an invalid loop interval (outside 0 < dt ≤ 100 ms) stop output. Center controls before reconnecting.
* Driver slew defaults off. Optional `acceleration` and `braking` (m/s²) control the field translation vector. Braking applies when the requested change opposes travel. `angularAcceleration` is in rad/s². Disable, stop, a missing driver request or a path command clears driver slew history. Paths bypass driver slew. `speedFraction` scales driver ceilings and wheel desaturation. It does not retime paths. Use conservative path constraints.
* The robot converts to robot-relative speeds at commit, discretizes, desaturates, optimizes and cosine-scales. `Drive/RequestedFieldRelative` identifies the request frame. `Drive/Limited` is robot-relative.
* **Faults do not disable the whole drivetrain.** Configuration failures retry in the background. A returning device can resume while enabled. Watch Team7768 alerts, `Drive/Incomplete`, bus counters and stale odometry. TEST checks native bus status and live sensor traffic continuously. COMPETITION optimizes Pigeon and Talon bus use after successful configuration, including subsequent configuration retries.
* `Drive/Faults` records decoded names. Hardware and sensor alerts require 0.5 s of continuous fault. Current limiting, undervoltage and brownout stay in the log. `Drive/FaultCounts/<name>` counts new occurrences across devices. Raw Phoenix words are logged in `Drive/PhoenixFaultWords` for firmware verification. The example motor uses the same fault classification and requires valid telemetry.
* Odometry validity bits 0–3 represent wheels and bit 4 represents yaw. Missing yaw uses wheel twist. With at least two valid wheel deltas the code fits rigid motion by least squares and estimates missing wheel travel. Returning encoders rebase to avoid double counting. Accuracy degrades with slip and multiple losses. Inspect `Drive/Valid`, `DebouncedValid` and `Dropped`.
* **TEST only** stops both motors of a module after 0.5 s of invalid absolute angle, then requires 0.5 s of valid angle before resuming. See `Drive/StoppedModules`. The other modules keep receiving requests. Disable if motion is unsafe.

* TEST uses WPILib native bus diagnostics. The pinned REVLib alpha 9 still exposes `getOutputCurrent()`. The two callers use `Sparks.getMotorCurrent()`, which isolates that vendor spelling. CTRE bus diagnostics enter the shared log as plain values.

## Pre-match pose

Select the auto and alliance while disabled. Inspect `Pose/SelectedAuto`, `FreshVision`, `LastFixAge` (seconds, −1 if none), `CameraCount`, `HasAutoStart`, `DistanceToAutoStart` (metres), `HeadingErrorDegrees` and `ErrorToAutoStart` (estimated minus start, X/Y/yaw). Recorded outputs appear under `RealOutputs`.

1. **UNSEEDED** starts at the optional blue `startPose=x,y,yaw` in metres and degrees, default origin. Teleop without a seed warns and retains odometry. Button 8 adjusts heading to driver forward, including while disabled. It preserves translation and eligibility for either seed.
2. **VISION** wins when a trusted MegaTag1 fix arrived during this disabled period. A multi-tag fix, single tag under 2 m with ambiguity ≤0.15, or two cameras agreeing within 150 ms, 0.2 m and 5° qualifies. The first such fix resets pose. Five consistent trusted observations can correct a later displacement over 0.3 m or 10°. Smaller errors fuse normally.
3. **AUTO_FALLBACK** applies the selected file start on every run lacking fresh disabled vision, even following a previous vision run. The freshness flag clears at enable. Physically place the robot at that start. Odometry alone cannot check placement after fallback. Hold and relative checkout have no fixed start. Alliance comes from the logged driver input. PathPlanner resets only write `Auto/Reset`.

A disabled placement warning defaults to 0.5 m or 15° (`autoStartMetres`, `autoStartDegrees`). At enable the robot logs pre-fallback distance and checks the resulting estimate. If still outside tolerance, `autoStartMode=hold` selects stationary Hold for that run. Default `run` bounds the graph feedback vector to 1 m/s and yaw correction to 90°/s until near the active segment and heading. Adjust `autoCorrectionMps` and `autoCorrectionDegPerSec`. These are correction limits. Verify physical stopping distance. Watch `Pose/StartOutsideTolerance`, `AutoHeld` and `CorrectionLimited`.

While enabled, individual errors above 2 m or 60° are rejected. Persistent absolute errors above 0.3 m or 10° are checked against capture-time odometry. Five distinct offsets within 0.3 m and 10° of their mean in one second can correct the current moving pose. Smaller in-gate observations continue normal fusion. Relative sources cannot seed. Watch `Pose/VisionReseeds` and `Pose/ResetCount`.

## Making a new auto

1. Install the [Commands v3 fork GUI v2027.0.0-alpha-7-dev-12](https://github.com/JosephTLockwood/pathplanner/releases/tag/v2027.0.0-alpha-7-dev-12). This project pins **PathPlannerLib 2027.0.0-alpha-7-commandsv3-2**. The [official compatibility matrix](https://github.com/wpilibsuite/SystemcoreTesting) and [official 2027 AutoBuilder](https://github.com/mjansen4857/pathplanner/blob/2027/pathplannerlib/src/main/java/com/pathplanner/lib/auto/AutoBuilder.java) still led to Commands v2 at review time. Keep the local JAR, source and licenses together. The archived upstream manifest is for provenance. Avoid the incompatible -1 build, v2 vendordep and old 2025.0 files.
2. Open the **frc2027 project root**. The GUI reads [settings.json](src/main/deploy/pathplanner/settings.json). Use the matching field background. The example uses the fork's 16.54 × 8.07 m rotational reference. See the new season field procedure below. The library converts the GUI's rotated, centre-origin coordinates to blue origin.
3. Draw a short blue path with a known first pose, low speed and a stopped endpoint. Create an auto with a single entry node, add the path and set the intended starting pose. Leave **Reset Odometry** off if shown. The graph editor can also mark `startingPoseInitialized` when saving. Robot code ignores library resets either way. Save the 2027.1 `.path` and `.auto` under `src/main/deploy/pathplanner/paths` and `autos`. Register future events in `Paths.registerNamedCommands` before discovery.
4. Run `.\validate.ps1`. It loads every deployed path and auto with the pinned library and exercises the two checkout routines. Then run `.\gradlew.bat run -PsimGui` and select **your new auto** in disabled autonomous mode. Confirm pose, alliance, trajectory, target and stop on both alliances before hardware use. Restart after editing files. Each valid file is its own OpMode. The alpha 8 simulated DS constructs the selected OpMode while disabled. No separate chooser is needed. Invalid files raise an alert and are skipped.
5. Inspect `.\gradlew.bat listDeployFiles`, then deploy to the intended controller. The whole `src/main/deploy` tree goes under `/home/systemcore/deploy`. Back up local edits. Retired files remain until explicitly removed, so check for stale autos. Verify selection and starting pose again and follow [commissioning](COMMISSIONING.md).

**Checkout routines.** Each file selection builds a new command at enable. `Test - Forward 0.5m` starts at (2, 2, 0°) on blue or (14.54, 6.07, 180°) on red. It drives forward 0.50 m at up to about 0.50 m/s. `Checkout 0.5 m (relative)` requires `testAuto=true`. Its built-in two-second velocity profile follows the initial heading, then allows 0.25 s to settle. Neither routine checks for obstacles.

**Control and models.** The build filters the fork's GraphController classes out of the runtime JAR. Our replacement uses PPHolonomicDriveController with translation and yaw P = 5. It tracks a moving point on the active segment and retains the graph's waypoint handoffs, branches, events and wheel setpoint generation. GUI preview dynamics can differ. Compare `Auto/Trajectory`, `Auto/Waypoint`, `Auto/TargetPose` and `Drive/Pose`. Wheel torque currents become signed resistive voltage alongside existing velocity control. `pathFeedforwardScale` ranges from 0 to 1, default 0.5 for TEST/SIM and 1 for COMPETITION. Check `Auto/TorqueCurrent` and `Drive/FeedforwardVolts` on the chassis.

Runtime models come from `Paths.model`. COMPETITION uses 74.088 kg, 6.883 kg·m², COF 1.2, Kraken X60 FOC and Tuner geometry, gearing, speed and slip current. GUI settings describe this chassis. The 0.90 m drawing envelope and default acceleration and angular constraints are provisional. Measure them before planning clearances. TEST and SIM use NEO, ±0.432 m, 6.75 reduction, 0.3191858136 m circumference and 4.4196 m/s. Measure TEST mass, inertia, traction and current limit. The model temporarily borrows competition mass, inertia and COF and assumes 40 A.

## Cameras, QuestNav and replay

Both real templates ship with sensors optional and off. TEST used two active Limelights and QuestNav in 2026. COMPETITION had different camera tuning. Follow the commented examples in each template.

* Set `cameras=limelight-left,limelight-right` and define each `camera.NAME=factor,device` for a mount stored on the camera. Alternatively use `factor,forward,left,up,roll,pitch,yaw` in metres and degrees to publish `camerapose_robotspace_set`. Check the actual transform and tag map. Use fixed mounts.
* TEST uses factor 300 and `linear.NAME=0.02`, `angular.NAME=0.06`. COMPETITION uses 60 and defaults 0.02 m / 0.04 rad. Standard deviations scale by factor × mean distance squared / tag count. MegaTag1 reads `botpose_wpiblue` with raw fiducials. NT timestamps are converted from ns and total latency subtracted once. The queue sorts for 60 ms. Later arrivals can still fuse inside the one-second history window, even after newer Quest observations. Malformed, stale, duplicate, tilted, elevated and weak single-tag frames are filtered.
* `mt2.NAME=true` publishes `robot_orientation_set` each loop and uses `botpose_orb_wpiblue` only while enabled. Translation uncertainty is multiplied by 50 and yaw has zero weight. Pipeline switching defaults off. With `switchModes.NAME=true`, set `disabledPipeline.NAME` explicitly (0–9, default 0). A connected camera without a usable disabled pose for ten seconds raises an alert. The robot publishes `/Tunables/Vision/CalibrateLimelights` with default false. True requests disabled pipeline 0 and IMU seed mode 1 on switching cameras. Enable returns to pipeline 0 and IMU mode 0.

* `quest=on` enables the [pinned QuestNav source](third_party/questnav/README.md). [Upstream Systemcore guidance](https://questnav.gg/docs/next/getting-started/systemcore-2027/) describes alpha-compatible source. We found no published matching vendordep. Verify headset compatibility on hardware. Default `questMount=0.254,0.0254,0.1651,0,0,180` is robot to headset in metres and degrees. Disabled pushes the transformed estimate at 4 Hz. Every estimator reset, including repeated heading changes and enabled vision recovery, triggers alignment on the next connected cycle. Watch `Quest/AlignedReset`. Enabled tracking supplies timestamped robot poses through the inverse mount with standard deviations 0.02 m, 0.02 m and 0.035 rad. Inspect `Quest/Mode`, `Push`, tracking and fusion results.
* In [SIM.properties](config/SIM.properties), `simVision=true` generates noisy multi-tag observations from independently integrated truth starting at the blue checkout pose. Use blue for this example. With vision off, verify `AUTO_FALLBACK` on either alliance. Restart between scenarios. Ideal wheel motion does not model traction, latency or current limits.

Use a supported logging USB drive and verify the AdvantageKit default `/U/logs` destination on the image. Check writer alerts. NT4 remains available live. See [AdvantageKit Systemcore notes](https://github.com/wpilibsuite/SystemcoreTesting/blob/main/AdvantageKit.md) for media and alpha limitations. Open WPILOG files in a compatible AdvantageScope. Compare `Drive/Measured`, `Drive/Times`, `Drive/Yaw`, `Drive/Positions`, currents, voltages, bus errors, utilization and dropped samples with `RealOutputs/Drive` pose, measured chassis velocity, requests, limits and module targets. The setup log includes the controller ID.

```powershell
$env:AKIT_LOG_PATH = (Resolve-Path '.\my-match.wpilog').Path
.\gradlew.bat run
Remove-Item Env:AKIT_LOG_PATH
```

The sibling `_replay.wpilog` contains `ReplayOutputs`. Preserve original logs and use matching code and log schemas. Old 2026 logs use different timestamps and inputs. Desktop SIM writes under `logs/`. Keep the matching auto files and library versions with the log. Replay reads logged configuration, DS, drive, calibration, camera and Quest inputs without opening hardware.

## Add and transfer a mechanism

1. Copy the structure of `ExampleMotor`. Give the mechanism its own Commands v3 requirement, logged inputs, real IO and a disconnected or simulated IO. Keep bus, installed flag, IDs, measured settings and limits in configuration. Validate collisions on the mechanism bus as devices are added.
2. Create hardware only for an installed real device. Read before scheduling, renew outputs each loop, stop on missing data, disable, cancellation and close. Bind a command only after reviewing current limits, direction, travel limits and interlocks for the actual mechanism.
3. The example accepts `motor=OFF` or the actual brushless SPARK MAX ID on `mechanismBus`. It has no driver binding and uses stored device settings. `runVolts` illustrates ownership. Its disconnected implementation stays off in SIM and replay. Verify the hardware settings before using it.
4. Use the same dedicated native mechanism port and ID plan on both robots wherever possible. Enable on TEST, tune, record and replay, then merge the validated code. Disable the mechanism in TEST, restart and verify. Power down, move the assembly, controllers and wiring, check termination and enable the same IDs in COMPETITION. Redeploy and repeat low-output checks. No chassis branch belongs in the mechanism.


## New season field

Install the official alpha-8 WPILib Field JSON (including AprilTags) as
`src/main/deploy/pathplanner/field.json`. Without it we retain the example
16.54 × 8.07 m practice dimensions. Setup records the loaded dimensions for replay.
Verify field length, width, origin and rotational symmetry. Open the matching
GUI field, regenerate navgrid.json, inspect every path on both alliances and
repeat validation with updated expectations. The supplied grid checks dimensions
only. It has no obstacles and is unsuitable for obstacle avoidance.

## Pre-match checklist

1. In the DS OpMode dropdown select the auto while disabled. Verify the alliance,
   name, drive status and actual placement. Hold has no start. Readiness is advisory.
2. Check pose source, age, last accepted tag count, connected cameras and Quest.
   READY requires current disabled vision and placement within tolerance. CHECK
   calls for a manual check. NOT_READY identifies missing prerequisites. Resolve
   unexpected warnings before enabling.
3. MOVE is the translation to start in the driver's view. Positive forward goes
   away from your wall. Positive left goes to your left. ERROR heading is estimate
   minus target. With no fix, verify placement physically before using fallback.
4. Optional Elastic display. Save your layout first. Use Ctrl+O to import
   [elastic-layout.json](dashboard/elastic-layout.json), connect to team 7768 and
   select Pre-match. The Field widget reads Pose2d Robot and Pose2d[] Start under
   /AdvantageKit/RealOutputs/Dashboard/Field. Empty Start means no target.
   Keep Blue Wall coordinates. Rebuilt is a provisional background and widget
   dimensions are illustrative. Check the field and bumper sizes on the actual robots.
   Use the DS for selection. The dashboard also works without planner files.
