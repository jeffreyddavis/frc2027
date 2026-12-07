# Team 7768 · 2027 Systemcore robot

[Developer guide](docs/DEVELOPER.md) · [Printable field setup](docs/FIELD_SETUP.md) · [Driver guide](docs/DRIVER.md) · [Season field package](src/main/java/frc/robot/field/README.md)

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

`validate.ps1` selects the private JDK when present. It builds and tests all four combinations of planner and QuestNav support, lists deployment destinations, runs deployment dry runs, simulates seven scenarios including alignment and manual placement and compares every pose and velocity change against replay. It never deploys. See [results and the original target plot](VALIDATION.md).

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
* `Drive/Faults` records named device signals. Hardware and sensor alerts require 0.5 s of continuous fault. Current limiting, undervoltage and brownout stay in the log. `Drive/FaultCounts/<name>` counts new occurrences across devices. Raw Phoenix words are logged in `Drive/PhoenixFaultWords` for firmware verification. The example motor uses the same fault classification and requires valid telemetry.
* Odometry validity bits 0–3 represent wheels and bit 4 represents yaw. Missing yaw uses wheel twist. With at least two valid wheel deltas the code fits rigid motion by least squares and estimates missing wheel travel. Returning encoders rebase to avoid double counting. Accuracy degrades with slip and multiple losses. Inspect `Drive/Valid`, `DebouncedValid` and `Dropped`.
* **TEST only** zeros steering immediately on invalid absolute angle. It stops both motors of a module after 0.5 s of invalid absolute angle, then requires 0.5 s of valid angle before resuming. See `Drive/StoppedModules`. The other modules keep receiving requests. Disable if motion is unsafe.

* TEST uses WPILib native bus diagnostics. The pinned REVLib alpha 9 still exposes `getOutputCurrent()`. The two callers use `Sparks.getMotorCurrent()`, which isolates that vendor spelling. CTRE bus diagnostics enter the shared log as plain values.

## Pit controls

Driver bindings use printed labels. Pressing only 8 should log 128. USB 0 accepts connected devices with axes 0–2 except recognized Xbox controllers. Unusual classifications warn. Set `driverStick=strict` to require UNKNOWN and gamepad=false.

Alpha 8 uses Utility for the **Test controls** OpMode. A recognized Xbox on USB 1
can interrupt Drive only with explicit teleop opt-in. FMS blocks all Xbox actions.
Release controls to arm and hold one binding at a time. See the [Xbox controls](docs/DEVELOPER.md#part-10-the-xbox-test-controller) and [joystick bindings](docs/DRIVER.md#joystick-buttons).
Run `.\gradlew.bat buttonDocs` to refresh bindings and source lines after edits.

## Pre-match pose

Select the auto and alliance while disabled. Inspect `Pose/SelectedAuto`, `FreshVision`, `LastFixAge` (seconds, −1 if none), `CameraCount`, `HasAutoStart`, `DistanceToAutoStart` (metres), `HeadingErrorDegrees` and `ErrorToAutoStart` (estimated minus start, X/Y/yaw). Recorded outputs appear under `RealOutputs`.

1. **UNSEEDED** starts at the origin. Teleop keeps odometry. The notice is informational with no cameras. Button 8 sets driver-forward heading on a teleop press or a disabled tap released before two seconds. Enabling before release loses the tap. A large disabled change clears fresh vision or manual placement while preserving the seed label.
2. **MANUAL** comes from explicit blue `startPose=x,y,yawDegrees` at boot, a two-second disabled hold of button 8 at the selected auto start, or [disabled dashboard actions](COMMISSIONING.md#move-cameras-and-quest-between-robots). It protects this placement through the next enable. A hold with no start leaves pose alone.
3. **VISION** takes precedence. Trust multi-tag MT1, a close single tag (under 2 m and ambiguity at most 0.15) while disabled, or disabled cameras agreeing within 150 ms, 0.2 m and 5°. Initial seeding needs five mutually agreeing capture-time offsets in one second. Their circular heading mean handles wrap. Later agreeing observations renew freshness without a reset. Five trusted fixes can replace MANUAL. At rest (all measured wheels below 0.05 m/s), a mean beyond the refinement thresholds can correct small placement errors only with close tags and after the cooldown.
4. **AUTO_FALLBACK** uses the selected alliance start when this enable has neither fresh disabled vision nor a current manual placement. Check placement physically. A retained state label alone grants no freshness. Hold and both relative checkouts lack a fixed start. PathPlanner reset requests only write `Auto/Reset`.

A disabled placement warning defaults to 0.5 m or 15° (`autoStartMetres`, `autoStartDegrees`). At enable the robot logs pre-fallback distance and checks the resulting estimate. If still outside tolerance, `autoStartMode=hold` selects stationary Hold for that run. Default `run` bounds the graph feedback vector to 1 m/s and yaw correction to 90°/s until near the active segment and heading. Adjust `autoCorrectionMps` and `autoCorrectionDegPerSec`. These are correction limits. Verify physical stopping distance. Watch `Pose/StartOutsideTolerance`, `AutoHeld` and `CorrectionLimited`.

Enabled frames inside the innovation gate fuse at capture time. Only gated-out trusted absolute evidence can relocate. For Limelight this requires multi-tag MT1. Five distinct consistent offsets must span at least 0.3 s within one second, with measured spin below the configured ceiling at capture. A reset applies the mean field error to the current pose, preserving travel, and requests Quest realignment. See `Pose/VisionReseeds` and `Pose/ResetCount`.

## Making a new auto

1. Install the [Commands v3 fork GUI v2027.0.0-alpha-7-dev-12](https://github.com/JosephTLockwood/pathplanner/releases/tag/v2027.0.0-alpha-7-dev-12). This project pins **PathPlannerLib 2027.0.0-alpha-7-commandsv3-2**. The [official compatibility matrix](https://github.com/wpilibsuite/SystemcoreTesting) and [official 2027 AutoBuilder](https://github.com/mjansen4857/pathplanner/blob/2027/pathplannerlib/src/main/java/com/pathplanner/lib/auto/AutoBuilder.java) still led to Commands v2 at review time. Keep the local JAR, source and licenses together. The archived upstream manifest is for provenance. Avoid the incompatible -1 build, v2 vendordep and old 2025.0 files.
2. Open the **frc2027 project root**. The GUI reads [settings.json](src/main/deploy/pathplanner/settings.json). Use the matching field background. The example uses the fork's 16.54 × 8.07 m rotational reference. See the new season field procedure below. The library converts the GUI's rotated, centre-origin coordinates to blue origin.
3. Draw a short blue path with a known first pose, low speed and a stopped endpoint. Create an auto with a single entry node, add the path and set the intended starting pose. Leave **Reset Odometry** off if shown. The graph editor can also mark `startingPoseInitialized` when saving. Robot code ignores library resets either way. Save the 2027.1 `.path` and `.auto` under `src/main/deploy/pathplanner/paths` and `autos`. Register future events in `Paths.registerNamedCommands` before discovery.
4. Run `.\validate.ps1`. It loads every deployed path and auto with the pinned library and exercises the checkout routines. Then run `.\gradlew.bat run -PsimGui` and select **your new auto** in disabled autonomous mode. Confirm pose, alliance, trajectory, target and stop on both alliances before hardware use. Restart after editing files. Each valid file is its own OpMode. The alpha 8 simulated DS constructs the selected OpMode while disabled. No separate chooser is needed. Invalid files raise an alert and are skipped.
5. Inspect `.\gradlew.bat listDeployFiles`, then deploy to the intended controller. The whole `src/main/deploy` tree goes under `/home/systemcore/deploy`. Back up local edits. Deployment mirrors only the planner subtree with deletion enabled. Keep unrelated files outside it and verify retired autos disappear. Verify selection and starting pose again and follow [commissioning](COMMISSIONING.md).

**Checkout routines.** Each file selection builds a new command at enable. `Test - Forward 0.5m` starts at (2, 2, 0°) on blue or (14.54, 6.07, 180°) on red. It drives forward 0.50 m at up to about 0.50 m/s. `Checkout 0.5 m (relative)` requires `testAuto=true`. Its built-in two-second velocity profile follows the initial heading, then allows 0.25 s to settle. No checkout routine checks for obstacles.

**Control and models.** The build filters the fork's GraphController classes out of the runtime JAR. Our replacement uses PPHolonomicDriveController with translation and yaw P = 5. It tracks a moving point on the active segment and retains the graph's waypoint handoffs, branches, events and wheel setpoint generation. GUI preview dynamics can differ. Compare `Auto/Trajectory`, `Auto/Waypoint`, `Auto/TargetPose` and `Drive/Pose`. Wheel torque currents become signed resistive voltage alongside existing velocity control. `pathFeedforwardScale` ranges from 0 to 1, default 0.5 for TEST/SIM and 1 for COMPETITION. Check `Auto/TorqueCurrent` and `Drive/FeedforwardVolts` on the chassis.

Runtime models come from `Paths.model`. COMPETITION uses 74.088 kg, 6.883 kg·m², COF 1.2, Kraken X60 FOC and Tuner geometry, gearing, speed and slip current. GUI settings describe this chassis. The 0.90 m drawing envelope and default acceleration and angular constraints are provisional. Measure them before planning clearances. TEST and SIM use NEO, ±0.432 m, 6.75 reduction, 0.3191858136 m circumference and 4.4196 m/s. Measure TEST mass, inertia, traction and current limit. The model temporarily borrows competition mass, inertia and COF and assumes 40 A.

## Cameras, QuestNav and replay

Both real templates ship with sensors optional and off. TEST used two active Limelights and QuestNav in 2026. COMPETITION had different camera tuning. Follow the commented examples in each template.

* Use `camera.NAME=factor,forward,left,up,roll,pitch,yaw` (metres, degrees) for each fixed mount. `device` uses the stored camera transform and raises an informational notice. See `MountSource`. Missing heartbeat warns after two seconds. A connected camera without a usable disabled pose warns after ten seconds.
* Both templates show the former TEST tuning (300, 0.02, 0.06). The former COMPETITION definitions used 60, 0.02, 0.04. Measure on each chassis. Start with `cameras=` empty and `quest=off` if needed.
* `mt2.NAME=true` publishes orientation. Enabled matching prefers orbital translation during slow turns and MT1 during fast turns. One update uses MT1 heading when available. Orbital yaw always has zero independent weight. Only MT1 supplies independent fix time. See [practice checks](PRACTICE.md) for association limits.
* `switchModes.NAME` defaults false. When enabled, verify all three indices. `/Tunables/Vision/CalibrateLimelights` requests the configured calibration pipeline while disabled and IMU mode 1. Clear it after calibration. Enabling selects the configured enabled pipeline and IMU mode 0.
* `quest=on` enables the [pinned QuestNav source](third_party/questnav/README.md). [Upstream Systemcore guidance](https://questnav.gg/docs/next/getting-started/systemcore-2027/) describes alpha-compatible source. We found no published matching vendordep. Verify headset compatibility on hardware. Default `questMount=0.254,0.0254,0.1651,0,0,180` is robot to headset in metres and degrees. Disabled pushes the transformed estimate at 4 Hz. Every estimator reset, including repeated heading changes and enabled vision recovery, triggers alignment on the next connected cycle. Watch `Quest/AlignedReset`. Enabled tracking supplies timestamped robot poses through the inverse mount with standard deviations 0.02 m, 0.02 m and 0.035 rad. Inspect `Quest/Mode`, `Push`, tracking and fusion results.
* In [SIM.properties](config/SIM.properties), `simVision=true` generates noisy multi-tag observations from independently integrated truth starting at the blue checkout pose. Use blue for this example. With vision off, verify `AUTO_FALLBACK` on either alliance. Restart between scenarios. Ideal wheel motion does not model traction, latency or current limits.

Use a supported logging USB drive and verify the AdvantageKit default `/U/logs` destination on the image. Check writer alerts. NT4 remains available live. See [AdvantageKit Systemcore notes](https://github.com/wpilibsuite/SystemcoreTesting/blob/main/AdvantageKit.md) for media and alpha limitations. Open WPILOG files in a compatible AdvantageScope. Compare `Drive/Measured`, `Drive/Times`, `Drive/Yaw`, `Drive/Positions`, currents, voltages, bus errors, utilization and dropped samples with `RealOutputs/Drive` pose, measured chassis velocity, requests, limits and module targets. The setup log includes the controller ID.

```powershell
$env:AKIT_LOG_PATH = (Resolve-Path '.\my-match.wpilog').Path
.\gradlew.bat run
Remove-Item Env:AKIT_LOG_PATH
```

The sibling `_replay.wpilog` contains `ReplayOutputs`. Preserve original logs and use matching code and log schemas. Old 2026 logs use different timestamps and inputs. Desktop SIM writes under `logs/`. Keep the matching auto files and library versions with the log. Replay reads logged configuration, DS, named selection, pose controls, drive, calibration, camera and Quest inputs without opening hardware.

## Add and transfer a mechanism

1. Copy the structure of `ExampleMotor`. Give the mechanism its own Commands v3 requirement, logged inputs, real IO and a disconnected or simulated IO. Keep bus, installed flag, IDs, measured settings and limits in configuration. Validate collisions on the mechanism bus as devices are added.
2. Create hardware only for an installed real device. Read before scheduling, renew outputs each loop, stop on missing data, disable, cancellation and close. Bind a command only after reviewing current limits, direction, travel limits and interlocks for the actual mechanism.
3. The example accepts `motor=OFF` or the actual brushless SPARK MAX ID on `mechanismBus`. It has no driver binding and uses stored device settings. `runVolts` illustrates ownership. Its disconnected implementation stays off in SIM and replay. Verify the hardware settings before using it.
4. Use the same dedicated native mechanism port and ID plan on both robots wherever possible. Enable on TEST, tune, record and replay, then merge the validated code. Disable the mechanism in TEST, restart and verify. Power down, move the assembly, controllers and wiring, check termination and enable the same IDs in COMPETITION. Redeploy and repeat low-output checks. No chassis branch belongs in the mechanism.


## New season field

FieldGeometry selects the season provider, then navgrid field_size, then the
16.54 × 8.07 m practice fallback. Check Field/Source and resolve mismatches.
After kickoff install the provider and independent reference layout. Follow
[geometry validation](VALIDATION.md#field-geometry). Update each Limelight’s own
field map because botpose uses the map on the camera. Swap the Elastic Field
background and verify Blue Wall coordinates. Check provider symmetry and any `fieldSymmetry` override (rotational or mirrored), regenerate
the navgrid in the GUI and inspect every path on both alliances. The shipped grid
contains no obstacles. Update the simulation expectations and rerun validation.

## Pre-match checklist

1. In the DS OpMode dropdown select the auto while disabled. Verify the alliance,
   name, drive status and actual placement. Hold has no start. Readiness is advisory.
2. Check pose source, age, last accepted tag count (clears after 0.5 s), connected cameras and Quest.
   READY requires current disabled vision and placement within tolerance. CHECK
   calls for a manual check. NOT_READY identifies missing prerequisites. Resolve
   unexpected warnings before enabling. With a complete drive away from FMS, Drive, Test controls or no selection shows neutral TELEOP. FMS requires an auto selection. Incomplete drive always shows NOT_READY. The Elastic Ready box is green only for READY. Read the DS reason for all other states.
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

## Final alignment and path response

Enable `testAuto=true` for **Checkout align 0.5 m**. It follows Checkout from
the measured start, turns to +90° relative at the half-metre endpoint and holds.
Use `Align.toPose(drive, targetSupplier, drive.config.align())` and inspect
`outcome()`. Wrap scoring with `Align.thenIfAligned(align, next)`. Only SUCCESS
passes. TIMEOUT, INTERRUPTED and NO_LOCALIZATION stop. A zero-output loop separates
alignment from the next action. With cameras, success needs a seed and recent
absolute fix throughout settling. Without cameras it permits odometry alone,
including UNSEEDED. Check `Align/OdometryOnly`. Never infer physical accuracy
from odometry-only success.

The pinned GraphFollower reads `drive.measured()` at initialization and seeds its
previous chassis and module setpoint from that velocity. This remains unchanged.
The replacement graph controller uses a moving lookahead with zero trajectory
velocity at its feedback hook. The entire graph velocity is feedback, so these are also path limits. The pinned GraphWaypoint exposes angular acceleration. The guard allows the larger of that value and the configured angular rate, including the GUI default of 720°/s². It exposes no translation acceleration. Raise correctionAcceleration explicitly for faster paths. Auto/CorrectionLimited reports clipping by the shared limiter. Braking toward zero passes immediately. Wheel feasibility limits still apply. The placement cap and shared field-axis correction
limiter run there, before the fork generates wheel setpoints and torque feedforward.
Checkout limits its P correction separately from its triangular profile and keeps
the total speed cap. Reductions toward zero pass immediately. Align uses the same
helper. The fused pose stays unsmoothed. Driver shaping, speed ceilings and optional
teleop slew are unchanged.

## Practice settings

Optional local properties apply to both robots. Values below are **starting points
for practice tuning**. Check units, timing, mounts and measured errors before
changing thresholds. Keep only one entry per key. Remove per-camera keys when
removing the corresponding name.

| Keys in order | Defaults | Meaning |
|---|---|---|
| `visionGateMetres`, `visionGateDegrees` | 2, 60 | Historical innovation limits |
| `reseedMetres`, `reseedDegrees`, `reseedFrames` | 0.3, 10, 5 | Pairwise offset agreement and minimum distinct frames |
| `refineMetres`, `refineDegrees` | 0.05, 2 | Disabled stationary correction |
| `refineMaxDistance`, `refineMinInterval`, `seedWindowSeconds` | 4 m, 1 s, 1 s | Tune stationary range, reset cooldown and disabled agreement window |
| `visionExpiry`, `visionFuture`, `visionHold` | 1, 0.02, 0.06 s | History age (maximum 1.5 s), future tolerance, reorder hold |
| `reseedMaxDegPerSec` | 90 | Recovery and paired MT2 preference spin ceiling |
| `visionSpinGain`, `visionAgeGain` | 0.25 per rad/s, 1 per s | Additive uncertainty inflation above unity |
| `singleTagHeading`, `mt2MatchSeconds` | 3, 0.010 s | Single-tag MT1 heading multiplier and same-camera matching tolerance |
| `questLinear`, `questAngular`, `questResetWait` | 0.02 m, 0.035 rad, 0.25 s | Relative noise and reset guard. Unconfirmed alignment increases both deviations fivefold |
| `mt2Linear.NAME` | 1.0 | Tune MT2 translation deviation multiplier |
| `calibrationPipeline.NAME` | 0 | Verify the device index when switching |
| `testController` | false | Explicit Xbox opt-in for Drive teleop away from FMS |
| `testSpeedFraction` | 0.25 | Tune test speed ceiling in (0, 1] |
| `enabledPipeline.NAME` | 0 | Camera pipeline index 0–9 when switching |
| `correctionAcceleration`, `correctionAngularAcceleration` | 3 m/s², 6 rad/s² | Autonomous feedback increases |
| `alignTranslationP`, `alignHeadingP` | 5, 5 per s | Field translation and wrapped heading gains |
| `toleranceMetres`, `toleranceDegrees` | 0.03, 2 | Final pose bounds |
| `settleMps`, `settleDegPerSec`, `settleSeconds` | 0.05, 5, 0.25 | Measured motion bounds and continuous dwell |
| `alignTimeout`, `alignMaxFixAge` | 2, 1 s | Deadline and absolute localization age |
| `alignMaxMps`, `alignMaxDegPerSec` | 1.5, 180 | Alignment speed limits |
| `readyFixAge`, `readyMetres`, `readyDegrees` | 2 s, 0.15 m, 5° | Advisory readiness thresholds |
| `posePreset.NAME` | none on hardware | Measured blue x, y, degrees. SIM defines Side for validation |

The Gradle switch `-Pquestnav=vendored` is the default. Use `off` to omit the
client. `vendordep` is reserved for a future compatible adapter. See the
[upgrade checklist](third_party/questnav/README.md). The runtime `quest` property
still defaults to off. See [practice validation](PRACTICE.md) before field use.
