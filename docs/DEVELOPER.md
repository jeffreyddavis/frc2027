# Danny’s guide to the 7768 robot

Start with the desktop check. Work on one chassis at a time. Keep identities, private profiles and robot logs off GitHub. The [field card](FIELD_SETUP.md) and [driver sheet](DRIVER.md) can travel with the team.

## Set up Windows once

1. Install Git for Windows and OpenSSH Client.
2. Install [WPILib alpha 8](https://github.com/wpilibsuite/allwpilib/releases/tag/v2027.0.0-alpha-8) and its matching Driver Station. Keep the pinned vendor versions in the [build guide](../README.md).
3. Install a 64-bit JDK 25. Put its bin directory first on PATH. Open a new PowerShell window.
4. Install the Windows [PathPlanner dev 12 fork](https://github.com/JosephTLockwood/pathplanner/releases/tag/v2027.0.0-alpha-7-dev-12). Keep the supplied Java library.
5. Install Elastic from the WPILib tools (alpha 10 dashboard). Save your layout before importing the [team layout](../dashboard/elastic-layout.json).
6. Install [AdvantageScope](https://docs.advantagescope.org/overview/installation/) for live NT4 and saved WPILOG files.
7. Clone from a writable parent directory. Run the remaining commands from the project root. Set JAVA_HOME again in new shells if needed.

```powershell
git clone https://github.com/jeffreyddavis/frc2027.git
Set-Location frc2027
$env:JAVA_HOME = Split-Path (Split-Path (Get-Command javac.exe).Source)
javac -version
.\validate.ps1
```

8. Check for Java 25 and BUILD SUCCESSFUL through the final standalone replay. The [validator](../validate.ps1) builds all four planner and Quest combinations. It lists deploy destinations without transferring files. Each of six simulations must match replay pose and velocity changes. Only the future official layout comparison should skip today. See [results](../VALIDATION.md). Fix the first failing task before deploying.

## Code map

Follow one loop from inputs through pose, commands and output. See [AGENTS.md](../AGENTS.md) for ownership. Each link opens the source.

| Class | Responsibility |
|---|---|
| [Main](../src/main/java/frc/robot/Main.java) | Starts the WPILib application. |
| [Robot](../src/main/java/frc/robot/Robot.java) | Registers modes, orders the loop and gates output. |
| [RobotConfig](../src/main/java/frc/robot/RobotConfig.java) | Validates identity and properties. |
| [Controls](../src/main/java/frc/robot/Controls.java) | Captures replayable HID inputs and formats binding rows. |
| [DriverControls](../src/main/java/frc/robot/DriverControls.java) | Maps the stick and heading gesture. |
| [TestControls](../src/main/java/frc/robot/TestControls.java) | Gates Xbox commands and owns their lifetime. |
| [Dashboard](../src/main/java/frc/robot/Dashboard.java) | Shows selection and pose on the DS and Elastic. |
| [Readiness](../src/main/java/frc/robot/Readiness.java) | Classifies placement and computes driver directions. |
| [ReadyConfig](../src/main/java/frc/robot/ReadyConfig.java) | Holds advisory thresholds. |
| [Notices](../src/main/java/frc/robot/Notices.java) | Publishes shared alerts. |
| [Drive](../src/main/java/frc/robot/Drive.java) | Owns odometry, pose fusion and wheel requests. |
| [DriveIO](../src/main/java/frc/robot/DriveIO.java) | Defines the hardware boundary. |
| [DriveIORev](../src/main/java/frc/robot/DriveIORev.java) | Runs TEST. |
| [DriveIOCTRE](../src/main/java/frc/robot/DriveIOCTRE.java) | Runs COMPETITION. |
| [DriveIOSim](../src/main/java/frc/robot/DriveIOSim.java) | Supplies desktop motion. |
| [RecoveringDrive](../src/main/java/frc/robot/RecoveringDrive.java) | Retries failed hardware construction. |
| [Retry](../src/main/java/frc/robot/Retry.java) | Schedules configuration retries. |
| [Sparks](../src/main/java/frc/robot/Sparks.java) | Wraps REV calls. |
| [TunerConstants](../src/main/java/frc/robot/TunerConstants.java) | Stores competition module settings. |
| [FaultNames](../src/main/java/frc/robot/FaultNames.java) | Classifies device faults. |
| [ExampleMotor](../src/main/java/frc/robot/ExampleMotor.java) | Illustrates an optional mechanism. |
| [PosePanel](../src/main/java/frc/robot/PosePanel.java) | Applies manual placement. |
| [PoseSeeder](../src/main/java/frc/robot/PoseSeeder.java) | Tracks trust, resets and fallback. |
| [Vision](../src/main/java/frc/robot/Vision.java) | Processes timestamped camera and headset observations. |
| [VisionConfig](../src/main/java/frc/robot/VisionConfig.java) | Holds fusion thresholds. |
| [Disagreement](../src/main/java/frc/robot/Disagreement.java) | Checks camera pairs. |
| [QuestIO](../src/main/java/frc/robot/QuestIO.java) | Selects a headset adapter. |
| [QuestIOVendored](../src/questnav/java/frc/robot/QuestIOVendored.java) | Talks to the pinned client. |
| [QuestSource](../src/main/java/frc/robot/QuestSource.java) | Coordinates pushes and tracking. |
| [FieldGeometry](../src/main/java/frc/robot/field/FieldGeometry.java) | Supplies field dimensions, layout and alliance conversion. |
| [FieldProvider](../src/main/java/frc/robot/field/FieldProvider.java) | Loads a field description. |
| [AutoSource](../src/main/java/frc/robot/AutoSource.java) | Isolates optional file autos. |
| [Paths](../src/pathplanner/java/frc/robot/Paths.java) | Discovers and connects planner routines. |
| [GraphController](../src/pathplanner/java/com/pathplanner/lib/path2/GraphController.java) | Replaces graph feedback in the pinned fork. |
| [Correction](../src/main/java/frc/robot/Correction.java) | Limits autonomous feedback increases. |
| [Checkout](../src/main/java/frc/robot/Checkout.java) | Drives the short relative test. |
| [Align](../src/main/java/frc/robot/Align.java) | Settles at a target and gates follow-up actions. |
| [AlignConfig](../src/main/java/frc/robot/AlignConfig.java) | Holds alignment limits. |
| [CompleteReplay](../src/main/java/frc/robot/CompleteReplay.java) | Delivers the final log cycle. |

## Commission TEST (REV)

Read the [wiring table and acceptance checks](../COMMISSIONING.md). Back up device settings. Match the controller image and firmware to the pinned stack. Keep only this robot reachable. Substitute its verified SSH address if `robot.local` differs.

1. Read the controller ID. Check that it is unique and stable after reboot. Copy the template only if the private file is absent.

```powershell
ssh systemcore@robot.local 'cat /etc/machine-id'
if (!(Test-Path .\config\TEST.local.properties)) { Copy-Item .\config\TEST.properties .\config\TEST.local.properties }
notepad .\config\TEST.local.properties
```

2. In the private copy replace the value at [TEST.properties → controller, line 2](../config/TEST.properties#L2) with the 32 lowercase hex digits. Keep `robot=TEST`.
3. Trace the drive wire. At [TEST.properties → driveBus, line 3](../config/TEST.properties#L3) enter the verified native port CAN_S0 through CAN_S4, for example `driveBus=CAN_S2`.
4. Uncomment `speedFraction=0.2` at [TEST.properties → speedFraction, line 10](../config/TEST.properties#L10). Leave cameras empty, Quest off, motor OFF and testAuto false. Save once per key.
5. With power isolated, secure the chassis on blocks with all wheels clear. Restore power while disabled.
6. Back up any previous controller profile. Send the file and deploy. Repeat this step after each profile edit. Normal code deploy preserves the private file. Confirm program restart.

```powershell
scp .\config\TEST.local.properties systemcore@robot.local:/home/systemcore/7768.properties
.\gradlew.bat deploy
```

7. Select **00 Hold**. Verify TEST, bus, USB logging and clear drive status. Rotate wheels by hand while disabled. Check the logged distances and counterclockwise positive Pigeon 14.
8. Point each wheel straight ahead. Check zero absolute angle. Restore measured offsets on the CANcoders and saved steering settings on the SPARKs if lost. TEST has no Java offset list. Verify drive rotations and RPM. Check drive signs +, −, +, − in FL, FR, BL, BR order.
9. Assign a spotter to disable. Clear the wheels. Center USB 0. Select **Drive** and briefly enable. Try tiny forward, left and positive twist separately. Verify each corner steers and rolls the intended way. Disable immediately for inversion, oscillation or missing feedback.
10. Check disable and stick loss stop requests. Center before reconnecting. Complete the controlled signal-loss checks in commissioning.
11. Lower the disabled robot onto a clear floor. Start slow. Measure a straight metre, strafe, turn and stopping distance. Verify red and blue controls. Increase speed only after repeatable stops.
12. Open the USB log in AdvantageScope. Check Setup/Properties privately. Plot Drive/Pose on the field. Under RealOutputs compare Drive/RequestedField, RequestedRobot, Limited and MeasuredRobot in matching frames. Inspect Valid, Incomplete, StoppedModules and Faults. Save and replay a baseline.

## Commission COMPETITION (CTRE)

1. Isolate this controller. Repeat the backup and image checks. Read its own ID.

```powershell
ssh systemcore@robot.local 'cat /etc/machine-id'
if (!(Test-Path .\config\COMPETITION.local.properties)) { Copy-Item .\config\COMPETITION.properties .\config\COMPETITION.local.properties }
notepad .\config\COMPETITION.local.properties
```

2. Fill [COMPETITION.properties → controller, line 2](../config/COMPETITION.properties#L2) in the private copy. Keep COMPETITION. Uncomment the same reduced speed at [COMPETITION.properties → speedFraction, line 27](../config/COMPETITION.properties#L27). Leave optional devices off.
3. Install the CANivore USB package for this image. In Phoenix Tuner X Preview verify the exact bus name Steve. Keep `driveBus=CANivore:Steve` at [COMPETITION.properties → driveBus, line 3](../config/COMPETITION.properties#L3) only on that bus.
4. Check every ID and firmware version in Tuner. Front left steer is **30**. Pigeon is **13**. Check termination, utilization, faults and FusedCANcoder licensing on every steering controller.
5. Secure on blocks. Deploy while disabled.

```powershell
scp .\config\COMPETITION.local.properties systemcore@robot.local:/home/systemcore/7768.properties
.\gradlew.bat deploy
```

6. Verify restart, COMPETITION and Steve. Compare applied magnet offsets with the [corner table](../COMMISSIONING.md). Check zero straight ahead and positive yaw. Verify the **60 A steer stator limit**, feedback source and ratios in Tuner after configuration.
7. Repeat TEST steps 7–12 with these IDs. Check Phoenix signal rates and named faults against Tuner. Steering closes locally here. Verify recovery separately. Complete both chassis acceptance lists before full speed.

## Commission a fixed Limelight on either robot

1. Give each camera a unique NetworkTables name. Use limelight-left and limelight-right below. Start with just one.
2. Upload the correct event AprilTag map to **each camera**. Check tag IDs and blue origin. The robot layout cannot update camera botpose.
3. Record each AprilTag pipeline index in the camera UI. Verify tag poses there first.
4. In the private profile find [TEST.properties → cameras, line 6](../config/TEST.properties#L6) or [COMPETITION.properties → cameras, line 6](../config/COMPETITION.properties#L6). Change the empty line to `cameras=limelight-left`. Later use `cameras=limelight-left,limelight-right`. Add settings only for listed names.
5. Measure from robot center at floor level to the camera optical center. Enter forward, left, up in metres then roll, pitch, yaw in degrees. Stand behind the robot looking forward. A camera on your left has positive left. Check against tape with the robot facing blue +X and again after a quarter turn. Wrong signs cause heading-dependent offsets.
6. Replace the six mount placeholders at [TEST.properties → camera.limelight-left, line 23](../config/TEST.properties#L23) or [COMPETITION.properties → camera.limelight-left, line 10](../config/COMPETITION.properties#L10). Uncomment the line. Use the numeric syntax in the transfer example. Confirm the device transform agrees. Expect MountSource config.
7. Choose a starting factor. Historical TEST used 300 with linear 0.02 m and angular 0.06 rad. COMPETITION had provisional 60 and 0.02/0.04. Validate either choice from residuals. Bigger deviations reduce trust. Distance squared raises both and more tags reduce them.
8. Set `mt2.limelight-left=true` only after verifying orientation and both streams. Start `mt2Linear.limelight-left=1.0`. This scales MT2 translation deviation. A pair contributes once. At low spin it can combine MT2 translation with MT1 heading. MT2 alone has no heading weight and cannot refresh independent fix age.
9. Leave `switchModes.limelight-left=false` until indices are verified. Set disabledPipeline, enabledPipeline and calibrationPipeline for that suffix. All default to zero. Enable switching to send them. While disabled toggle `/Tunables/Vision/CalibrateLimelights` for calibration and IMU 1. Clear it to restore normal selection and IMU 0.
10. Send the profile and restart. On marked blue poses, log 15 seconds per camera and together. Expect five agreeing trusted frames in one second. Sit still for 60 seconds. Pose/RefineResets should stay at zero or one. Check clock, pipeline and mounts before tuning range, cooldown or window. Follow [stationary and moving checks](../PRACTICE.md).

### Read one camera in AdvantageScope

Expand Vision under the camera name. Raw Connected and HeartbeatNanos show traffic. Timestamps, Packets and Secondary identify queued samples and MT2. Under RealOutputs/Vision use the same name.

| Signal | How to use it |
|---|---|
| MountSource | Verify config or the transform saved on the device. |
| Observation | Plot the decoded blue pose against tape. |
| CaptureSeconds, ArrivalSeconds, AgeSeconds | Compare image time, polling time and their difference. Subtract latency once. |
| Residual | Compare with capture-time odometry in X, Y and wrapped yaw. Missing history can give NaN. |
| StdDev | Inspect X and Y metres and yaw radians. Infinity ignores that component. |
| Result, Counts | Read the latest decision and totals per reason. PAIRED consumes a companion. Check clock for old, future or expired data. Inspect identity and timing for duplicates or reconnect drops. Check geometry for innovation or relocation. |
| Frames, Reasons | Match rows by index when several frames arrive together. Columns are capture, arrival, age, stream (1 or 2), tags, linear and angular deviation, then three residuals. |
| Vision/Disagreement | Compare near-simultaneous cameras. Persistent separation suggests calibration or mount errors. |

## Commission QuestNav

1. Match the headset app to the [pinned client and upgrade instructions](../third_party/questnav/README.md). Verify network connectivity and tracking.
2. Measure robot center to headset in the same six units and order. Replace the example `questMount=0.254,0.0254,0.1651,0,0,180` at [TEST.properties → questMount, line 19](../config/TEST.properties#L19) or [COMPETITION.properties → questMount, line 36](../config/COMPETITION.properties#L36) in the private copy. Uncomment the measured mount and set `quest=on`. Send and restart.
3. Seed while disabled. Check Quest/Push about four times per second when connected. Compare Quest/AlignedReset to Pose/ResetCount after every reset.
4. Enable on a clear floor. Check tracked relative fusion on a measured translation and turn. Robot resets also realign the headset. Pre-push frames must drop. Check epoch advance or agreement within 0.10 m. The guard can expire after 0.25 s with inflated uncertainty. This headset cannot independently seed the field.
5. Test loss and recovery at rest. Check residuals, timestamps and drift against tape. Repeat with delayed camera frames.
6. For upgrades pin app and source together. Follow the linked regeneration and adapter steps. Rerun validation including Quest off. Repeat the physical checks.

## Transfer both cameras and Quest to COMPETITION

1. Disable and back up both private profiles. Power down before moving hardware. Preserve each robot’s identity, buses and module calibration.
2. Apply these edits to active lines. Minus removes a line. Plus adds one. The numbers demonstrate a complete transfer with new measurements. Substitute your measured transforms, actual pipeline indices and verified weights. Keep only one value per key. Remove any extra donor camera options.

**TEST donor** after low-speed checks. This example starts with checkout enabled and reduced speed.

```diff
-cameras=limelight-left,limelight-right
-quest=on
-questMount=0.254,0.0254,0.1651,0,0,180
-camera.limelight-left=300,0.24,0.16,0.48,0,15,20
-linear.limelight-left=0.02
-angular.limelight-left=0.06
-mt2.limelight-left=true
-mt2Linear.limelight-left=1.0
-switchModes.limelight-left=true
-disabledPipeline.limelight-left=0
-enabledPipeline.limelight-left=1
-calibrationPipeline.limelight-left=2
-camera.limelight-right=300,0.24,-0.16,0.48,0,15,-20
-linear.limelight-right=0.02
-angular.limelight-right=0.06
-mt2.limelight-right=true
-mt2Linear.limelight-right=1.0
-switchModes.limelight-right=true
-disabledPipeline.limelight-right=0
-enabledPipeline.limelight-right=1
-calibrationPipeline.limelight-right=2
-testAuto=true
-speedFraction=0.2
+cameras=
+quest=off
+testAuto=false
+speedFraction=1
```

**COMPETITION receiver** with testAuto still false and reduced speed retained. These are the same cameras, so their noise settings travel with them.

```diff
-cameras=
-quest=off
+cameras=limelight-left,limelight-right
+quest=on
+questMount=0.20,-0.04,0.22,0,0,180
+camera.limelight-left=300,0.28,0.19,0.56,0,15,20
+linear.limelight-left=0.02
+angular.limelight-left=0.06
+mt2.limelight-left=true
+mt2Linear.limelight-left=1.0
+switchModes.limelight-left=true
+disabledPipeline.limelight-left=0
+enabledPipeline.limelight-left=1
+calibrationPipeline.limelight-left=2
+camera.limelight-right=300,0.28,-0.19,0.56,0,15,-20
+linear.limelight-right=0.02
+angular.limelight-right=0.06
+mt2.limelight-right=true
+mt2Linear.limelight-right=1.0
+switchModes.limelight-right=true
+disabledPipeline.limelight-right=0
+enabledPipeline.limelight-right=1
+calibrationPipeline.limelight-right=2
```

3. Mount and measure on COMPETITION. Confirm both maps. Send each profile to its own controller in isolation. Restart both.
4. Repeat the receiver’s stationary, moving and Quest checks. On TEST select Hold, verify no sensor alerts and check both alliance directions. Restore full defense speed only after low-speed acceptance. Leave tests off.

## Add a file auto

1. Open the repo root in the pinned PathPlanner GUI. Verify field dimensions, symmetry, bumper clearance and conservative constraints for this chassis.
2. Draw a short blue path with a stopped endpoint. Save under [paths](../src/main/deploy/pathplanner/paths). Create a single-entry auto called Practice Mark in [autos](../src/main/deploy/pathplanner/autos). Set the start. Leave **Reset Odometry off**. Disabled vision seeds first. The alliance start is a fallback. Library reset requests are ignored.
3. For a harmless event insert this statement inside [Paths.registerNamedCommands, line 70](../src/pathplanner/java/frc/robot/Paths.java#L70). It records the log clock using [Robot.seconds, line 41](../src/main/java/frc/robot/Robot.java#L41). The logger is already imported.

```java
NamedCommands.registerCommand("Mark",
    org.wpilib.command3.Command.noRequirements(co -> {
      Logger.recordOutput("Auto/MarkSeconds", Robot.seconds(Logger.getTimestamp()));
    }).named("Mark"));
```

4. Add a matching Mark named command in the GUI. Save and reopen the graph. Check spelling and start.
5. Validate discovery and launch simulation.

```powershell
.\validate.ps1
$env:AKIT_LOG_PATH = $null
.\gradlew.bat run -PsimGui
```

6. Select Practice Mark while disabled in the simulated DS. Enable autonomous. Repeat on the other alliance after disabling. Inspect Auto/Trajectory, Waypoint, TargetPose, MarkSeconds and errors against Drive/Pose in AdvantageScope. Verify stop. Investigate any Auto/Reset. Auto/CorrectionLimited flags clipping. The shared acceleration guard acts on the entire graph output. Only the angular waypoint limit is exposed. Tune correctionAcceleration for faster translation. Braking toward zero is unrestricted by that guard.
7. Stop simulation. Deploy with the command below. Select the file name on the disabled DS. Follow the field card. Test on a clear floor.

```powershell
.\gradlew.bat deploy
```

8. Retire obsolete autos in the editor. Remove paths only after checking all references. Keep the shipped validation fixtures. Back up controller edits. Redeploy and verify the old selection disappeared. Only the planner subtree prunes retired files.

## Joystick and Xbox reference

<!-- joystick -->
| Control | Name | Action | When |
|---|---|---|---|
| 8 | Heading or start | Tap for alliance heading. Hold two seconds while disabled to set the selected start. | Disabled or teleop |
<!-- /joystick -->

<!-- xbox -->
| Control | Name | Action | When |
|---|---|---|---|
| A | Straight | Hold to point modules to 0 degrees with zero wheel speed. | Test controls or opted-in Drive, never FMS |
| B | Sideways | Hold to point modules to 90 degrees with zero wheel speed. | Test controls or opted-in Drive, never FMS |
| X | Checkout | Hold for a relative half-metre drive. | Test controls or opted-in Drive, never FMS |
| Y | Align | Hold for checkout and a 90 degree alignment. | Test controls or opted-in Drive, never FMS |
| LB | Set start | Use the last selected file start for the current alliance. | Test controls or opted-in Drive, never FMS |
| RB | Calibration | Press to toggle calibration on cameras with switching enabled. | Test controls or opted-in Drive, never FMS |
| Back + Start | Zero heading | Press View and Menu together for blue zero. | Test controls or opted-in Drive, never FMS |
| LT + left stick | Slow drive | Hold the left trigger above halfway. Push forward or left in robot coordinates. | Test controls or opted-in Drive, never FMS |
<!-- /xbox -->

1. Verify the joystick on port 0. Alpha 8 reports a generic non-gamepad as UNKNOWN. We require axes 0 through 2. Check the raw index against the plastic label.
2. Connect an Xbox 360 or One on port 1 in the pit. Use a spotter at disable. Clear space for travel and rotation. Pointing wheels still moves steering.
3. Select **Test controls** under Utility and enable. Alpha 8 has no TEST robot mode. Registration uses `RobotMode.UTILITY`. The loop checks `RobotState.isUtilityEnabled()`, selection and DS attachment in [Robot.robotPeriodic, line 197](../src/main/java/frc/robot/Robot.java#L197). Alternatively opt in to Drive teleop with `testController=true` and restart. Restore false afterward. FMS always blocks Xbox tests. Disconnect the pad before a match.
4. Release all bindings to arm. Hold just one row. The command owns Drive. Release, disconnect, conflicting actions or mode exit stop the test. Center the joystick because Drive can resume next cycle. The default `testSpeedFraction=0.25` scales configured motion ceilings. Choose a positive fraction at most one. Check the deadman at low speed.
5. For LB select a file auto first. Utility occupies the same selector. Check Test/StartName and alliance. Hold or relative checkout clears the remembered file. Missing start or unknown alliance leaves pose alone. RB persists until toggled again or tests exit. Verify the camera actually switches.
6. Inspect Joystick and Xbox inputs for axes, type, availability and button masks. Test/Active and Test/Calibration show decisions. Replay reads the same inputs. Keep new bindings on these logged values.

**Placement.** A warning beyond 0.5 m or 15° is separate from READY within 0.15 m and 5° with a fresh fix under two seconds. Both `posePreset.NAME` and `/Tunables/Pose/Manual` take blue X, Y in metres and yaw in degrees on either alliance. Pulse ApplyManual after entering coordinates. Verify against tape.

### Add joystick button 3

1. In [Drive.stop, line 398](../src/main/java/frc/robot/Drive.java#L398)’s file insert this new sibling immediately above stop. It marks a practice instant without moving anything.

```java
void markPractice() {
  Logger.recordOutput("Drive/PracticeSeconds", now);
}
```

2. Insert this row before the first entry in [DriverControls.BINDINGS, line 23](../src/main/java/frc/robot/DriverControls.java#L23). Keep the comma.

```java
new Binding(3, "Mark", "Mark practice time.", "Drive teleop", DriverControls::mark),
```

3. Insert this method before [DriverControls.heading, line 102](../src/main/java/frc/robot/DriverControls.java#L102). The modes column documents the gate. The method enforces it.

```java
private void mark(Button b) {
  if (teleop && b.pressed()) drive.markPractice();
}
```

4. Run the regeneration and tests below. Check one new timestamp per press in Drive and none in auto or while disabled.

### Add an Xbox test function

1. Add the same Drive helper once. Insert this row first in [TestControls.BINDINGS, line 35](../src/main/java/frc/robot/TestControls.java#L35).

```java
key(Button.RIGHT_STICK, "RS", "Mark", "Mark practice time.", TestControls::mark),
```

2. Insert this method before [TestControls.place, line 138](../src/main/java/frc/robot/TestControls.java#L138). Reuse [TestControls.once, line 127](../src/main/java/frc/robot/TestControls.java#L127) so the scheduler retains drive ownership. Keep [TestControls.permitted, line 110](../src/main/java/frc/robot/TestControls.java#L110) intact. Route future motion through Drive for speed limiting and cancellation.

```java
private Command mark() {
  return once(drive::markPractice);
}
```

3. After **either** edit regenerate tables and source locations. Run controller, guide and full tests. Review the diff. Extend the [ControllerTest](../src/test/java/frc/robot/ControllerTest.java) for any new edge or motion.

```powershell
.\gradlew.bat buttonDocs
.\gradlew.bat test --tests '*ControllerTest' --tests '*ButtonDocsTest' --tests '*GuideTest' --tests '*ManualTest'
.\validate.ps1
git diff
```

4. Check release, simultaneous controls, disabled, auto, opted-out Drive and simulated FMS attachment. Confirm cancellation and replay before trying hardware. Never bypass the interlocks for a test.

## When Mechanical Advantage publishes the 2027 field

1. Copy the licensed FieldConstants.java into the [field package](../src/main/java/frc/robot/field). Preserve attribution and upstream values. Start unchanged except for `package frc.robot.field;`.
2. Put the matching JSON tree below [deploy](../src/main/deploy) in a new apriltags directory. Preserve variant subdirectories. Select the actual venue layout and blue origin. Keep field elements inside this package.
3. Adapt older edu.wpi.first imports to org.wpilib. Replace Lombok Getter and RequiredArgsConstructor with explicit getters and constructors, or deliberately add the dependency and processor later. Adapt Jackson parsing to the pinned Field loader or Avaje Jsonb if needed. No Lombok is required today.
4. Add a small bridge in the copied class. Define a public static method named selectedLayout taking a Path deploy root and returning the pinned Field. Return the same layout used to derive the elements. If upstream stores a filename, load that variant with the WPILib Field loader from the deploy root. Propagate IOException. This bridge name is local because the upcoming upstream API is unknown.
5. Create FieldConstantsProvider.java beside it. Implement [FieldProvider.load, line 8](../src/main/java/frc/robot/field/FieldProvider.java#L8). This example assumes the bridge above. [FieldGeometry.load, line 57](../src/main/java/frc/robot/field/FieldGeometry.java#L57) discovers the public no-argument provider automatically.

```java
package frc.robot.field;

import java.io.IOException;
import java.nio.file.Path;
import org.wpilib.fields.Field;

public final class FieldConstantsProvider implements FieldProvider {
  public FieldConstantsProvider() {}

  @Override
  public FieldGeometry load(Path deploy) throws IOException {
    Field layout = FieldConstants.selectedLayout(deploy);
    if (layout.getTags().isEmpty()) {
      throw new IOException("Empty season layout");
    }
    return FieldGeometry.season(layout);
  }
}
```

6. Check [FieldGeometry.season, line 32](../src/main/java/frc/robot/field/FieldGeometry.java#L32) receives dimensions and tags together. Today the fallback reads [navgrid](../src/main/deploy/pathplanner/navgrid.json), then 16.54 by 8.07 m. Regenerate the grid. Resolve any difference over 1 cm. The fallback test explicitly selects an absent provider.
7. Follow [Field geometry validation](../VALIDATION.md#field-geometry). Create src/test/resources/official-2027.json from an independent official layout. Remove Disabled above [FieldConstantsValidationTest.officialLayout, line 53](../src/test/java/frc/robot/field/FieldConstantsValidationTest.java#L53). Compare every tag and both dimensions. Check each used element against drawings to about 1 cm. Record discrepancies and revision.
8. Upload the matching map to every Limelight. Replace the Elastic field image. Check alliance symmetry, paths, simulation expectations and replay. Regenerate source locations and run validation again.

## Driver Station alerts

Names, device IDs and exception details vary. Read the first specific message. Keep the robot disabled for wiring or configuration work. Alerts alone may leave motion available.

| Text or identifying phrase | Meaning and next action |
|---|---|
| Startup inhibited | Startup failed. Read the appended error. Check identity, file syntax, duplicate keys, ports, optional libraries and field data. Correct and restart. |
| Missing driver joystick on port 0 / Xbox on port 0 / Port 0 needs a non-gamepad joystick | Center and restore the three-axis stick to USB 0. Verify DS type and axes. |
| Port 1 needs an Xbox gamepad / Test controller ignored (match/FMS) | Correct swapped ports. Ignore is expected outside permitted modes. Check Utility selection, connection and opt-in only in the pit. |
| Drive configuration incomplete / Drive communications / Drive read or output errors | Check named IDs, bus, termination, power, firmware and licensing. Wait for retries to clear before driving. |
| REV module stopped, check CANcoder | Inspect that absolute encoder. Steering zeros on invalid angle. After the debounced stop allow half a second of good data to recover. |
| module signal unavailable, estimating travel / Stale odometry | Wheel data is missing or old. Stop for unreliable motion. Check traffic and timestamps. |
| Disconnected gyro, using kinematics as fallback | Wheel yaw can drift. Restore Pigeon power and traffic. Check heading after recovery. |
| Device name plus fault / Example SPARK unavailable / Example motor output | Inspect the named signal in vendor tools. Check optional motor installation and bus. Review logged current, voltage and fault counts. |
| PathPlanner is off / Cannot list autos / Skipping / Cannot start selected auto, holding | Check build flag, pinned jar, deployed files and event names. Fix the appended error and redeploy. Confirm selection or use Hold. |
| Invalid navgrid field_size / Field size mismatch | Check layout variant, dimensions and deployed grid. Regenerate before trusting paths. |
| Pose … / cameras … / Teleop started without a field pose | Informational state or missing absolute placement. Check heading and tape. Seek tags before precise motion. |
| Pose set to / Pose unchanged. No pose for / Expected x,y,yawDegrees | Verify MANUAL, file start, alliance or preset spelling. Supply three finite blue values. |
| Heading reset by button 8, waiting for vision | A disabled tap invalidated fresh vision. Verify heading and wait for confirmation or place manually. |
| Vision frames arriving but no seed yet | Five seconds without a full agreement window. Hold still. Check cadence, timing, distance and agreement before adjusting the window. |
| Check selected auto placement and heading / Placement error, holding / Placement error, limiting correction | Check tape, alliance and start. Hold stays stopped. Limited correction can still move. Disable for unsafe placement. |
| uses device mount. Verify after moving. / Check calibration and mounts | Verify transforms on this chassis. Compare simultaneous observations and recalibrate. |
| missing heartbeat for 2 s | Check camera power, network and exact name. |
| connected but no valid disabled pose for 10 s | Check tag visibility, map, pipeline and frame rejection reasons. |
| QuestNav disconnected or tracking lost | Check app, network, lighting and tracking. Confirm reset acknowledgement and residuals after recovery. |

For red readiness reasons use the [field card](FIELD_SETUP.md). Readiness advises the crew. Verify physical placement even when falling back automatically.
