# Developer guide

This guide is for the team programmer who sets up, commissions and changes the robot code. It assumes you can edit Java, but it does not assume you have done any of this before. Every task is written as numbered steps. Do them in order and don't skip the checks.

Other guides:

* [Commissioning checklist](../COMMISSIONING.md): the full wiring table and the acceptance list for each robot. This guide walks you through it.
* [Field setup card](FIELD_SETUP.md): for the crew placing the robot before a match.
* [Driver guide](DRIVER.md): for the driver and drive coach.

## How to read this guide

* **Open** means open the file in VS Code (the WPILib VS Code is fine).
* **Find** means use Ctrl+F in that file to find the exact text shown.
* Links to code look like [DriverControls.BINDINGS, line 47](../src/main/java/frc/robot/DriverControls.java#L47). The line number is kept up to date by a check, so you can trust it.
* Gray boxes show exactly what to type. Copy them exactly.
* **✅ Check** lines tell you what you should see. If you don't see it, **stop** and fix that before going on.
* PowerShell commands are run from the project folder (the folder with `gradlew.bat` in it).

### Safety rules for every robot test

1. Someone other than you stands at the Driver Station with a hand ready to disable (Enter key or spacebar).
2. For the first enable on any robot, the robot sits on blocks with all four wheels off the ground.
3. Start with reduced speed (the `speedFraction` setting, explained below).
4. Disable at once if anything moves that you didn't expect.

## Words you'll see

| Word | Meaning |
|---|---|
| TEST | The test robot. It uses REV SPARK MAX motor controllers. |
| COMPETITION | The competition robot. It uses CTRE Talon motors on a CANivore bus named Steve. |
| SIM | The robot simulated on your laptop. No hardware needed. |
| Profile | The settings file for one robot, for example `config/TEST.local.properties` on your laptop. The robot keeps its copy at `/home/systemcore/7768.properties`. |
| Deploy | Sending the code to the robot with `.\gradlew.bat deploy`. Deploy does **not** send the profile. You send the profile separately with `scp`. |
| Blue origin | All field positions are measured from the blue alliance wall corner, even on red. X goes away from the blue wall, Y goes to the left when standing at the blue wall, and angles grow counterclockwise. |
| Pose | Where the robot is on the field: X and Y in metres and a heading in degrees. |

## Part 1: Set up your laptop (once)

1. Install **Git for Windows**.
2. Install **OpenSSH Client** (Windows Settings, then Optional features, then Add a feature, then OpenSSH Client).
3. Install [WPILib beta 1](https://github.com/wpilibsuite/allwpilib/releases/tag/v2027.1-1.0-beta) and FIRST Driver Station 2027.1.0-beta. The installer asks for 64-bit Windows 11. The install folder uses `2027`. The new projectVersion and vendor wpilibVersion are both `2027.1-1`.
4. Install a 64-bit **JDK 25**. Put its `bin` folder first on your PATH. Close and reopen PowerShell afterward.
5. Install the [PathPlanner GUI for Commands v3 (dev 12)](https://github.com/JosephTLockwood/pathplanner/releases/tag/v2027.0.0-alpha-7-dev-12). Use exactly this version. Other versions save files the robot can't read.
6. Install [AdvantageScope v27.0.0-beta-2](https://docs.advantagescope.org/overview/installation/). You use it to look at what the robot logged.
7. Install **Phoenix Tuner X** for both robots. Match Systemcore image 2027.1.x, its CANivore packages, Phoenix firmware 27.0.x and SPARK firmware 27.0.1 before testing.
8. Install **Elastic** from the WPILib tools if the drive team wants the dashboard.
9. Open PowerShell in the folder where you keep projects and run:

```powershell
git clone https://github.com/jeffreyddavis/frc2027.git
Set-Location frc2027
$env:JAVA_HOME = Split-Path (Split-Path (Get-Command javac.exe).Source)
javac -version
.\validate.ps1
```

✅ Check: `javac -version` prints 25. `validate.ps1` ends without errors and prints BUILD SUCCESSFUL several times. It takes a while. One test is skipped on purpose because the official 2027 field isn't out yet. [VALIDATION.md](../VALIDATION.md) shows what a good run looks like.

If `validate.ps1` fails, stop and fix the **first** error before doing anything else.

## Part 2: Everyday workflow

### Get the newest code

```powershell
git pull
.\validate.ps1
```

### Deploy to the robot

1. Connect your laptop to the robot. Make sure only **one** robot is turned on and reachable, so you can't deploy to the wrong one.
2. Run:

```powershell
.\gradlew.bat deploy
```

3. ✅ Check: the Driver Station console shows `Team 7768` followed by the robot's settings, and the robot name (TEST or COMPETITION) is the one you expect.

### Send a changed profile to the robot

Every time you edit a profile, send it and then deploy (deploying restarts the code so it reads the new file):

```powershell
scp .\config\TEST.local.properties systemcore@robot.local:/home/systemcore/7768.properties
.\gradlew.bat deploy
```

For the competition robot, use `config\COMPETITION.local.properties` in the first line instead.

If `robot.local` doesn't connect, use the robot's IP address in its place. Check the address on the robot first.

### Rules for profiles

* **Never** commit `config/TEST.local.properties` or `config/COMPETITION.local.properties`. Git already ignores them. They contain the robot's private controller ID.
* Each setting may appear **only once**. A duplicate stops the robot code from starting, and so does a misspelled setting name.
* A line that starts with `#` is a comment and is ignored. "Uncomment" means delete the `#` and the space after it.
* After any profile change, read the Driver Station console. `Startup inhibited:` means the robot refused the file. The message after it says why.

### Look at logs in AdvantageScope

* **Live:** open AdvantageScope, then File, then Connect to Robot.
* **Saved:** logs are written to the USB stick in the robot. Copy the uncompressed `.wpilog` file to your laptop and open it with File, then Open Log.
* Values the code calculates are under `RealOutputs`. For example the robot position is `RealOutputs/Drive/Pose`. Drag it onto a 2D Field tab. Choose the **blue wall** coordinate system (`wall-blue`) in Preferences for both alliances. The automatic setting depends on the field asset. Our Elastic layout uses `wall_blue`. These topics are ordinary poses. A WPILib Field2d would need center coordinates.

## Part 3: Check the controllers

Check each laptop with the robot disabled and the wheels clear. Use AdvantageScope for these signals. Outputs below are under `RealOutputs`. Raw USB inputs use `Joystick` for slot 0, `Xbox` for 1 and `Hid2` through `Hid5` for the rest, regardless of what is plugged in.

1. Plug in a T.16000M alone. Check `Driver/Selected`. Check `Configuration/DriverStickNames`. Set `driverStickNames` to a comma-separated list for a replacement. By default the first name containing `T.16000M` or `T16000M` wins regardless of case. It needs axes 0 through 3 and the heading button. The optional `driverStick=strict` also requires UNKNOWN type and a false gamepad flag.
2. Check raw masks on the active port. Printed 2 is 2 and printed 8 is 128. Xbox A is 1. If printed 8 reads 256, stop and verify the Driver Station mapping. Use the printed labels only for flight sticks.
3. Center translation and turn within 0.06 on the flight stick or within the Xbox deadband (0.08 TEST, 0.10 COMPETITION), release reset and Xbox Menu or stick 8, and check `Driver/CenteredAndReady` after 100 ms. Repeat at every Drive enable and after a swap or invalid input. Move the slider through back, center and forward. Expect `Driver/SpeedLimitPercent` to read 0, 50 and 100. That value alone does not indicate readiness.
4. Add an Xbox on any port. USB 1 wins, then the lowest Xbox slot, then the first matching stick. Alpha 8 reports Xbox 360 or Xbox One types. A generic gamepad flag alone is insufficient. An invalid preferred device blocks motion. Check full Xbox range with both triggers and with the flight slider back.
5. In a clear area at reduced `speedFraction`, check forward, left, turn and braking. The Xbox uses negative left Y, left X and right X. The stick uses negative axes 1, 0 and 2. Test a swap with the incoming device tilted or A held. Expect zero motion until centered and released. Verify Xbox B, X, Y, bumpers and triggers cannot start tests in Drive. Xbox A only aligns heading. Repeat on red and blue.

### How the controls reach the wheels

[DriverControls](../src/main/java/frc/robot/DriverControls.java) reads the six logged port snapshots once each cycle. [TestControls](../src/main/java/frc/robot/TestControls.java) shares slot 1 and only schedules actions in off-field Utility. [Drive](../src/main/java/frc/robot/Drive.java) shapes manual input and flips translation once on red. The slider fraction is `clamp(0.5 − axis3 / 1.96, 0, 1)`. It scales shaped speed and turn, then caps combined wheel speeds. Path following and checkout bypass it.

* TEST uses 5 m/s and π rad/s. Input slew is 3/s on each translation axis and 5/s on turn. Deadbands are 0.025 radial and 0.02 turn for the flight stick or 0.08 for both on Xbox, followed by `0.35u + 0.65u³`. Each translation axis accelerates at 7 m/s² and brakes or reverses at 15 m/s². Turn acceleration is 12 rad/s². `fastTurn=true` selects 4π rad/s.
* COMPETITION uses 5.76 m/s and divides by module radius from the chassis center for the turn limit. It scales turn by 0.7 before the 0.1 deadband and signed square. Translation squares the magnitude after its radial deadband. Check the [commissioning sheet](../COMMISSIONING.md) before changing gains or running paths.

### Checking heading after a power interruption

[ContinuousHeading](../src/main/java/frc/robot/ContinuousHeading.java) integrates plausible wheel motion when yaw drops, restarts or jumps. A slow loop keeps a plausible yaw change or uses the wheel change. A reset during a gap over 50 ms drops that step. After 80 ms of fresh samples it resumes wrapped yaw changes. The estimator retains the field offset for alignment, vision and auto placement. A program restart loses the running reference.

Compare `Heading/PigeonDeg`, `Heading/ContinuousDeg` and `Heading/EstimatedDeg`. Check `Heading/UsingWheelYaw`, `Heading/RejectedSteps`, `Heading/RecoveryStepDeg` and `Heading/PoseResets`. Compare `Heading/SignalDrops` and `Heading/PigeonResetEvents` with uptime and power logs. A Phoenix reset and a later uptime drop may describe the same reboot. Simulate faults on the laptop. Stop the robot if heading is unreliable.

## Part 4: Commission the TEST robot (REV)

Do this once, and again after reimaging the controller or replacing drive parts. Have [COMMISSIONING.md](../COMMISSIONING.md) open. Its wiring table lists every CAN ID.

### 4.1 Before you start

1. Back up the settings on every SPARK MAX (REV Hardware Client) and every CANcoder and the Pigeon (Phoenix Tuner X).
2. Take photos of the wiring and label each module corner FL, FR, BL, BR.
3. Check the controller image and firmware match the versions in the [README](../README.md).

### 4.2 Make the TEST profile

1. Turn on only the TEST robot. Connect to it. In PowerShell run:

```powershell
ssh systemcore@robot.local 'cat /etc/machine-id'
```

It prints 32 letters and digits. That is the controller ID. Reboot the robot and run it again. ✅ Check: you get the same value.

2. Make your private copy of the profile. This only copies if you don't already have one:

```powershell
if (!(Test-Path .\config\TEST.local.properties)) { Copy-Item .\config\TEST.properties .\config\TEST.local.properties }
notepad .\config\TEST.local.properties
```

3. In Notepad make these changes, one at a time:

| Find this line | Change it to | Why |
|---|---|---|
| [TEST.properties → controller, line 2](../config/TEST.properties#L2) `controller=REPLACE_WITH_ETC_MACHINE_ID` | `controller=` followed by the 32 characters from step 1 | Stops this profile from running on the wrong robot |
| [TEST.properties → driveBus, line 3](../config/TEST.properties#L3) `driveBus=SELECT_NATIVE_PORT` | `driveBus=CAN_S0` (or `CAN_S1` to `CAN_S4`, whichever port the drive CAN cable is plugged into) | Tells the code where the drive motors are. Trace the cable to be sure |
| [TEST.properties → speedFraction, line 10](../config/TEST.properties#L10) `# speedFraction=0.2` | `speedFraction=0.2` | Limits the robot to 20% speed for first tests |

Leave `robot=TEST`, `cameras=` (empty), `quest=off`, `motor=OFF` and `testAuto=false` as they are.

4. Save. Send the profile and deploy (see Part 2). ✅ Check: the console shows TEST and the bus you chose. There is no `Startup inhibited` message.

### 4.3 Check the sensors while disabled

1. Put the robot on blocks with all wheels in the air. Leave it **disabled**.
2. In the Driver Station pick **00 Hold** as the auto.
3. Connect AdvantageScope live.
4. ✅ Check: `RealOutputs/Configuration/Robot` says TEST. `Drive/Incomplete` is empty. No drive warnings in the Driver Station.
5. Turn each wheel forward by hand. ✅ Check: its distance in `Drive/Positions` goes **up**.
6. Turn the whole robot counterclockwise (seen from above) on the blocks. ✅ Check: the heading in `RealOutputs/Drive/Pose` goes **up**.

### 4.4 Make sure every wheel points straight

The TEST robot keeps its wheel zero angles **on the CANcoders**, not in Java. There is nothing to change in code.

1. Point all four wheels straight ahead by hand, with the bevel gears all facing the same side as before (check your photos).
2. ✅ Check: in `Drive/Positions`, each module angle reads close to 0°.
3. If one wheel is off: open Phoenix Tuner X, select that CANcoder (IDs are in the [wiring table](../COMMISSIONING.md)), open its configuration, set **Magnet Offset** to 0 and save. Read its **Absolute Position**. Set Magnet Offset to **minus** that number and save. Check that Absolute Position now reads about 0. Redo step 2.

### 4.5 First enable on blocks

1. Center the selected controller. Set the flight stick slider low but above zero. Your spotter is ready to disable.
2. In the Driver Station choose the teleop OpMode **Drive** and enable.
3. Push the stick a tiny bit forward. ✅ Check: all four wheels point the same way and spin forward.
4. Disable. Enable. Push a tiny bit left. ✅ Check: all wheels turn sideways and spin the same way.
5. Disable. Enable. Twist a tiny bit counterclockwise. ✅ Check: the wheels form a circle and all spin to turn the robot counterclockwise.
6. Unplug the active controller while pushing gently. ✅ Check: the wheels stop. Disable, plug it back in, center it.
7. If any wheel spins the wrong way, shakes, or doesn't move: **disable** and check that corner's wiring and saved SPARK settings against the [wiring table](../COMMISSIONING.md). Don't change Java code to fix a wiring problem.

### 4.6 Drive on the floor

1. Disable. Lower the robot onto a clear floor.
2. Enable and drive slowly. Measure: drive 1 m straight, strafe 1 m, turn a full circle. ✅ Check: in AdvantageScope `Drive/Pose` moves about the same amount you measured.
3. Check stopping distance from full (reduced) speed.
4. Switch the Driver Station to the other alliance and check the controls still feel right from that wall.
5. Only when stops are repeatable, raise speed. Change `speedFraction=0.2` to `speedFraction=0.5`, send and deploy, test again. When ready for full speed, put the `#` back (`# speedFraction=0.2`). Full speed is the default.
6. Save the log from this session. It's your known-good baseline.

Finish the remaining items for TEST in [COMMISSIONING.md](../COMMISSIONING.md) (signal loss, a missing device, and the acceptance list).

## Part 5: Commission the COMPETITION robot (CTRE)

Same idea as TEST, with these differences.

### 5.1 Make the COMPETITION profile

1. Turn on only the COMPETITION robot. Read its own controller ID:

```powershell
ssh systemcore@robot.local 'cat /etc/machine-id'
if (!(Test-Path .\config\COMPETITION.local.properties)) { Copy-Item .\config\COMPETITION.properties .\config\COMPETITION.local.properties }
notepad .\config\COMPETITION.local.properties
```

2. Make these changes:

| Find this line | Change it to |
|---|---|
| [COMPETITION.properties → controller, line 2](../config/COMPETITION.properties#L2) | `controller=` followed by this robot's 32 characters |
| [COMPETITION.properties → speedFraction, line 27](../config/COMPETITION.properties#L27) `# speedFraction=0.2` | `speedFraction=0.2` |

Leave [COMPETITION.properties → driveBus, line 3](../config/COMPETITION.properties#L3) as `driveBus=CANivore:Steve`.

3. Install the CANivore USB package that matches the controller image. In Phoenix Tuner X check the CANivore is named exactly **Steve**.
4. In Tuner X check every device ID and firmware version against the [wiring table](../COMMISSIONING.md). The front left steer motor is **30**, not 2. The Pigeon is **13**. Check every steer motor shows a FusedCANcoder license.
5. Send the profile and deploy (use `config\COMPETITION.local.properties`). ✅ Check: the console shows COMPETITION and Steve.

### 5.2 Wheel zero angles

On this robot the zero angles **are in Java**, in [TunerConstants](../src/main/java/frc/robot/TunerConstants.java). The code writes them to the CANcoders every time it starts.

| Corner | Setting | Current value (rotations) |
|---|---|---|
| Front left | [TunerConstants.kFrontLeftEncoderOffset, line 128](../src/main/java/frc/robot/TunerConstants.java#L128) | 0.01611328125 |
| Front right | [TunerConstants.kFrontRightEncoderOffset, line 139](../src/main/java/frc/robot/TunerConstants.java#L139) | 0.454345703125 |
| Back left | [TunerConstants.kBackLeftEncoderOffset, line 150](../src/main/java/frc/robot/TunerConstants.java#L150) | 0.2158203125 |
| Back right | [TunerConstants.kBackRightEncoderOffset, line 161](../src/main/java/frc/robot/TunerConstants.java#L161) | 0.194580078125 |

1. On blocks, disabled, point all wheels straight ahead.
2. ✅ Check: each module angle in `Drive/Positions` reads close to 0°.
3. Only if one corner is off (for example after replacing a module):
   1. Open [TunerConstants](../src/main/java/frc/robot/TunerConstants.java) and find that corner's setting from the table above. The offset is the number in parentheses at the end of that line.
   2. Change that number to `0`, deploy, and point that wheel straight.
   3. In Tuner X read that CANcoder's **Absolute Position**.
   4. Change the number in Java to **minus** that reading. For example if Tuner X shows `0.25`, change the number in parentheses to `-0.25`.
   5. Deploy again. ✅ Check: that wheel reads about 0° when straight.
   6. Commit the change with a message like `Recalibrate front left offset`.
4. In Tuner X check every steer motor shows a 60 A stator current limit after the code has started.

### 5.3 Enable and drive

Do steps 4.3, 4.5 and 4.6 from the TEST section on this robot. Then finish the COMPETITION items in [COMMISSIONING.md](../COMMISSIONING.md).

## Part 6: Add Limelight cameras (either robot)

The same steps work on either robot. Add **one camera at a time**. The examples use the names `limelight-left` and `limelight-right`.

### 6.1 Set up the camera itself

1. In the Limelight web page give the camera its name (for example `limelight-left`). Every camera needs a different name.
2. Upload the correct AprilTag field map **to the camera**. The camera uses its own map to work out where it is. The robot code can't fix a wrong map.
3. Write down which pipeline number is the AprilTag pipeline.
4. In the Limelight web page, check that it sees tags and reports a sensible position.

### 6.2 Measure where the camera is

Measure from the **center of the robot at floor level** to the camera lens. Stand behind the robot looking the same way it faces. Write down six numbers, in this order:

| Value | Units | What to measure |
|---|---|---|
| forward | metres | How far in front of the center the camera is (behind is negative) |
| side | metres | How far to the side of the center the camera is |
| up | metres | Height of the lens above the floor |
| roll | degrees | Usually 0 |
| pitch | degrees | How far the camera tilts up or down |
| yaw | degrees | How far the camera turns left or right from straight ahead |

The robot code sends these six numbers straight to the camera as its "camera pose in robot space". **Check the signs on the camera itself:** after step 6.3, open the Limelight web page and look at its 3D view. The camera model must sit on the same side, at the same height, and point the same way as the real camera. If it is on the wrong side or tilts the wrong way, change the sign of that number (for example `0.16` to `-0.16`), send the profile again and look again.

Wrong signs make the position wrong by different amounts depending on which way the robot faces, which is hard to spot later. Measure twice.

### 6.3 Add the camera to the profile

Open the robot's private profile (`config/TEST.local.properties` or `config/COMPETITION.local.properties`).

1. Find the line `cameras=` ([TEST.properties → cameras, line 6](../config/TEST.properties#L6) or [COMPETITION.properties → cameras, line 6](../config/COMPETITION.properties#L6)). Change it to:

```properties
cameras=limelight-left
```

2. Find the commented line `# camera.limelight-left=300,F,L,U,R,P,Y` ([TEST.properties → camera.limelight-left, line 24](../config/TEST.properties#L24) or [COMPETITION.properties → camera.limelight-left, line 10](../config/COMPETITION.properties#L10)). Remove the `# ` and replace the letters with your six measurements, in order forward, left, up, roll, pitch, yaw. The first number, 300, is how much the code trusts this camera (bigger means less trust). Keep 300 to start. For example:

```properties
camera.limelight-left=300,0.24,0.16,0.48,0,15,20
```

3. Uncomment the two lines just below it, `linear.limelight-left=0.02` and `angular.limelight-left=0.06`. Leave the `mt2` lines commented for now.
4. Save, send the profile, deploy.
5. ✅ Check, with the robot disabled and on a marked spot on the field:
   * The Driver Station POSE line says VISION and shows `cameras 1`.
   * In AdvantageScope, `RealOutputs/Vision/limelight-left/MountSource` says `config`.
   * `RealOutputs/Drive/Pose` matches where you know the robot is, within a few centimetres.
   * Leave the robot still for 60 seconds. `RealOutputs/Pose/RefineResets` stays at 0 or 1.
6. Turn the robot a quarter turn in place and check the position again. If X or Y changes when the robot only turned, a mount number or sign is wrong. Recheck 6.2.
7. When the first camera is good, add the second. Change the first line to `cameras=limelight-left,limelight-right` and repeat steps 2 to 6 with the `limelight-right` lines.

### 6.4 Optional camera settings

Only change these once the basics work. Each one is per camera, so replace `limelight-left` with the camera name.

| Setting | What it does | When to change it |
|---|---|---|
| `mt2.limelight-left=true` | Uses the Limelight's MegaTag2 mode as well | After both cameras give good positions while still and while turning |
| `mt2Linear.limelight-left=1.0` | How much to trust MegaTag2 position (bigger means less trust) | Leave at 1.0 unless logs show MegaTag2 is noisy |
| `switchModes.limelight-left=true` | Lets the code change the camera's pipeline | Only after you checked all three pipeline numbers below on the camera |
| `disabledPipeline.limelight-left=0` | Pipeline used while disabled | Set to the AprilTag pipeline number |
| `enabledPipeline.limelight-left=0` | Pipeline used while enabled | Set to the AprilTag pipeline number |
| `calibrationPipeline.limelight-left=0` | Pipeline used while calibrating | Set to the camera's calibration pipeline |

To calibrate a camera with switching on: with the robot disabled, set `/Tunables/Vision/CalibrateLimelights` to true in AdvantageScope or Elastic. Set it back to false when done. In Utility the Xbox RB button does the same (see Part 10).

[PRACTICE.md](../PRACTICE.md) explains how to test cameras while driving, and the table in [Read one camera in AdvantageScope](DEVELOPER.md#read-one-camera-in-advantagescope) below explains every logged camera value.

## Part 7: Add QuestNav (either robot)

1. Make sure the headset app version matches the [pinned QuestNav version](../third_party/questnav/README.md). Check it connects and tracks.
2. Measure the headset position the same way as a camera (Part 6.2): forward, left, up, roll, pitch, yaw.
3. In the private profile:
   1. Find `quest=off` and change it to `quest=on`.
   2. Find `# questMount=0.254,0.0254,0.1651,0,0,180` ([TEST.properties → questMount, line 20](../config/TEST.properties#L20) or [COMPETITION.properties → questMount, line 36](../config/COMPETITION.properties#L36)). Remove the `# ` and replace the six numbers with your measurements.
4. Send the profile and deploy.
5. ✅ Check, with the robot disabled: the POSE line shows `Quest yes`. `RealOutputs/Quest/Push` updates about four times a second.
6. QuestNav can't find the robot on the field on its own. It follows the position the cameras or the crew gave it. So first get a good VISION or MANUAL pose, then drive and check the position stays right after a measured 1 m drive and a full turn.
7. Cover the headset briefly while the robot is still. ✅ Check: the warning "QuestNav disconnected or tracking lost" appears, and the position stays sensible from wheels and cameras.

## Part 8: Move the cameras and QuestNav to the other robot

Cameras and QuestNav are developed on TEST, then move to COMPETITION. TEST must keep working afterward as a practice and defense robot. You only change the two profiles. **No code changes.**

1. Disable both robots. Back up both private profiles (copy them somewhere safe).
2. Power down and move the hardware.
3. **On TEST (the donor),** edit `config/TEST.local.properties`:
   * Change the `cameras=` line back to `cameras=` (empty).
   * Change `quest=on` to `quest=off`.
   * Delete every line that ends in a camera name (`camera.limelight-left=…`, `linear.limelight-left=…`, and so on) and the `questMount=` line.
   * Set `testAuto=false`.
4. **On COMPETITION (the receiver),** edit `config/COMPETITION.local.properties`:
   * Change `cameras=` to list the cameras, for example `cameras=limelight-left,limelight-right`.
   * Change `quest=off` to `quest=on`.
   * Add the camera lines. **Measure the mounts again on this robot.** The positions are different on a different robot. The trust numbers (`300`, `linear`, `angular`, `mt2`) and pipeline numbers can be copied, because they belong to the camera.
   * Add `questMount=` with the headset position measured on this robot.
5. Send each profile **to its own robot**, one robot on at a time. Deploy to both.
6. On COMPETITION, redo the checks in Part 6.3 step 5 and Part 7 step 5.
7. On TEST, select 00 Hold, check there are no sensor warnings, and drive on both alliances.

Here is a full example of the edits. A line starting with `-` is removed and a line starting with `+` is added. Your measured numbers will be different.

**TEST donor:**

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

**COMPETITION receiver:**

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

A robot with no cameras still works. In autonomous it assumes it starts exactly on the auto's start spot. For teleop only, align forward with Xbox A, TEST stick 2 or COMPETITION stick 8.

## Part 9: Add an autonomous routine (PathPlanner)

The robot finds its starting position from the cameras before the match. The auto's start position is only a backup. That is why **Reset Odometry must stay off** in every auto.

Use the pinned fork only for the 2027 graph format. Leave the GUI motor model on the checked-in Kraken settings. TEST gets its own NEO model in Java. Older path files and the GUI NEO loader call APIs removed in beta 1. See the [fork notes](../third_party/pathplanner/README.md).

### 9.1 Draw the path

1. Open the PathPlanner GUI (the dev 12 version from Part 1). Open the **frc2027 project folder** (the folder with `build.gradle`).
2. Check the field size and the robot size in the GUI settings look right for this robot.
3. Make a new path. Draw it on the **blue** side. The robot flips it for red automatically. Keep it short and slow at first and make it end stopped.
4. Save. Paths are stored in [the paths folder](../src/main/deploy/pathplanner/paths).
5. Make a new auto, for example named `Practice Mark`. Add your path to it. Set its starting position. **Leave Reset Odometry off.**
6. Save. Autos are stored in [the autos folder](../src/main/deploy/pathplanner/autos). The auto's name is what shows up in the Driver Station.

### 9.2 Optional: run code during the auto (named commands)

A named command lets an auto do something at a point on the path. This example just writes a time to the log, so it is safe to try.

1. Open [Paths.registerNamedCommands, line 78](../src/pathplanner/java/frc/robot/Paths.java#L78). Inside the curly braces of that method, after the existing comment lines, add:

```java
NamedCommands.registerCommand("Mark",
    org.wpilib.command3.Command.noRequirements(co -> {
      Logger.recordOutput("Auto/MarkSeconds", Robot.seconds(Logger.getTimestampNanos()));
    }).named("Mark"));
```

This uses [Robot.seconds, line 41](../src/main/java/frc/robot/Robot.java#L41) to turn the log clock into seconds. `Logger` is already imported in that file.

2. In the PathPlanner GUI add a named command called exactly `Mark` to your auto. Spelling and capital letters must match. Save.

### 9.3 Test it in simulation

```powershell
.\validate.ps1
$env:AKIT_LOG_PATH = $null
.\gradlew.bat run -PsimGui
```

1. ✅ Check: `validate.ps1` passes. It loads every path and auto.
2. In the simulated Driver Station pick **Practice Mark** while disabled, then enable autonomous.
3. In AdvantageScope compare `RealOutputs/Auto/TargetPose` with `RealOutputs/Drive/Pose`. ✅ Check: the robot follows the path and stops. `RealOutputs/Auto/MarkSeconds` appears if you added the named command.
4. Disable, switch to the red alliance, and try again.

### 9.4 Run it on the robot

1. Close the simulation and deploy.
2. Follow the [field setup card](FIELD_SETUP.md) on a clear floor. Pick the auto while disabled and enable autonomous.
3. To remove an old auto, delete it in the PathPlanner GUI, then deploy. ✅ Check: it disappears from the Driver Station list.

## Part 10: The Xbox test controller

An Xbox can drive during practice and matches. The actions below belong exclusively to the **Test controls** OpMode on USB 1. FMS attachment cancels them. Entering Drive requires a fresh centered handoff.

### 10.1 Use the test controls

1. Plug the Xbox into USB 1. The flight stick is optional.
2. Robot on blocks, or on a clear floor for the driving tests. Spotter ready.
3. In the Driver Station choose the **Utility** mode and the OpMode **Test controls**. Enable.
4. Let go of every Xbox button. The controls only work after all buttons have been released once.
5. Hold **one** button from the table below. Letting go stops it. Pressing two at once stops everything.

<!-- xbox -->
| Control | Name | Action | When |
|---|---|---|---|
| A | Straight | Hold to point modules to 0 degrees with zero wheel speed. | Test controls only, never FMS |
| B | Sideways | Hold to point modules to 90 degrees with zero wheel speed. | Test controls only, never FMS |
| X | Checkout | Hold for a relative half-metre drive. | Test controls only, never FMS |
| Y | Align | Hold for checkout and a 90 degree alignment. | Test controls only, never FMS |
| LB | Set start | Use the last selected file start for the current alliance. | Test controls only, never FMS |
| RB | Calibration | Press to toggle calibration on cameras with switching enabled. | Test controls only, never FMS |
| Back + Start | Zero heading | Press View and Menu together for blue zero. | Test controls only, never FMS |
| LT + left stick | Slow drive | Hold the left trigger above halfway. Push forward or left in robot coordinates. | Test controls only, never FMS |
<!-- /xbox -->

Notes on each control:

* **A and B** only steer the wheels. They don't drive. Good for checking all wheels point the same way.
* **X** drives forward half a metre the way the robot is facing. **Y** does the same and then turns 90°. Both need a clear floor.
* **LB** sets the robot's position to the start of the auto you picked most recently. Pick an auto in the Driver Station first, then switch to Test controls.
* **RB** switches cameras that have `switchModes` turned on to their calibration pipeline. Press again to switch back.
* **Back + Start** makes the robot treat its current direction as 0°, which means facing away from the **blue** wall, on either alliance. It's for calibrating cameras and QuestNav: point the robot straight away from the blue wall at a marked spot, press it, then compare what the cameras and QuestNav report. For driving, use Xbox A, TEST stick 2 or COMPETITION stick 8 to align away from your own wall.
* **LT + left stick** drives slowly relative to the robot's front, at 25% of full speed by default. The speed is the `testSpeedFraction` setting.

✅ Check: `RealOutputs/Test/Active` is true while a control runs.

Old profiles containing `testController=true` still load. A startup notice reminds you to use Utility. This key cannot enable any test action in Drive.

### 10.2 Add an Xbox test function

This example adds the right stick click (RS) to write a time to the log. Use it as a pattern.

1. Open [Drive](../src/main/java/frc/robot/Drive.java). Find the method [Drive.stop, line 476](../src/main/java/frc/robot/Drive.java#L476). On the line **above** `void stop() {`, add this new method:

```java
void markPractice() {
  Logger.recordOutput("Drive/PracticeSeconds", now);
}
```

2. Open [TestControls](../src/main/java/frc/robot/TestControls.java). Find [TestControls.BINDINGS, line 35](../src/main/java/frc/robot/TestControls.java#L35). The next line ends with an opening parenthesis `(`. Add this new line right after it, as the first item in the list. Keep the comma at the end:

```java
key(Button.RIGHT_STICK, "RS", "Mark", "Mark practice time.", TestControls::mark),
```

The parts are: the Xbox button, the label shown in the table, a short name, a description, and the method to run.

3. In the same file find [TestControls.place, line 136](../src/main/java/frc/robot/TestControls.java#L136). On the line above `private Command place() {`, add:

```java
private Command mark() {
  return once(drive::markPractice);
}
```

[TestControls.once, line 125](../src/main/java/frc/robot/TestControls.java#L125) runs the action one time while the test owns the drivetrain. For something that keeps running while held, copy the pattern of `point` or `slow` in the same file instead. Don't change [TestControls.permitted, line 111](../src/main/java/frc/robot/TestControls.java#L111). It restricts pit commands to off-field Utility. Xbox driving remains available during matches.

4. Run the commands in Part 12 below. Then test it: Test controls, release everything, click the right stick. ✅ Check: `RealOutputs/Drive/PracticeSeconds` updates once per click.

## Part 11: Add a joystick button

This example makes the button printed **3** on the joystick write a time to the log while driving. It's safe to try, and it shows the pattern for any new button.

1. If you haven't already, add the `markPractice` method to [Drive](../src/main/java/frc/robot/Drive.java) (Part 10.2 step 1).
2. Open [DriverControls](../src/main/java/frc/robot/DriverControls.java). Find [DriverControls.BINDINGS, line 47](../src/main/java/frc/robot/DriverControls.java#L47). Add this row inside the list.

```java
stick(3, "Mark", "Mark practice time.", "Drive teleop", DriverControls::mark),
```

3. In the same class add this method above [DriverControls.heading, line 289](../src/main/java/frc/robot/DriverControls.java#L289). The binding sees only the selected stick. Check the mode in code because the table’s text only describes the action.

```java
private void mark(Button button) {
  if (teleop && button.pressed()) drive.markPractice();
}
```

4. Run the commands in Part 12. Confirm `RealOutputs/Drive/PracticeSeconds` updates once per press, stays unchanged with Xbox selected and stays unchanged during autonomous and disabled.

### Joystick table

<!-- joystick -->
| Control | Name | Action | When |
|---|---|---|---|
| Xbox A | Heading | Face the alliance direction and press to align. | Disabled or Drive |
| Stick 2 | Heading | TEST and SIM only. Align to the alliance direction. | Disabled or Drive |
| Xbox Menu (Start) or Stick 8 | Set start | Hold for two seconds while disabled to set the selected auto start. A short stick 8 tap aligns heading on COMPETITION. | Disabled for start, disabled or Drive for stick heading |
| Stick 1 | Feed | Request logged only. Hardware off. | COMPETITION Drive |
| Stick 2 | Deploy | Request logged only. Hardware off. | COMPETITION Drive |
| Stick 4 | Retract | Request logged only. Hardware off. | COMPETITION Drive |
| Stick 14 | Agitate | Request logged only. Hardware off. | COMPETITION Drive |
<!-- /joystick -->

## Part 12: After any button change

The button tables in this guide and in the [driver guide](DRIVER.md) are made from the code. After adding or changing a button, run:

```powershell
.\gradlew.bat buttonDocs
.\gradlew.bat test --tests '*ControllerTest' --tests '*ButtonDocsTest' --tests '*GuideTest' --tests '*ManualTest'
.\validate.ps1
git diff
```

✅ Check: the tests pass, and `git diff` shows your new row in both guides' tables. `buttonDocs` also updates the line numbers in links like the ones in this guide.

If you added something that moves the robot, add a test for it in [ControllerTest](../src/test/java/frc/robot/ControllerTest.java), and try it on blocks first.

## Part 13: When Mechanical Advantage publishes the 2027 field

Team 6328 (Mechanical Advantage) plans to publish a 2027 FieldConstants file during build season. Until then, the code uses a practice field size. These steps plug their file in. Ask Jeff before starting, because the upstream file format isn't known yet.

1. Copy their FieldConstants.java into the [field package](../src/main/java/frc/robot/field). Keep their license header. Change only the first line to `package frc.robot.field;`.
2. Put their matching AprilTag JSON files under [deploy](../src/main/deploy) in a new `apriltags` folder. Keep their folder structure. Use a beta WPILib layout with its origin at field center and +X toward blue. Leave the raw tags in that frame. The provider sets the blue corner as the reference for tag lookups. Use `getTagPose` for robot math because `getTags` still returns raw center coordinates. Check any separate field element coordinates too.
3. Fix imports: change `edu.wpi.first` to `org.wpilib`. If the file uses Lombok `@Getter` or `@RequiredArgsConstructor`, replace them with normal getter methods and a normal constructor.
4. In the copied class add a `public static` method named `selectedLayout` that takes a `Path` (the deploy folder) and returns the WPILib `Field` layout the rest of their file uses. Let it throw `IOException`.
5. Create FieldConstantsProvider.java in the same folder, with exactly this content. It implements [FieldProvider.load, line 8](../src/main/java/frc/robot/field/FieldProvider.java#L8). [FieldGeometry.load, line 58](../src/main/java/frc/robot/field/FieldGeometry.java#L58) finds it automatically.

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

6. [FieldGeometry.season, line 32](../src/main/java/frc/robot/field/FieldGeometry.java#L32) takes the field size and tags from that layout. Regenerate the navgrid in the PathPlanner GUI. ✅ Check: `RealOutputs/Field/Source` in simulation names the new provider, and there is no field size warning.
7. Check their file against the official field drawings. Follow [Field geometry validation](../VALIDATION.md#field-geometry): create src/test/resources/official-2027.json from the official layout, then delete the `@Disabled` line above [FieldConstantsValidationTest.officialLayout, line 53](../src/test/java/frc/robot/field/FieldConstantsValidationTest.java#L53). ✅ Check: that test passes.
8. Check how the red side relates to the blue side on the new field. Most FRC fields are **rotated** (red is blue turned 180°), which is the default. If the 2027 field is **mirrored** (red is blue flipped left to right), the code needs to know. Ask Jeff. It can be set in the provider or with `fieldSymmetry=mirrored` in the profile. ✅ Check: `RealOutputs/Field/Symmetry` in simulation shows the right one.
9. Upload the new map to every Limelight, update the Elastic field picture, check every path on both alliances, and run `.\validate.ps1`.

## Part 14: Elastic dashboard setup

1. In Elastic, save your current layout first.
2. Press Ctrl+O and open [dashboard/elastic-layout.json](../dashboard/elastic-layout.json).
3. Connect to team 7768 and open the **Pre-match** tab.
4. ✅ Check: the field shows the robot and, when an auto is selected, its start spot. Positions use blue origin on both alliances.

## Read one camera in AdvantageScope

Expand `Vision` and then the camera name. `Connected` and `HeartbeatNanos` show the camera is talking. Under `RealOutputs/Vision` and the camera name:

| Signal | How to use it |
|---|---|
| MountSource | `config` means the mount from the profile is used. `device` means the camera's own stored mount is used. |
| Observation | The position this camera measured. Plot it next to `Drive/Pose`. |
| CaptureSeconds, ArrivalSeconds, AgeSeconds | When the picture was taken, when it reached the robot, and the difference. |
| Residual | How far the camera's position is from the robot's estimate, in X, Y and heading. Small is good. |
| StdDev | How much the code trusted this frame. Infinity means that part was ignored. |
| Result, Counts | Why the latest frame was used or rejected, and running totals for each reason. |
| Frames, Reasons | Details for each frame when several arrive at once. |
| Vision/Disagreement | How much two cameras disagree. If it stays large, a mount measurement is wrong. |

## Driver Station alerts

Read the first specific message. Keep the robot disabled while fixing wiring or settings. A warning doesn't always stop the robot, so disable it yourself if it isn't safe.

| Text or identifying phrase | Meaning and next action |
|---|---|
| Startup inhibited | The code refused to start. Read the rest of the message. Usual causes: wrong controller ID, a duplicate or misspelled setting, a bad port name. Fix the profile, send it, restart. |
| Connect an Xbox or configured joystick | Check the USB tab and the selected device in Part 3. |
| Invalid driver axes or reset on USB | Inspect the port’s masks and finite axis values, then recenter. |
| Test controls require an Xbox on USB 1 | Move the Xbox to USB 1 for Utility. |
| Drive configuration incomplete / Drive communications / Drive read or output errors | Check the named device ID, bus, power, termination, firmware and license. The code keeps retrying. Wait for it to clear before driving. |
| REV module stopped, check CANcoder | TEST only. That corner's angle sensor failed, so the corner stopped itself. Check the CANcoder and its cable. |
| module signal unavailable, estimating travel / Stale odometry | Wheel data is missing or late. Check CAN traffic. |
| Disconnected gyro, using kinematics as fallback | The Pigeon dropped out. Check its power and cable. Recheck heading afterward. |
| Device name plus fault / Example SPARK unavailable / Example motor output | Look at that device in its vendor tool. |
| PathPlanner is off / Cannot list autos / Skipping / Cannot start selected auto, holding | A path or auto file failed to load. Read the message, fix the file, redeploy. |
| Invalid navgrid field_size / Field size mismatch | The field files disagree. See Part 13. |
| Pose … / cameras … / Teleop started without a field pose | Information about where the pose came from. |
| Pose set to / Pose unchanged. No pose for / Expected x,y,yawDegrees | A manual placement worked, or had no start spot, or had bad numbers. |
| Driver heading reset, waiting for vision | Someone reset heading while disabled. Wait for the cameras or place the robot by hand. |
| Vision frames arriving but no seed yet | The cameras see something but don't agree yet. Hold still. If it stays, check the mounts. |
| Check selected auto placement and heading / Placement error, holding / Placement error, limiting correction | The robot is far from the selected auto's start. Fix the placement. |
| uses device mount. Verify after moving. / Check calibration and mounts | A camera mount may be wrong. Measure it again (Part 6.2). |
| missing heartbeat for 2 s | Check that camera's power, network cable and name. |
| connected but no valid disabled pose for 10 s | The camera sees no usable tags. Check the field map on the camera and the pipeline. |
| QuestNav disconnected or tracking lost | Check the headset app, network and lighting. |

For READY, CHECK and NOT_READY reasons see the [field setup card](FIELD_SETUP.md).

## Code map

Each link opens the source. [AGENTS.md](../AGENTS.md) explains which class owns what.

| Class | What it does |
|---|---|
| [Main](../src/main/java/frc/robot/Main.java) | Starts the program. |
| [Robot](../src/main/java/frc/robot/Robot.java) | Registers the OpModes, runs the main loop and turns outputs on and off. |
| [RobotConfig](../src/main/java/frc/robot/RobotConfig.java) | Reads and checks the profile. |
| [Controls](../src/main/java/frc/robot/Controls.java) | Reads both controllers and logs them. |
| [DriverControls](../src/main/java/frc/robot/DriverControls.java) | Driver selection, neutral handoff, heading and flight stick requests. |
| [TestControls](../src/main/java/frc/robot/TestControls.java) | Xbox test buttons and their safety locks. |
| [Dashboard](../src/main/java/frc/robot/Dashboard.java) | The Driver Station lines and Elastic values. |
| [Readiness](../src/main/java/frc/robot/Readiness.java) | Decides READY, CHECK or NOT_READY and the MOVE numbers. |
| [ReadyConfig](../src/main/java/frc/robot/ReadyConfig.java) | The READY limits. |
| [Notices](../src/main/java/frc/robot/Notices.java) | Driver Station alerts. |
| [Drive](../src/main/java/frc/robot/Drive.java) | The drivetrain: position tracking and wheel commands. |
| [DriveIO](../src/main/java/frc/robot/DriveIO.java) | The boundary between drive code and hardware. |
| [DriveIORev](../src/main/java/frc/robot/DriveIORev.java) | TEST robot hardware. |
| [DriveIOCTRE](../src/main/java/frc/robot/DriveIOCTRE.java) | COMPETITION robot hardware. |
| [DriveIOSim](../src/main/java/frc/robot/DriveIOSim.java) | Simulated drivetrain. |
| [RecoveringDrive](../src/main/java/frc/robot/RecoveringDrive.java) | Retries hardware that failed to start. |
| [Retry](../src/main/java/frc/robot/Retry.java) | Retry timing. |
| [Sparks](../src/main/java/frc/robot/Sparks.java) | REV helper calls. |
| [TunerConstants](../src/main/java/frc/robot/TunerConstants.java) | COMPETITION module IDs, offsets and gains. |
| [FaultNames](../src/main/java/frc/robot/FaultNames.java) | Names for device faults. |
| [ExampleMotor](../src/main/java/frc/robot/ExampleMotor.java) | Example of an optional mechanism. Copy it for a new mechanism. |
| [PosePanel](../src/main/java/frc/robot/PosePanel.java) | Manual placement from the dashboard. |
| [PoseSeeder](../src/main/java/frc/robot/PoseSeeder.java) | Decides where the starting position comes from. |
| [Vision](../src/main/java/frc/robot/Vision.java) | Camera and QuestNav measurements. |
| [VisionConfig](../src/main/java/frc/robot/VisionConfig.java) | Vision limits. |
| [Disagreement](../src/main/java/frc/robot/Disagreement.java) | Compares two cameras. |
| [QuestIO](../src/main/java/frc/robot/QuestIO.java) | Picks the QuestNav adapter. |
| [QuestIOVendored](../src/questnav/java/frc/robot/QuestIOVendored.java) | Talks to the QuestNav library. |
| [QuestSource](../src/main/java/frc/robot/QuestSource.java) | QuestNav alignment and tracking. |
| [FieldGeometry](../src/main/java/frc/robot/field/FieldGeometry.java) | Field size, tags and alliance flipping. |
| [FieldProvider](../src/main/java/frc/robot/field/FieldProvider.java) | Loads a field description. |
| [AutoSource](../src/main/java/frc/robot/AutoSource.java) | Lists the autos, with or without PathPlanner. |
| [Paths](../src/pathplanner/java/frc/robot/Paths.java) | Loads PathPlanner autos and named commands. |
| [GraphController](../src/pathplanner/java/com/pathplanner/lib/path2/GraphController.java) | Our path-following controller. |
| [Correction](../src/main/java/frc/robot/Correction.java) | Limits how hard autos correct. |
| [Checkout](../src/main/java/frc/robot/Checkout.java) | The half-metre test drive. |
| [Align](../src/main/java/frc/robot/Align.java) | Lines up on a target. |
| [AlignConfig](../src/main/java/frc/robot/AlignConfig.java) | Line-up limits. |
| [CompleteReplay](../src/main/java/frc/robot/CompleteReplay.java) | Log replay support. |
