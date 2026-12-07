# Team 7768 robot code

[Developer guide](docs/DEVELOPER.md) · [Printable field setup](docs/FIELD_SETUP.md) · [Driver guide](docs/DRIVER.md) · [Season field package](src/main/java/frc/robot/field/README.md)

Read README.md, COMMISSIONING.md and VALIDATION.md before changing robot behavior.
Use the pinned WPILib alpha, Commands v3, AdvantageKit and vendor sources.
Check APIs against those versions. Preserve hardware constants unless explicitly asked.

## Identity and ownership

* TEST uses REV drive. COMPETITION uses CTRE drive on Steve. SIM uses TEST geometry.
  Start with config/<identity>.properties. Only the private copy on the controller
  (/home/systemcore/7768.properties) gets its actual /etc/machine-id.
  RobotConfig validates before construction. Keep optional devices configurable on either chassis.
* Robot owns OpModes, input ordering and output inhibits. Drive owns the **one**
  pose estimator and module commands. PoseSeeder owns seed state and placement checks.
* Vision ingests Limelight and simulation observations. QuestSource manages relative
  tracking and realignment. Keep field poses blue-origin. Prefer trusted disabled
  vision. Use the selected auto start only as fallback. Never reset from PathPlanner.
* AutoSource isolates optional Paths. Checkout works without planner binaries or autos.
* RecoveringDrive and Retry handle missing hardware. Notices owns persistent alerts.

## Time and replay

Capture external inputs with Logger.processInputs before decisions. Replay consumes
logged inputs only. Never poll devices, NT controls or wall time in replay.
Use monotonic robot seconds for estimator and control. Convert logger and local NT
nanoseconds once. Subtract total camera latency in seconds once. Preserve capture
and receipt separately. CTRE samples subtract signal latency. REV and sim use loop
time. Check Quest server seconds and the actual clocks on hardware after upgrades.

Keep controller bindings in DriverControls and TestControls. Run .\gradlew.bat buttonDocs after changing tables or moving linked declarations. Review the generated guide changes. Keep field elements inside the field package.

## Upgrade checks

* Recheck the internal WPILib `DriverStationBackend` calls in Controls on every upgrade. Verify the gamepad flag, HID types, available axes, 64-bit button mask, zero-based Xbox indices and printed joystick label conversion against the real DS. Repeat the commissioning checks and replay.
* Check the fork for per-waypoint linear acceleration support. Today `correctionAcceleration` limits translation increases for the whole graph path because the entire command is feedback. Deceleration toward zero is unrestricted by this guard. Verify `Auto/CorrectionLimited` and both alliance transforms.

## Verification and publication

Run .\gradlew.bat test and .\validate.ps1 from the root in PowerShell with the
pinned JDK. Keep optional builds, finite simulation and replay passing. Document
hardware-only checks separately. Never deploy as part of desktop validation.
Review staged paths and content before each public commit. Exclude logs, local
settings, controller IDs, personal paths, secrets and generated build products.
Keep reviewed third-party pins and licenses. Never force-push.
