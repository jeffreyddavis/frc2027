# Desktop validation · December 7, 2026

Run `.\validate.ps1` on Windows with JDK 25. The [README](README.md) covers setup. Both chassis still require [physical commissioning](COMMISSIONING.md). No deployment or hardware test was performed.

## Builds and tests

The full PowerShell validator passed. Counts overlap because each build reruns
the common suite. Each combination also skips the one deliberately disabled
official field comparison pending kickoff. There were no failures.

| PathPlanner | QuestNav | Passing JUnit tests |
|---|---|---:|
| On | Vendored | 85 |
| Off | Vendored | 79 |
| On | Off | 83 |
| Off | Off | 77 |

The validator resolves Systemcore release dependencies. Planner tests check the
documented binary SHA-256, public controller and Target method descriptors,
replacement hooks, deployed paths, empty discovery and placement limits. The
Quest client and wire timestamp tests compile only in the vendored build.
The future vendordep adapter is intentionally unavailable pending a release.

## Deployment dry runs

Both planner modes list the two file artifacts in the dry run. Under
`/home/systemcore/deploy/pathplanner` the manifest contains settings.json,
navgrid.json, autos/Test - Forward 0.5m.auto and paths/Test Forward 0.5m.path.
Deletion is enabled only for that subtree. General static files exclude the
planner tree and retain unrelated files. A dry run skips transfers. Verify removal
of a retired auto and preservation of unrelated files on first deployment.

## Simulation and replay

The finite HAL launcher injected DS packets. Each scenario ended with teleop,
stick loss, disable and zero commanded velocity. These are sample results in
blue-frame metres. Timing and change counts vary between live runs.

| Scenario | First auto end X | Final X | Final Y | Matched pose / velocity change times |
|---|---:|---:|---:|---:|
| Manual placement and alignment | 2.500 | 2.500 | 2.000 | 229 / 193 |
| Blue fallback, file twice | 2.480 | 2.980 | 2.000 | 269 / 236 |
| Blue vision | 2.481 | 2.984 | 2.000 | 317 / 177 |
| Blue vision, 0.30 m lateral offset | 2.478 | 2.981 | 2.001 | 380 / 190 |
| Red fallback, rotational | 14.059 | 13.559 | 6.070 | 209 / 178 |
| Red fallback, mirrored | 14.060 | 13.560 | 2.000 | 209 / 177 |
| Planner off, Hold then checkout | 0.000 | 0.500 | 0.000 | 149 / 116 |

The offset run moved from Y = 2.308 to 2.004 during the file auto. The manual
run exercised a preset, typed coordinates and a disabled button hold, then
reported alignment SUCCESS. Scheduler tests check the next command runs only
after success. The braking test integrates requested speed under the configured
braking rate. None of these tests establish tire grip or field accuracy.

Replay matches pose and robot-relative limited velocity to 1e-9 at every change timestamp in either stream. The validator also checks the last cycle timestamp. AdvantageKit alpha 7 populated a final table but signalled EOF before processing it in one vision run. The version-specific `CompleteReplay` adapter delivers that advanced table once. The original failing recording then matched all 266 pose and 174 velocity changes. Recheck this adapter on upgrade.

## Earlier blue run investigation (before round four)

![Original measured field pose and logged target](docs/blue-vision.svg)

The original 22-21-56 vision log recorded a trajectory from (2, 2, 0°) to (2.5, 2, 0°). The target stayed at the endpoint. Measured X finished at 2.492 m. The apparent four-metre error came from comparing two frames. The editor stores (6.27, 2.035, 180°) in a rotated centre-origin frame. Subtracting its coordinates from (8.27, 4.035) and rotating 180° gives the blue start (2, 2, 0°). The old graph controller already used pose feedback. The replacement tracks the active segment with the requested holonomic controller. Compare the new moving `Auto/TargetPose` and `Auto/Waypoint` with `Drive/Pose`.

## Field symmetry and replay

The validator runs the same red file auto with both transforms. Rotational
flipping changes both coordinates. Mirroring preserves Y and reflects the
heading. Both recordings must contain the expected setup symmetry. The
replay uses that recorded value. Unit tests compare a nonzero heading with
the pinned planner and exercise provider selection and the property override.
Driver-relative directions remain tied to the station wall.

## Controller and guide checks

The simulated printed-8 gesture recorded Joystick/Buttons as 0, 128, 0.
The binding test rejects 256. A round-five alignment recording using the old
button mapping also replayed with all 228 pose and 193 velocity changes matching.
The current buttonDocs task reproduced all three protected guides in a separate
copy. See [commissioning](COMMISSIONING.md#controller-checkout) for current
button numbering and classification policy while the guides are revised.
Readiness tests cover incomplete drive, Utility and FMS without an auto.
Selection tests close older instances after choosing a different or identical name.


The alignment simulation also entered **Test controls** in alpha-8 Utility,
held Xbox B and attached simulated FMS. In the recording and replay, Test/Active
cleared on the attachment timestamp with B still down. The validator compares
cycle timestamps because WPILOG can store same-cycle changes in either order.
Scheduler tests exercise interruption, release, lockout and neutral rearming.
Raw HID tests cover button masks, axes and wrong-port diagnostics.

The guide tests compare both generated binding tables, resolve repository links
and check source locations against parsed Java declarations and property keys.
Run `.\gradlew.bat buttonDocs` after moving definitions. In a separate desktop
copy the documented Mark auto event and both button examples compiled together.
All eight focused controller, manual and guide tests passed there. The adapter
example compiled with a stand-in bridge. Its season data remains unverified.

## Remaining checks

* Verify actual USB types, indices, axis signs, disconnects and wrong-port warnings. Confirm Utility selection, interruption, deadman release, steering, caps and mode exit on the real DS. Verify LB remembers the intended file and RB restores the correct camera mode. Leave teleop opt-in off for matches.
* Upload the event map to every camera. Verify MT1 age, paired MT2 weights, stationary reset frequency, calibration indices and agreement on both chassis. Check the DS display and Elastic box, field image and alliance directions. Run the [practice trials](PRACTICE.md).

* The empty practice grid supplies a dimension check only. Confirm season dimensions, symmetry, drawings, clearances and the TEST planning assumptions. Verify editor save and reopen and AdvantageScope rendering visually.
* Compare Phoenix raw fault words and decoded labels against Tuner on the pinned firmware. Bit assignments remain provisional. Verify bus optimization, rates, retries, encoder recovery, steer limits and feedforward on both chassis. A fake exercises the stop mask and timing. Only a bench test can confirm motor behavior.
* Confirm real DS selection, tag pipelines, calibration, capture timing, headset resets and replay from hardware. The pinned Quest serialization runtime emits a JDK Unsafe deprecation warning. Track it at the next upgrade. The desktop Quest client test passed.
* Inspect the first deployment and retire stale autos. Keep machine IDs, local profiles and logs outside the public repository.

## Clock audit

In [alpha-8](https://github.com/wpilibsuite/allwpilib/tree/v2027.0.0-alpha-8),
Timer.getMonotonicTimestamp divides RobotController.getMonotonicTime by 1e9.
Systemcore HAL_GetMonotonicTime calls wpi::util::NowDefault (steady_clock ns).
ntcore Now uses wpi::util::Now, defaulting to that same clock.
TimestampedDoubleArray.timestamp is local ns. serverTime is separate.
AdvantageKit records the same monotonic source and restores loop timestamps on replay.
No epoch adjustment is needed in this configuration. Phoenix subtracts mean valid
signal latency in seconds. REV and simulation timestamp the loop endpoint.

The [Limelight NT contract](https://docs.limelightvision.io/docs/docs-limelight/apis/complete-networktables-api)
puts total capture plus pipeline ms at blue botpose index 6. Subtract it once
from local publication time. ArrivalSeconds is the polling loop, AgeSeconds is
arrival minus capture before queue hold. QuestNav 172dc43 FrameDataProto converts
server_timestamp ns to seconds. The robot must host NT. Older apps without
capture timestamps fall back to NT server receipt time and lose latency accuracy.

ClockTest and the vendored QuestClientTest check units with synthetic values. Verify actual firmware, NT sync,
transport jitter, Phoenix sample ages and Quest capture vs receipt on both robots.
Compare capture and arrival during motion before trusting field accuracy.

## Driver Station selection and Elastic

[WPILib alpha-8 OpModeRobot](https://github.com/wpilibsuite/allwpilib/blob/v2027.0.0-alpha-8/wpilibj/src/main/java/org/wpilib/framework/OpModeRobot.java)
and the installed AdvantageKit LoggedOpModeRobot construct on selection and close
on deselection or teardown. LoggedDriverStation replays the numeric OpModeId.
The name is separately recorded in Selection inputs for start lookup, including
empty selection. Keep the matching autos with a log. All seven runs matched every
Dashboard/SelectedAuto change and timestamp. The manual scenario explicitly
selected, cleared and reselected the file while disabled.

[DriverStationDisplay](https://github.com/wpilibsuite/allwpilib/blob/v2027.0.0-alpha-8/wpilibj/src/main/java/org/wpilib/driverstation/DriverStationDisplay.java)
queues captioned lines. updateLines handles throttling and resets ANSI styling.
Replay skips the live display. Check actual colors, line lengths and redraw on DS.

The [alpha-8 installer pin](https://github.com/wpilibsuite/WPILibInstaller-Avalonia/blob/v2027.0.0-alpha-8/scripts/versions.gradle)
selects Elastic v2027.0.0-alpha10. Compared the layout with that version's
[serializer](https://github.com/Gold872/elastic-dashboard/blob/v2027.0.0-alpha10/lib/pages/dashboard_page.dart),
[saved fixture](https://github.com/Gold872/elastic-dashboard/blob/v2027.0.0-alpha10/test_resources/test-layout.json)
and [Field reader](https://github.com/Gold872/elastic-dashboard/blob/v2027.0.0-alpha10/lib/widgets/nt_widgets/multi_topic/field_widget/field_widget_model.dart).
The reader supports struct:Pose2d at Robot and an array of pose structs for Start.
The validator parses the layout and checks the tab, Field topic and blue wall
coordinates plus the Dashboard/Ready Boolean Box. Import, rendering and physical placement remain practice checks.

## Round four change summary

| Section | Starting behavior and change |
|---|---|
| 0 | Added agent guidance for the existing architecture and public workflow. |
| 1 | Retained clock conversions, tested units and added polling arrival and age. |
| 10 | Replaced first-frame disabled resets with mean offsets, quiet refinement and freshness renewal. |
| 9 | Isolated tentative bits from named alerts, stopped stale REV steering, guarded asynchronous Quest resets, centralized field dimensions and tested the fork contract. |
| 11 | Made enabled pipelines selectable and scoped deploy cleanup to planner files. |
| 2 | Extended historical fusion with conservative recovery, quality weighting, paired streams, disagreement alerts, reconnect cleanup and per-frame decisions. |
| 3 | Kept driver shaping and measured path entry speed. Limited autonomous feedback and tested braking. |
| 4 | Added reusable alignment, explicit outcomes, conditional continuation and a relative demo. |
| 5 | Kept both identities configurable. Added heartbeat notices, mount provenance, defense instructions and replayable manual placement. |
| 6 | Split device access from Quest policy, logged absolute provenance and added an off build. |
| 7 | Kept the DS selector. Shared readiness and placement across logs, display and optional Elastic. |
| 8 | Added [practice trials](PRACTICE.md) and updated [defaults and tuning guidance](README.md#practice-settings). |

The original 2027 sample dimensions remain the single fallback until an actual
season field layout is installed. Current camera pairing uses a timing tolerance
because the two arrays lack a shared image ID. Confirm with moving hardware.

## Field geometry

Pending the official 2027 release. Record the drawing revision, layout variant,
provider revision, measured differences and reviewer here. Compare length and
width with the drawings. Save an independent official WPILib Field JSON at
src/test/resources/official-2027.json (use the bundled 2027 layout if available).
Enable FieldConstantsValidationTest. Compare every ID, XYZ within 1 cm and
orientation within 1 degree in the same origin. Check every element used against
the drawings to about 1 cm. Record and resolve discrepancies, including the
navgrid warning above 1 cm. Check both alliance flips, camera maps, paths and
Elastic manually. No 2027 element positions are assumed yet.
