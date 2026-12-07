# Desktop validation · December 6, 2026

Run `.\validate.ps1` on Windows with JDK 25. The [README](README.md) covers setup. Both chassis still require [physical commissioning](COMMISSIONING.md). No deployment or hardware test was performed.

## Builds and deployment checks

| Configuration | JUnit | Build, Systemcore resolution and deployment dry run |
|---|---:|---|
| Local PathPlanner enabled | 44 passed | Passed |
| `-Ppathplanner=false` | 42 passed | Passed |

The two planner-specific tests compile only in the enabled build. The common suite covers identity, hardware constants, heading reset, per-run fallback, placement modes, disabled relocation, moving re-seed, interleaved camera and Quest timestamps, reset pushes, missing-wheel motion, REV isolation, fault classification, optimization retries, pipeline controls and driver slew. The planner tests load the deployed files, verify a fresh command per run, exercise the ignored reset and check P = 5 and both correction caps.

A separate offline copy with the planner binaries, adapter, tests and deploy assets physically absent also built with the populated Gradle cache. The enabled distribution contained one replacement GraphController and the fork's GraphFollower. The stripped distribution contained the built-in checkout without either graph class.

Gradle resolved 14 release archives per mode. The dry run includes the static file deployment task. Gradle dry runs skip task bodies, so `listDeployFiles` prints the same file tree and destination. The checked project sends the following files under `/home/systemcore/deploy/`.

* `pathplanner/autos/Test - Forward 0.5m.auto`
* `pathplanner/paths/Test Forward 0.5m.path`
* `pathplanner/settings.json`

A disposable file under `other/` also appeared at the corresponding destination. Confirm the actual directory on the first controller. Obsolete files are retained.

## Simulation and replay

The finite `run -Psmoke` launcher injects simulated DS packets. The selected file was available while disabled. Each scenario ends with relative checkout, teleop rotation, stick loss and disable. All ended at zero commanded velocity. Positions are blue-frame metres. The first auto is stationary Hold in the standalone scenario.

| Scenario | X after first auto | Final X | Final Y | Matched pose / velocity change times |
|---|---:|---:|---:|---:|
| Blue fallback, file twice | 2.481 | 2.981 | 2.000 | 265 / 232 |
| Blue vision | 2.494 | 2.988 | 2.012 | 272 / 178 |
| Blue vision, 0.30 m lateral offset | 2.491 | 2.978 | 2.006 | 298 / 190 |
| Red fallback | 14.059 | 13.559 | 6.070 | 207 / 176 |
| Planner off, Hold then checkout | 0.000 | 0.500 | 0.000 | 149 / 116 |

The second blue fallback run restarted near X = 2.003 and finished at 2.481. The offset run moved from Y = 2.295 to 2.005 on the Y = 2.000 line. A separate simulation moved the declared start 2 m away from the trusted vision pose with `autoStartMode=hold`. The logged error was 1.999 m, Hold was active and the maximum velocity request was zero throughout the first enable.

Replay matches pose and robot-relative limited velocity to 1e-9 at every change timestamp in either stream. The validator also checks the last cycle timestamp. AdvantageKit alpha 7 populated a final table but signalled EOF before processing it in one vision run. The version-specific `CompleteReplay` adapter delivers that advanced table once. The original failing recording then matched all 266 pose and 174 velocity changes. Recheck this adapter on upgrade.

## Original blue run investigation

![Original measured field pose and logged target](docs/blue-vision.svg)

The original 22-21-56 vision log recorded a trajectory from (2, 2, 0°) to (2.5, 2, 0°). The target stayed at the endpoint. Measured X finished at 2.492 m. The apparent four-metre error came from comparing two frames. The editor stores (6.27, 2.035, 180°) in a rotated centre-origin frame. Subtracting its coordinates from (8.27, 4.035) and rotating 180° gives the blue start (2, 2, 0°). The old graph controller already used pose feedback. The replacement tracks the active segment with the requested holonomic controller. Compare the new moving `Auto/TargetPose` and `Auto/Waypoint` with `Drive/Pose`.

## Remaining checks

* The field-size warning is expected without a navgrid. Confirm season dimensions, symmetry, drawings, clearances and the TEST planning assumptions. Verify editor save and reopen and AdvantageScope rendering visually.
* Compare Phoenix raw fault words and decoded labels against Tuner on the pinned firmware. Bit assignments remain provisional. Verify bus optimization, rates, retries, encoder recovery, steer limits and feedforward on both chassis. A fake exercises the stop mask and timing. Only a bench test can confirm motor behavior.
* Confirm real DS selection, tag pipelines, calibration, capture timing, headset resets and replay from hardware. QuickBuf 1.4 warns about a deprecated JDK Unsafe method. The desktop Quest client test passed.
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

ClockTest checks units with synthetic values. Verify actual firmware, NT sync,
transport jitter, Phoenix sample ages and Quest capture vs receipt on both robots.
Compare capture and arrival during motion before trusting field accuracy.
