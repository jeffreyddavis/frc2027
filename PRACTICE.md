# Practice-floor validation

Run [commissioning](COMMISSIONING.md) first. Use a clear measured area, spotter,
accessible disable and conservative speed limits. Stop on unexpected motion.
Change connections with the robot disabled. Save the private configuration,
firmware versions, battery state, floor, trial direction and tape measurements
with each local log. Compare repeated trials in both directions. Never publish
controller logs or identities.

Desktop tests exercise synthetic timing, gates, command outcomes and replay.
They cannot measure slip, real latency, mount accuracy or stopping distance.
Use the [settings table](README.md#round-four-settings) as a starting point.

## Reading one observation

Open the WPILOG in AdvantageScope. Outputs are under RealOutputs, or ReplayOutputs
on replay. For each camera compare raw packets with `Vision/<name>`. Scalar
outputs show the last result. Pair `Reasons` with rows of `Frames` for batches.
Each row holds capture, polling arrival and their difference in seconds, stream
(1 MT1, 2 MT2), tag count, linear and angular standard deviations, then residual
X, Y and wrapped degrees against capture-time odometry. Missing residuals are
NaN. Quest uses the primary stream slot. Counts accumulate once per final reason.
PAIRED consumes the companion without a second estimator update.

The [Limelight NT array](https://docs.limelightvision.io/docs/docs-limelight/apis/complete-networktables-api)
has six pose values, total latency, tag count, reported span, mean distance and
mean area. Each appended group of seven carries ID, two normalized offsets,
area, two ranges and ambiguity. These lack independent field coordinates for
computing tag separation. Use the published span at index 8. For multiple tags
the provisional penalty falls from 2 to 1 as reported span rises from 0 to 1.
Base deviations scale with factor × mean distance squared / tag count. Multiply
by 1 + spin gain × absolute measured rad/s at capture + age gain × processing
age in seconds. Single-tag MT1 inflates yaw. MT2 translation uses mt2Linear.NAME, default 1.0. A lone MT2 update cannot refresh the independent fix age. Check the installed firmware against this contract.

## 1. Stationary references

For the refinement check, sit still for 60 s. Pose/RefineResets should stay at 0 or 1.
Investigate repeated changes before tuning the thresholds.

Mark several known blue poses and headings. Record 15 seconds each with one
camera, two, then Quest. Compare MountSource, tag count, Observation, CaptureSeconds,
ArrivalSeconds, AgeSeconds, StdDev, Residual, Result and Counts with Drive/Pose,
Pose/SeedState, FreshVision and ResetCount. Good runs seed after agreement,
stay near the marks and avoid repeated resets across short disables. Check heading
on both sides of 180°. Verify total latency against camera capture plus pipeline
and the robot clock. Confirm no extra subtraction.

Inspect Vision/Disagreement for pairs within 50 ms. A five-second median above
0.15 m or 5° raises an informational alert. Correct calibration before adjusting
weights. Agreement only supplies disabled trust. Check Quest/Push, AlignedReset,
Residual, tracking and epoch. Confirm the old coordinate frame stays excluded
after a push until acknowledgement, proximity or guard expiry. Check drift
against tape independently.

## 2. Translation and rotation

Run straight and strafe at 1, 2 and 3 m/s where space permits. Separately rotate
in place at 1, 2 and 3 rad/s within chassis limits. Log Drive/RequestedField,
RequestedRobot, Limited and MeasuredRobot, camera ages, residuals, deviations,
reason counts and resets. At 3 m/s and 100 ms delay a correct observation is
about 0.30 m behind the current position yet close to capture-time history.
Good residuals have little directional bias. Age and spin increase uncertainty.
Investigate systematic offsets, frequent history misses and any recovery at high spin.

Repeat with MT2 enabled. Match raw timestamps and image cadence to paired counts.
Slow paired observations use orbital translation and MT1 heading. Fast pairs
prefer MT1. A lone MT2 has infinite heading deviation. Verify one fusion per image
on the moving robot. Timestamp matching is approximate. Adjust tolerance below
adjacent image spacing and check staggered arrivals, missing streams and latency.

## 3. Loss and recovery

Cover one camera. Expect heartbeat to continue while useful tags disappear.
After ten seconds disabled expect the no-pose warning. Unplug and reconnect
that camera while the other remains active. Check connected count, heartbeat
warning after two seconds, RECONNECT drops for queued frames, DUPLICATE counts
and independent fusion from the other camera. Good recovery clears stale history
for that stream and accepts new observations without a jump or restart.

## 4. Final approach

With testAuto enabled, repeat Checkout align 0.5 m from measured starts, first
with vision and then with cameras empty and Quest off. Mark the half-metre endpoint
and +90° heading. Log Auto/TargetPose, TranslationError, HeadingError, all Align
outputs, pose, measured speeds and actual endpoint scatter. Good SUCCESS holds
all four bounds continuously for the dwell and stops. Verify NO_LOCALIZATION
with stale configured cameras, TIMEOUT for an unmet target and INTERRUPTED on
cancel. Confirm the next action stays gated. OdometryOnly success can miss the
mark. Tune on both chassis before using a scoring action.

## 5. Braking

At the same measured entry speed release the stick at a marked line. Repeat
with slew off and with known acceleration and braking. Compare command release,
limited velocity, measured velocity, wheel slip, time to rest and tape distance.
For limited motion compare the command integral with v²/(2 × braking). The unit
test allows 10 percent. Measure real extra travel separately. With slew off expect
immediate zero request. Set clearance from the longest physical stop.

## 6. Transfer and defense

Follow the [move procedure](COMMISSIONING.md#move-cameras-and-quest-between-robots).
Repeat stationary, motion and approach checks on COMPETITION using its measured
mounts. Check both alliance signs, Quest orientation and camera heartbeat.
On TEST verify empty cameras, Quest off and testAuto false. Try Hold, disabled
tap, manual preset and ordinary full-speed defense driving after low-speed checks.
Expect no missing-sensor faults. Log selection, seed, alerts and measured response.
Verify manual placement survives the next enable and later fallback still works.
Replay both logs and compare decisions with the originals.
