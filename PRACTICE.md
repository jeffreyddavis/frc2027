# Practice-field tests

These tests check that the cameras, QuestNav, line-up and braking work on a real floor. The automatic desktop tests can't check those, because they can't measure wheel slip, real camera delay, mount errors or stopping distance.

Do these **after** [commissioning](COMMISSIONING.md). The [developer guide](docs/DEVELOPER.md) explains the setup steps they mention.

## Before every session

* Use a clear, measured area. Put tape marks on the floor at a few known positions, measured from the blue corner (the field origin).
* Have a spotter at the Driver Station ready to disable.
* Start with low speed limits.
* Only plug or unplug things while the robot is disabled.
* For each run, write down: the robot, the profile settings, battery voltage, which direction you drove, and the tape measurements. Keep this with the log file.
* Don't put logs or controller IDs in the public GitHub repo.

[README: Practice settings](README.md#practice-settings) lists every setting and its default. Only change a setting when the logs show why.

## How to read a camera's log

Open the `.wpilog` file in AdvantageScope. Values calculated by the code are under `RealOutputs`. Raw camera data is under `Vision/` and the camera name.

For each camera, under `RealOutputs/Vision/` and its name:

| Value | What it tells you |
|---|---|
| Observation | Where this camera thinks the robot is |
| Residual | How far that is from the robot's own estimate. Small and random is good. Always off in the same direction means a mount measurement is wrong |
| StdDev | How much the code trusted this frame. Bigger means less trust |
| CaptureSeconds, ArrivalSeconds, AgeSeconds | When the picture was taken, when it arrived, and the difference |
| Result, Counts | Why the last frame was used or thrown away, and a running count of each reason |
| Frames, Reasons | The same details for every frame, when several arrive at once |

How much the code trusts a camera frame depends on:

* the trust factor in the profile (`camera.NAME=300,...`) and the `linear` and `angular` settings,
* distance to the tags (farther is trusted less) and the number of tags (more is trusted more),
* how fast the robot is spinning and how old the frame is (both lower trust),
* single-tag frames: their heading is trusted less.

MegaTag2 frames (`mt2.NAME=true`) use `mt2Linear.NAME` for their position trust. They never update the heading or the "last fix" time on their own.

## 1. Standing still

**Goal:** the position from cameras is right, and stays steady.

1. Put the robot on a tape mark, facing a known direction. Leave it disabled.
2. Record 15 seconds with one camera, then with two cameras, then with QuestNav added.
3. Repeat on a few different marks, including headings on both sides of 180°.
4. Sit still for 60 seconds.

**Good result:**

* POSE becomes VISION quickly, and `Drive/Pose` is within a few centimetres of the tape mark.
* `Pose/RefineResets` stays at 0 or 1 during the 60 seconds.
* Short disables don't cause repeated resets (`Pose/ResetCount`).
* `Vision/Disagreement` between the two cameras stays small. If it stays above 0.15 m or 5° for five seconds, the robot shows a "Check calibration and mounts" warning.
* With QuestNav, `Quest/AlignedReset` catches up after each reset and QuestNav doesn't drift from the tape.

**If not:** recheck the mount measurements and the field map on the camera before changing any trust settings.

## 2. Driving and turning

**Goal:** cameras still help while the robot moves.

1. Drive straight and sideways at 1, 2 and 3 m/s where you have room.
2. Separately, spin in place at 1, 2 and 3 rad/s.
3. Log the whole thing.

**Good result:**

* Residuals stay small and random, without a direction they always lean toward.
* A camera frame taken while moving is behind the robot by a predictable amount. At 3 m/s with 0.1 s of camera delay that is about 0.3 m, and the code accounts for it using the time the picture was taken.
* There are no big position jumps while spinning fast.

Then turn on MegaTag2 and repeat. Each picture should only be used once (check the PAIRED count against the frame rate).

**If not:** look for frames that are always rejected as too old, or residuals that lean one way. Both point to a timing or mount problem.

## 3. Losing a camera

**Goal:** losing one camera doesn't confuse the robot.

1. Cover one camera while disabled. ✅ After 10 seconds: the "no valid disabled pose" warning appears for that camera.
2. Unplug that camera while the other keeps working. ✅ After 2 seconds: the "missing heartbeat" warning appears, and the other camera keeps updating the position.
3. Plug it back in. ✅ The warning clears and the position doesn't jump. No restart is needed.

## 4. Lining up on a target

**Goal:** the line-up routine really ends where it should.

1. Set `testAuto=true`. Put the robot on a measured mark.
2. Mark the spot half a metre ahead, and the 90° heading.
3. Run **Checkout align 0.5 m** with cameras on. Repeat several times.
4. Repeat with `cameras=` empty and `quest=off`.

**Good result:**

* `Align/Outcome` is SUCCESS and the robot actually stops on the mark, every time.
* With old or missing camera data and cameras configured, the outcome is NO_LOCALIZATION.
* An unreachable target gives TIMEOUT. Disabling during the routine gives INTERRUPTED.
* The next action only runs after SUCCESS.

Without cameras, SUCCESS only means the wheels think the robot arrived (`Align/OdometryOnly`). Measure the real stop with tape. Tune on both robots before using line-up for scoring.

## 5. Braking

**Goal:** know how far the robot travels after the driver lets go.

1. Drive at a set speed across a tape line and let go of the stick right at the line.
2. Measure how far the robot goes before it stops.
3. Compare the profile defaults with your chosen `acceleration` and `braking` settings. TEST has input slew plus per-axis acceleration and braking. COMPETITION has no default slew limits.

Aim for repeatable measured stops. Record the controller, slider percentage and speed profile. Compare `Speed/PeakCommandMps` with `Speed/PeakMeasuredMps`. Test diagonal motion plus turn at each slider mark, then compare with Xbox. Keep the same commissioning limit for both.

Use the longest measured stop when planning clearance.

## 6. Moving sensors and the defense robot

Follow [Move cameras and Quest between robots](COMMISSIONING.md#move-cameras-and-quest-between-robots).

1. On COMPETITION, repeat tests 1 to 4 with the newly measured mounts. Check both alliances.
2. On TEST, check `cameras=` is empty, `quest=off` and `testAuto=false`.
3. On TEST, try 00 Hold, a disabled press of Xbox A or stick 2, a manual preset, and normal full-speed defense driving after low-speed checks.

**Good result:** TEST shows no missing-sensor warnings. A manual position lasts through the next enable, and the auto-start backup still works afterward. Both robots' logs replay and match.
