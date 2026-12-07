# Driver guide

This page is for the driver and the drive coach. It covers how the robot drives, what every button does, and what the Driver Station tells you during a match.

Before the match, the field setup crew follows the [field setup card](FIELD_SETUP.md). You don't need to read it, but you should know that it exists.

## Before you get to the field

1. Plug the **joystick** into the Driver Station laptop. In the Driver Station's USB tab it must be in **slot 0**.
2. **Do not bring the Xbox controller to the field.** It is only for testing in the pit, and the robot ignores it during a match. If one is plugged in, unplug it.
3. Center the joystick and let go of it before anyone enables the robot.
4. Check that the Driver Station shows the right alliance color (red or blue). If the alliance is unknown, the robot assumes blue. On the red alliance, that would make the controls go the wrong way.

## How the robot drives

The robot drives **field-relative**. That means directions are about the field as you see it from your driver station wall, not about which way the robot is facing.

| You do this | The robot does this |
|---|---|
| Push the stick away from you | Drives away from your wall, down the field |
| Pull the stick toward you | Drives toward your wall |
| Push the stick left | Drives to your left |
| Push the stick right | Drives to your right |
| Twist the stick left (counterclockwise) | Turns left (counterclockwise) |
| Twist the stick right (clockwise) | Turns right (clockwise) |

* The robot can drive one way while facing another way. Pushing away from you always sends it away from you, even if it is turned sideways.
* Red alliance works the same way. The code flips it for you.
* Near the center of the stick there is a small dead zone, so a tiny touch does nothing.
* On the competition robot, small pushes give slow, fine movement and a full push gives full speed. On the test robot, speed rises evenly as you push.
* If the joystick comes unplugged, the robot stops driving. It may coast a short way first. Disable, plug the joystick back in, center it, then enable again.

## Joystick buttons

The table below is generated from the robot code, so it always matches what the robot does.

<!-- joystick -->
| Control | Name | Action | When |
|---|---|---|---|
| 8 | Heading or start | Tap for alliance heading. Hold two seconds while disabled to set the selected start. | Disabled or teleop |
<!-- /joystick -->

Button numbers in this guide are the numbers **printed on the joystick**. Before your first practice, have a programmer check each button once on the Driver Station with you (the [developer guide](DEVELOPER.md) shows how), so you know the robot reacts to the button you expect.

### Button 8 during teleop: fix "forward"

Use this when pushing the stick away from you does **not** send the robot straight down the field. That means the robot has lost track of which way it is facing.

1. Drive or turn the robot so its front points straight away from your wall, down the field.
2. Press button 8 once.
3. The robot now treats the way it is facing as "away from you". Pushing the stick away should send it straight down the field again.

If you press button 8 while the robot faces some other direction, the robot will believe that direction is "away from you" and every push will be off by that angle. Point it straight down the field first.

### Button 8 during autonomous

Button 8 does nothing during autonomous. Don't press it.

### Button 8 before the match (robot disabled)

This is for the field setup crew, not for driving. It is explained on the [field setup card](FIELD_SETUP.md).

* A **short tap** sets which way the robot faces, the same as in teleop. It takes effect when you let go. If that changes the heading by more than 10°, the robot also stops trusting the position it got from the cameras or the crew, and the crew has to set it again.
* **Holding it for two seconds** tells the robot "I am sitting exactly on the start spot for the selected auto".

Don't touch button 8 while the robot sits on the field waiting for the match unless the field setup crew asks you to.

## What the Driver Station shows during the match

While the robot is enabled, the Driver Station message area shows up to four lines.

| Line | What it means |
|---|---|
| MODE | The routine that is running. During teleop it should say **Drive**. During autonomous it should be the auto your drive coach picked. |
| POSE | Where the robot thinks it is came from. See the next table. |
| WARNINGS | Problems the robot has noticed right now. **none** means everything is fine. More than one warning is separated by a bar. |
| ALIGN | Only shows after the robot tries to line up on a target. **SUCCESS** means it lined up. Anything else means it did not. |

### POSE

| POSE says | What it means for you |
|---|---|
| VISION | The cameras placed the robot on the field. This is the best case. |
| MANUAL | The crew set the position by hand before the match. This is fine if they placed the robot carefully. |
| AUTO_FALLBACK | The robot assumed it started exactly on the auto's start spot because the cameras gave it nothing. It is usually fine, but small errors are possible. |
| UNSEEDED | The robot has no idea where it is on the field. Driving still works. Only use button 8 if "away from you" is wrong. Tell the coach after the match. |

### Common warnings

| Warning text contains | What to do |
|---|---|
| Missing driver joystick on port 0 | The joystick is unplugged or in the wrong USB slot. The robot will not drive. Disable, fix the cable or the slot, center the stick, then enable. |
| Xbox on port 0 | The Xbox controller is in slot 0. Unplug it and put the joystick in slot 0. |
| Port 0 needs a joystick with axes 0, 1 and 2 | Something other than the joystick is in slot 0. Put the joystick there. |
| Unexpected port 0 type | The robot doesn't recognize the joystick type. Usually you can still drive. Tell a programmer after the match. |
| Test controller ignored | An Xbox controller is plugged in. The robot is ignoring it, which is correct. Unplug it after the match. |
| Teleop started without a field pose | The robot doesn't know where it is. You can still drive. Use button 8 if "away from you" is wrong. |
| QuestNav disconnected or tracking lost | One of the position sensors has dropped out. Keep driving. Tell the coach after the match. |
| missing heartbeat | A camera has stopped talking to the robot. Keep driving. Tell the coach after the match. |
| module signal unavailable, or Stale odometry | A wheel sensor has dropped out. The robot may drive a little oddly. If it becomes hard to control, disable. |
| REV module stopped, check CANcoder | On the test robot, one wheel has stopped itself because its angle sensor failed. Expect the robot to pull to one side. Disable if it isn't safe. |
| Disconnected gyro | The robot's heading sensor dropped out. Field-relative driving can slowly drift. Use button 8 if "away from you" goes wrong. |
| Drive configuration incomplete, Drive communications, or Drive read or output errors | Part of the drivetrain is not responding. Disable if the robot drives strangely. Tell the pit crew. |
| Placement error, holding | During autonomous the robot was too far from its start spot, so it is staying still on purpose. |
| Placement error, limiting correction | During autonomous the robot was a bit off its start spot, so it is moving more gently than normal. |
| Cannot start selected auto, holding | The selected auto failed to load, so the robot is staying still. Tell the pit crew. |

## When something goes wrong

**Disable the robot right away** if it moves when you aren't asking it to, if a wheel stops or points the wrong way, or if it is about to hit something. Don't wait for a warning. A warning on one wheel can leave the other wheels driving.

| Problem | What to do |
|---|---|
| Pushing away from you doesn't drive down the field | Point the robot straight down the field, then press button 8. |
| Every direction is backwards | Check the alliance color in the Driver Station. Tell the coach. |
| The robot doesn't move at all | Check the joystick is in slot 0 and that MODE says Drive. Look at WARNINGS. |
| The robot drives, but jerks or pulls | Read WARNINGS and tell the coach after the match. Disable if it isn't safe. |

## After the match

Tell the pit crew:

* the time in the match when anything went wrong,
* any warnings you saw, and what POSE said,
* anything strange the robot did.

The pit crew uses the [developer guide](DEVELOPER.md) to look into it.
