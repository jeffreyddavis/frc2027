# Driver guide

This page is for the driver and the drive coach. It covers how the robot drives, what every button does, and what the Driver Station tells you during a match.

Before the match, the field setup crew follows the [field setup card](FIELD_SETUP.md). You don't need to read it, but you should know that it exists.

## Before you get to the field

1. Plug in the controller you plan to drive with. **An Xbox always wins over the flight stick**, including at a match. USB 1 wins among Xbox controllers, then the lowest Xbox slot. With no Xbox, the first matching joystick drives. The usual model is a T.16000M. Unplug extra controllers while disabled.
2. Check `Driver/Selected` with your programmer. Only the selected device can drive or set heading. Xbox test buttons are locked out of Drive.
3. Center both sticks or center the flight stick and its twist. Release A and the heading and start buttons. Stay centered for at least **0.1 second** after enabling Drive, after any swap and after a disconnect. The slider can be anywhere. Wait for `Driver/CenteredAndReady`.
4. Check that the Driver Station shows the right alliance color (red or blue). If the alliance is unknown, the robot assumes blue. On the red alliance, that would make the controls go the wrong way.

At the start of teleop, let go of the sticks for a moment so the robot can start driving. If you see “Centre the sticks to start driving”, release the sticks and reset buttons.

## How the robot drives

The robot drives **field-relative**. That means directions are about the field as you see it from your driver station wall, not about which way the robot is facing.

| You do this | The robot does this |
|---|---|
| Push the stick away from you | Drives away from your wall, down the field |
| Pull the stick toward you | Drives toward your wall |
| Push the stick left | Drives to your left |
| Push the stick right | Drives to your right |
| Move the Xbox right stick left or twist the flight stick left | Turns counterclockwise |
| Move the Xbox right stick right or twist the flight stick right | Turns clockwise |

Use the **left Xbox stick** or the flight stick for movement. The robot can drive one way while facing another. Red alliance works the same way. Both robots soften small movements near center.

**Xbox always has the full configured range.** Neither trigger changes it. On the flight stick, push the slider forward for full speed, halfway for half speed, or all the way back for zero. It limits turning and driving together. A lower setting takes effect immediately, though the robot takes time to slow down.

If a cable comes loose, the robot stops commanding motion. **Disable before changing cables.** Center and release the next controller, check the selected device, then enable and wait centered again. A connected Xbox with bad inputs blocks driving until fixed or unplugged.

## Joystick buttons

The table below is generated from the robot code, so it always matches what the robot does.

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

Button numbers in this guide are the numbers **printed on the joystick**. Before your first practice, have a programmer check each button once on the Driver Station with you (the [developer guide](DEVELOPER.md) shows how), so you know the robot reacts to the button you expect.

### Fixing forward

1. Stop and point the front straight down the field away from your wall. Check the alliance color.
2. On the active controller press **Xbox A**, **TEST stick 2** or **COMPETITION stick 8** once. This aligns forward with your alliance while keeping the robot’s position.
3. Check with a small forward push. If direction is unreliable, disable and call the pit crew. Wheel tracking can drift during a heading sensor outage.

Autonomous ignores these buttons. In Drive, Xbox A only aligns heading. The other Xbox pit actions, including Back + Start, work only in **Utility → Test controls** off the field.

### While disabled

Only reset at the setup crew’s request. A short COMPETITION stick 8 tap acts on release. Xbox A and TEST stick 2 act on press. A large heading change (over 10° by default) requires the crew to confirm placement again.

On either robot, **hold Xbox Menu (Start) or flight stick 8 for two seconds** while disabled to set the selected auto start. Release Menu before enabling Drive. See the [field setup card](FIELD_SETUP.md). If Xbox is selected, the flight stick is ignored.

## What the Driver Station shows during the match

During the pause after auto, **TELEOP** with Drive selected is normal. Leave Drive selected. If you see a warning about spindexer 50, the motor stays off and you can still drive.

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
| UNSEEDED | The robot has no idea where it is on the field. Driving still works. Only use your heading button if "away from you" is wrong. Tell the coach after the match. |

### Common warnings

| Warning text contains | What to do |
|---|---|
| Connect an Xbox or configured joystick | Disable and check the cable and the name in the USB tab. |
| Invalid driver axes or reset on USB | Disable and check that device’s axes, buttons and slider. Recenter after fixing it. |
| Teleop started without a field pose | The robot doesn't know where it is. You can still drive. Use your heading button if "away from you" is wrong. |
| QuestNav disconnected or tracking lost | One of the position sensors has dropped out. Keep driving. Tell the coach after the match. |
| missing heartbeat | A camera has stopped talking to the robot. Keep driving. Tell the coach after the match. |
| module signal unavailable, or Stale odometry | A wheel sensor has dropped out. The robot may drive a little oddly. If it becomes hard to control, disable. |
| REV module stopped, check CANcoder | On the test robot, one wheel has stopped itself because its angle sensor failed. Expect the robot to pull to one side. Disable if it isn't safe. |
| Disconnected gyro | The robot's heading sensor dropped out. The robot uses wheel motion while the sensor recovers. If direction becomes unreliable, disable. |
| Drive configuration incomplete, Drive communications, or Drive read or output errors | Part of the drivetrain is not responding. Disable if the robot drives strangely. Tell the pit crew. |
| Placement error, holding | During autonomous the robot was too far from its start spot, so it is staying still on purpose. |
| Placement error, limiting correction | During autonomous the robot was a bit off its start spot, so it is moving more gently than normal. |
| Cannot start selected auto, holding | The selected auto failed to load, so the robot is staying still. Tell the pit crew. |

## When something goes wrong

**Disable the robot right away** if it moves when you aren't asking it to, if a wheel stops or points the wrong way, or if it is about to hit something. Don't wait for a warning. A warning on one wheel can leave the other wheels driving.

| Problem | What to do |
|---|---|
| Pushing away from you doesn't drive down the field | Point the robot straight down the field, then press your heading button. |
| Every direction is backwards | Check the alliance color in the Driver Station. Tell the coach. |
| The robot doesn't move at all | Check MODE says Drive, confirm which controller is selected and recenter it. Check the flight stick slider. Look at WARNINGS. |
| The robot drives, but jerks or pulls | Read WARNINGS and tell the coach after the match. Disable if it isn't safe. |

## After the match

Tell the pit crew:

* the time in the match when anything went wrong,
* any warnings you saw, and what POSE said,
* anything strange the robot did.

The pit crew uses the [developer guide](DEVELOPER.md) to look into it.
