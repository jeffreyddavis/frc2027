# Field setup card

Use this card every match, before the robot is enabled. It takes about a minute. The goal is simple: **make sure the robot knows exactly where it is sitting.**

Button numbers on this card are the numbers printed on the joystick.

## 1. Place the robot

1. Put the robot on the start spot for the auto your drive coach picked. Face it the way that auto expects.
2. Turn the robot on. **Leave it disabled.**
3. Make sure nothing blocks the cameras' view of the AprilTags on the field walls.
4. Give the robot about 30 seconds to find the tags.

## 2. Pick the auto

1. In the Driver Station, choose the auto from the OpMode list while the robot is disabled.
2. Check the alliance color in the Driver Station is right.

## 3. Read the Driver Station

The Driver Station message area shows seven lines while the robot is disabled.

| Line | What to check |
|---|---|
| AUTO | It names the auto you picked. **00 Hold** means the robot will sit still during autonomous. |
| READY | The color tells you whether you're done. See the next section. |
| POSE | Where the robot's position came from, for example `VISION fix 0.35s tags 2 cameras 2 Quest no`. VISION with a small fix time means the cameras can see tags right now. |
| ERROR | How far the robot is from the start spot, then how far its heading is off. Example: `0.08 m, +3.0 deg`. |
| MOVE | Which way to push the robot to fix the error. Example: `forward +0.05 m, left -0.03 m`. |
| ALLIANCE | It must match your alliance color. |
| DRIVE | It must say **OK**. |

## 4. Is it ready?

| READY line | What it means | What to do |
|---|---|---|
| Green **READY** placement verified | The cameras confirm the robot is on its start spot. | Nothing. You're done. |
| Yellow **CHECK** move to start | The robot is more than 15 cm from the start spot. | Nudge the robot using MOVE (below), wait a few seconds, and read again. |
| Yellow **CHECK** check heading | The robot is turned more than 5° from the start heading. | Rotate the robot using ERROR (below), wait a few seconds, and read again. |
| Yellow **CHECK** vision fix too old | The cameras haven't seen tags in the last 2 seconds. | Make sure nothing blocks the cameras and wait. If it doesn't turn green, treat it like "no vision fix". |
| Yellow **CHECK** no vision fix, or no cameras | The robot will assume it is exactly on the start spot. | Line it up carefully by eye with the field marks. Then use the hold below. |
| Yellow **CHECK** manual pose - verify placement | Someone told the robot it is on the start spot. | Make sure it really is. |
| Yellow **CHECK** NO AUTO POSE | 00 Hold is selected, so the robot won't move during autonomous. | Nothing, if Hold is what the coach wants. |
| Red **NOT_READY** no auto start pose | The selected auto has no start spot. | Pick a different auto, or pick 00 Hold. |
| Red **NOT_READY** alliance unknown | The Driver Station doesn't know your alliance. | Check the station assignment with the field staff. |
| Red **NOT_READY** FMS attached, no auto selected | The field is connected and no auto is picked before the match. | Pick the auto in the Driver Station. |
| Red **NOT_READY** drive configuration incomplete | Part of the drivetrain isn't responding. | Keep the robot disabled and get the pit lead. |
| Plain **TELEOP** | No auto is selected, or Drive or Test controls is selected. This is normal in the pause after auto. | Before the match, pick the auto. After auto, leave Drive selected. |

### Using MOVE

Stand behind your driver station wall, looking at the field.

* **forward +** means push the robot **away from you** by that many metres. **forward −** means pull it **toward you**.
* **left +** means push the robot to **your left**. **left −** means push it to **your right**.

Only trust MOVE when POSE says VISION. Any other pose source means the robot is guessing.

### Using the heading number in ERROR

Looking down at the robot from above:

* A **positive** number means turn the robot **clockwise** by that many degrees.
* A **negative** number means turn it **counterclockwise**.

## 5. Buttons that help (robot disabled)

Check the selected controller. Ask a programmer to check the name of any spare joystick. Let go of the sticks for 0.1 second when Drive starts. Xbox takes priority. While disabled, hold Menu on the Xbox, or button 8 on the joystick, for 2 seconds.

| Do this on the active controller | What happens | When to use it |
|---|---|---|
| **Hold Xbox Menu or joystick 8 for 2 seconds** | The robot sets its position to the selected auto's start spot. POSE changes to MANUAL. The Driver Station shows "Pose set to …". | Only when the cameras can't see tags and you have lined the robot up carefully by hand. |
| Xbox A, TEST stick 2 or a short COMPETITION stick 8 tap | Resets which way the robot thinks it is facing. If that turns its heading by more than 10°, it also forgets the position from the cameras or from a hold. | Normally you don't need this. After an accidental tap, wait for POSE to say VISION again, or redo the 2-second hold. |

If the cameras later see tags, they replace a manual position. That's fine.

## 6. Last checks

* AUTO names the right auto.
* ALLIANCE is right.
* DRIVE says OK.
* READY is green, or it is yellow and you have checked the placement by eye.
* No one touches the robot or the controller after this.

If you're unsure, pick **00 Hold**. The robot then stays still in autonomous and the driver can still drive in teleop.

## Optional: Elastic dashboard

If the team laptop runs Elastic with the team layout, its **Pre-match** tab shows the same information. The field picture shows where the robot thinks it is and where the start spot is. The **Ready for auto** box turns green only for READY. Read the reason on the Driver Station for anything else.

Programmers set up Elastic using the [developer guide](DEVELOPER.md).
