# Driving for 7768

The Xbox controller is never used in a match.

1. Put the joystick on USB 0. Center it before enabling **Drive**.
2. Face the field from your wall. Push away to go downfield. Push left to strafe left. Twist to turn. Translation stays field-relative as the robot turns. Red reverses both field axes automatically. Unknown alliance assumes blue. Check the station first.
3. Expect a small quiet zone around center. TEST uses 0.02 and linear response. COMPETITION uses a 0.10 radial deadband and squares the response. Twist scales by 0.7 before deadband and signed squaring.
4. If the stick disconnects, its driving request stops. Allow room to coast. Disable, center, reconnect and verify the port before resuming.

## Joystick

<!-- joystick -->
| Control | Name | Action | When |
|---|---|---|---|
| 8 | Heading or start | Tap for alliance heading. Hold two seconds while disabled to set the selected start. | Disabled or teleop |
<!-- /joystick -->

Use the raw Driver Station index. Check the physical label in practice.

1. **Disabled tap** acts on release. Even 1.9 seconds resets heading only, blue 0° or red 180°. Face straight downfield first. Enabling before release loses the tap. The pose label stays. A change over 10° by default clears fresh vision. Wait for tags or verify the marked start for fallback.
2. **Disabled hold** for two full seconds sets position and heading from the selected alliance start. Place the robot there first. Look for MANUAL. Hold and relative routines have no start. Vision can replace manual placement.
3. **Teleop** resets heading immediately on press. Center the stick and face downfield first. Holding adds nothing. Autonomous and Test controls ignore button 8 while enabled.

## Read the station

Before enable use the [field card](FIELD_SETUP.md). The placement warning starts beyond 0.5 m or 15°. Green READY needs fresh vision under two seconds and placement within 0.15 m and 5°. Manual dashboard coordinates and presets always use blue origin, even on red.

On enable, MODE identifies the routine. POSE gives its source. WARNINGS summarizes alerts. ALIGN shows the last alignment result when available.

* **Act now.** Disable for unexpected motion, a stopped corner or unsafe steering. A drive warning can leave other wheels powered. Report wrong mode, placement hold or limited correction to the coach. Never try to fix autonomous heading with button 8.
* **Before the next precise move.** Check `Align/Outcome`. Only SUCCESS permits a gated follow-up. TIMEOUT missed settling, INTERRUPTED was cancelled and NO_LOCALIZATION lacks a usable fix. Reposition under driver control when safe. Even success can drift on odometry alone.
* **Tell the coach.** Missing heartbeat, no valid pose, unseeded teleop or lost Quest tracking reduces confidence. Wheels can still track motion. Avoid precision actions. Stop if direction is unreliable.
* **After the match.** Note the time. Have the pit crew check power, tracking, tags, pipelines and mount agreement in the [developer guide](DEVELOPER.md). An ignored Xbox notice is expected under field control. Unplug it in the pit.
