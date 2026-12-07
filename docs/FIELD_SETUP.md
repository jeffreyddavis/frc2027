# 7768 | Before the match

1. Place the robot on the marked start, facing the planned direction. Power on. Stay disabled. Move it only with field permission.
2. Select the auto in the Driver Station. Read the seven lines before leaving.

| Line | Check |
|---|---|
| AUTO | Confirm the exact routine. **00 Hold** stays still. |
| READY | Green **READY** means fresh vision under 2 s, within 0.15 m and 5°. Yellow **CHECK** needs a physical check. Red **NOT_READY** needs the fix below. Neutral **TELEOP** means Drive or no selection. |
| POSE | Check source, fix age, tags, cameras and Quest. Tags clear after 0.5 s. An old VISION label alone proves little. |
| ERROR | Distance and signed heading error. Positive means turn clockwise to correct. |
| MOVE | With reliable vision, nudge by the displayed metres. Face the field from your wall. Positive forward goes away from you. Positive left goes to your left. Reverse negative directions. Recheck. |
| ALLIANCE | Match your wall. |
| DRIVE | Expect OK. |

3. Resolve red before relying on an auto. For unknown alliance, confirm station assignment. For missing start, select a file auto. For incomplete drive or startup failure, stay disabled and call the pit lead. Check named devices or configuration.
4. Without tags, verify placement by hand. Hold joystick **8 for two seconds** while disabled. Confirm “Pose set to”, MANUAL and near-zero error. Yellow is expected. With no start, nothing changes.
5. An accidental short release resets heading. Recheck orientation. Wait for vision or repeat the verified hold. When uncertain, select Hold.

The placement warning starts beyond 0.5 m or 15°. Silence cannot confirm READY. Manual coordinates and presets always use blue origin. Optional Elastic **Pre-match** shows both poses. Its box is green only for READY.
