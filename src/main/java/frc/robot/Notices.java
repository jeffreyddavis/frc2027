package frc.robot;

import java.util.*;
import org.littletonrobotics.junction.Logger;
import org.wpilib.util.Alert;

/** Allocate each DS alert id once, including across OpMode changes. */
final class Notices {
  private static final Map<String, Alert> alerts = new HashMap<>();

  private static final Map<String, String> warnings = new TreeMap<>();

  static String warnings() {
    return warnings.isEmpty() ? "none" : String.join(" | ", warnings.values());
  }

  static void show(String id, String text, boolean active, Alert.Level level) {
    if (active && level != Alert.Level.LOW) warnings.put(id, text);
    else warnings.remove(id);
    var a = alerts.computeIfAbsent(id, k -> new Alert("Team7768", k, text, level));
    if (!a.getText().equals(text)) a.setText(text);
    if (a.get() != active) a.set(active);
    Logger.recordOutput("Alerts/" + id, active ? text : "");
  }

  static void warning(String id, String text, boolean active) {
    show(id, text, active, Alert.Level.MEDIUM);
  }

  // Called once at startup. Both legacy settings are harmless to the drive.
  static void configuration(RobotConfig config) {
    warning(
        "SpindexerDisabled",
        "Spindexer ID 50 is disabled; motor ignored",
        config.ignoredSpindexer());
    show(
        "LegacyTestController",
        "testController is no longer used; Xbox tests run in Utility mode",
        config.legacyTestController(),
        Alert.Level.LOW);
  }
}
