package frc.robot;

import java.util.Properties;

record ReadyConfig(double readyFixAge, double readyMetres, double readyDegrees) {
  static ReadyConfig parse(Properties p) {
    return new ReadyConfig(
        RobotConfig.positive(p, "readyFixAge", 2),
        RobotConfig.positive(p, "readyMetres", 0.15),
        RobotConfig.positive(p, "readyDegrees", 5));
  }
}
