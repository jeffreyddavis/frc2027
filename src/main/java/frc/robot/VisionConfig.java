package frc.robot;

import java.util.Properties;

record VisionConfig(
    double refineMaxDistance,
    double refineMinInterval,
    double seedWindowSeconds,
    double visionGateMetres,
    double visionGateDegrees,
    double reseedMetres,
    double reseedDegrees,
    int reseedFrames,
    double visionExpiry,
    double visionFuture,
    double visionHold,
    double reseedMaxDegPerSec,
    double visionSpinGain,
    double visionAgeGain,
    double singleTagHeading,
    double mt2MatchSeconds,
    double questLinear,
    double questAngular) {
  VisionConfig {
    if (visionExpiry > 1.5
        || visionHold >= visionExpiry
        || visionFuture > 1
        || singleTagHeading < 1
        || mt2MatchSeconds > .05) throw new IllegalArgumentException("Invalid vision limits");
  }

  static VisionConfig parse(Properties p) {
    int n = Integer.parseInt(p.getProperty("reseedFrames", "5").trim());
    if (n < 2 || n > 100) throw new IllegalArgumentException("reseedFrames must be 2..100");
    return new VisionConfig(
        RobotConfig.positive(p, "refineMaxDistance", 4),
        RobotConfig.positive(p, "refineMinInterval", 1),
        RobotConfig.positive(p, "seedWindowSeconds", 1),
        RobotConfig.positive(p, "visionGateMetres", 2),
        RobotConfig.positive(p, "visionGateDegrees", 60),
        RobotConfig.positive(p, "reseedMetres", 0.3),
        RobotConfig.positive(p, "reseedDegrees", 10),
        (int) RobotConfig.positive(p, "reseedFrames", 5),
        RobotConfig.positive(p, "visionExpiry", 1),
        RobotConfig.nonnegative(p, "visionFuture", 0.02),
        RobotConfig.nonnegative(p, "visionHold", 0.06),
        RobotConfig.positive(p, "reseedMaxDegPerSec", 90),
        RobotConfig.nonnegative(p, "visionSpinGain", 0.25),
        RobotConfig.nonnegative(p, "visionAgeGain", 1),
        RobotConfig.positive(p, "singleTagHeading", 3),
        RobotConfig.nonnegative(p, "mt2MatchSeconds", 0.01),
        RobotConfig.positive(p, "questLinear", 0.02),
        RobotConfig.positive(p, "questAngular", 0.035));
  }
}
