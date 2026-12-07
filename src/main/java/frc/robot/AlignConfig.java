package frc.robot;

import java.util.Properties;

record AlignConfig(
    double toleranceMetres,
    double toleranceDegrees,
    double settleMps,
    double settleDegPerSec,
    double settleSeconds,
    double alignTimeout,
    double alignMaxMps,
    double alignMaxDegPerSec,
    double alignMaxFixAge,
    double alignTranslationP,
    double alignHeadingP) {
  static AlignConfig parse(Properties p) {
    return new AlignConfig(
        RobotConfig.positive(p, "toleranceMetres", 0.03),
        RobotConfig.positive(p, "toleranceDegrees", 2),
        RobotConfig.positive(p, "settleMps", 0.05),
        RobotConfig.positive(p, "settleDegPerSec", 5),
        RobotConfig.positive(p, "settleSeconds", 0.25),
        RobotConfig.positive(p, "alignTimeout", 2),
        RobotConfig.positive(p, "alignMaxMps", 1.5),
        RobotConfig.positive(p, "alignMaxDegPerSec", 180),
        RobotConfig.positive(p, "alignMaxFixAge", 1),
        RobotConfig.positive(p, "alignTranslationP", 5),
        RobotConfig.positive(p, "alignHeadingP", 5));
  }
}
