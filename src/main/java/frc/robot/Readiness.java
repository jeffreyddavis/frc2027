package frc.robot;

import org.wpilib.math.geometry.Pose2d;

record Readiness(Level level, String reason) {
  enum Level {
    TELEOP,
    READY,
    CHECK,
    NOT_READY
  }

  record Placement(
      double dx, double dy, double metres, double degrees, double forward, double left) {
    static Placement of(Pose2d pose, Pose2d start, boolean red) {
      if (start == null) return new Placement(0, 0, -1, 0, 0, 0);
      double x = pose.getX() - start.getX(), y = pose.getY() - start.getY(), sign = red ? 1 : -1;
      return new Placement(
          x,
          y,
          Math.hypot(x, y),
          pose.getRotation().minus(start.getRotation()).getDegrees(),
          sign * x,
          sign * y);
    }
  }

  static final class MatchProgress {
    private String match = "";
    private boolean ranAuto;

    boolean requiresAuto(boolean fms, String current, boolean autonomousEnabled) {
      if (!fms || !match.equals(current)) ranAuto = false;
      match = current;
      if (fms && autonomousEnabled) ranAuto = true;
      return fms && !ranAuto;
    }
  }

  record Inputs(
      String name,
      boolean known,
      boolean requiresAuto,
      String incomplete,
      boolean cameras,
      PoseSeeder.State state,
      boolean fresh,
      double age,
      Placement error,
      ReadyConfig limits) {}

  static Readiness evaluate(Inputs i) {
    if (!i.incomplete.isBlank())
      return new Readiness(Level.NOT_READY, "drive configuration incomplete - " + i.incomplete);
    boolean utility = i.name.equals(TestControls.MODE);
    if (i.name.isEmpty() || i.name.equals("Drive") || utility) {
      if (i.requiresAuto) return new Readiness(Level.NOT_READY, "FMS attached, no auto selected");
      return new Readiness(
          Level.TELEOP, (utility ? "test controls" : "teleop selected") + ", pose " + i.state);
    }
    if (!i.known) return new Readiness(Level.NOT_READY, "alliance unknown");
    if (i.name.equals("00 Hold")) return new Readiness(Level.CHECK, "NO AUTO POSE");
    if (i.error.metres < 0) return new Readiness(Level.NOT_READY, "no auto start pose");
    if (i.state == PoseSeeder.State.MANUAL && i.fresh)
      return new Readiness(Level.CHECK, "manual pose - verify placement");
    if (!i.cameras) return new Readiness(Level.CHECK, "no cameras - auto start pose will be used");
    if (i.state != PoseSeeder.State.VISION || !i.fresh)
      return new Readiness(Level.CHECK, "no vision fix - auto start pose will be used");
    if (i.age < 0 || i.age >= i.limits.readyFixAge())
      return new Readiness(Level.CHECK, "vision fix too old");
    if (i.error.metres > i.limits.readyMetres()) return new Readiness(Level.CHECK, "move to start");
    if (Math.abs(i.error.degrees) > i.limits.readyDegrees())
      return new Readiness(Level.CHECK, "check heading");
    return new Readiness(Level.READY, "placement verified");
  }
}
