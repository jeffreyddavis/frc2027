package frc.robot;

import org.wpilib.math.kinematics.ChassisVelocities;

/** Field axes. Discard braking immediately, then budget only increases in feedback. */
final class Correction {
  private ChassisVelocities previous = new ChassisVelocities();
  boolean limited;
  private double last = Double.NaN;

  void clear() {
    last = Double.NaN;
  }

  private static double retained(double before, double goal) {
    return Math.copySign(
        Math.max(0, Math.min(Math.abs(goal), Math.copySign(1, goal) * before)), goal);
  }

  ChassisVelocities apply(RobotConfig c, double now, ChassisVelocities goal) {
    return apply(c, now, goal, 0, 0);
  }

  // Keep feedforward intact. Feedback opposing it may brake all the way to zero immediately.
  ChassisVelocities apply(
      RobotConfig c, double now, ChassisVelocities goal, double feedX, double feedY) {
    return apply(c, now, goal, feedX, feedY, 0, 0);
  }

  ChassisVelocities apply(
      RobotConfig c,
      double now,
      ChassisVelocities goal,
      double feedX,
      double feedY,
      double waypointAngular,
      double pathPeriod) {
    double dt = now - last;
    last = now;
    if (!Double.isFinite(dt) || dt < 0 || dt > .1) {
      previous = new ChassisVelocities();
      dt = .02;
    }
    double x = retained(previous.vx + feedX, goal.vx + feedX) - feedX,
        y = retained(previous.vy + feedY, goal.vy + feedY) - feedY,
        w = retained(previous.omega, goal.omega);
    double dx = goal.vx - x, dy = goal.vy - y, d = Math.hypot(dx, dy);
    // The fork exposes no per-waypoint linear acceleration. Its graph output is all
    // feedback, so this limits translation increases for the entire path.
    double scale = d == 0 ? 1 : Math.min(1, c.correctionAcceleration() * dt / d);
    // Match the fork's nominal step even on a slightly early scheduler tick.
    double turn =
        Math.max(
            c.correctionAngularAcceleration() * dt, waypointAngular * Math.max(dt, pathPeriod));
    limited |= scale < 1 || Math.abs(goal.omega - w) > turn + 1e-12;
    previous =
        new ChassisVelocities(
            x + scale * dx, y + scale * dy, w + Math.clamp(goal.omega - w, -turn, turn));
    return previous;
  }
}
