package frc.robot;

import org.wpilib.math.kinematics.ChassisVelocities;

/** Field axes. Discard braking immediately, then budget only increases in feedback. */
final class Correction {
  private ChassisVelocities previous = new ChassisVelocities();
  private double last = Double.NaN;

  void clear() {
    last = Double.NaN;
  }

  private static double retained(double before, double goal) {
    return Math.copySign(
        Math.max(0, Math.min(Math.abs(goal), Math.copySign(1, goal) * before)), goal);
  }

  ChassisVelocities apply(RobotConfig c, double now, ChassisVelocities goal) {
    double dt = now - last;
    last = now;
    if (!Double.isFinite(dt) || dt < 0 || dt > .1) {
      previous = new ChassisVelocities();
      dt = .02;
    }
    double x = retained(previous.vx, goal.vx),
        y = retained(previous.vy, goal.vy),
        w = retained(previous.omega, goal.omega);
    double dx = goal.vx - x, dy = goal.vy - y, d = Math.hypot(dx, dy);
    double scale = d == 0 ? 1 : Math.min(1, c.correctionAcceleration() * dt / d);
    double turn = c.correctionAngularAcceleration() * dt;
    previous =
        new ChassisVelocities(
            x + scale * dx, y + scale * dy, w + Math.clamp(goal.omega - w, -turn, turn));
    return previous;
  }
}
