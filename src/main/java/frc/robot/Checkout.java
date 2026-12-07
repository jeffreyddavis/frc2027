package frc.robot;

import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.math.geometry.*;
import org.wpilib.math.kinematics.ChassisVelocities;

/** Half-metre triangular velocity profile, 0.5 m/s peak, in the initial heading. */
final class Checkout {
  static Pose2d end(Pose2d start) {
    return start.transformBy(new Transform2d(.5, 0, Rotation2d.ZERO));
  }

  static Command follow(Drive d) {
    return Command.requiring(d)
        .executing(
            co -> {
              var start = d.pose();
              var end = end(start);
              double began = d.now;
              Logger.recordOutput("Auto/Trajectory", new Pose2d[] {start, end});
              try {
                while (true) {
                  double t = d.now - began;
                  if (t >= 2.25) break;
                  double remaining = Math.max(0, 2 - t),
                      distance = t <= 1 ? .25 * t * t : .5 - .25 * remaining * remaining;
                  double speed = .5 * Math.min(t, remaining);
                  var goal = start.interpolate(end, 2 * distance);
                  d.track(goal);
                  var error = goal.getTranslation().minus(d.pose().getTranslation());
                  double feedX = speed * start.getRotation().getCos(),
                      feedY = speed * start.getRotation().getSin();
                  var correction =
                      d.feedback.apply(
                          d.config,
                          d.now,
                          new ChassisVelocities(
                              5 * error.getX(),
                              5 * error.getY(),
                              Math.clamp(
                                  5 * goal.getRotation().minus(d.heading()).getRadians(), -1, 1)),
                          feedX,
                          feedY);
                  double vx = feedX + correction.vx, vy = feedY + correction.vy;
                  double scale = 1 / Math.max(1, Math.hypot(vx, vy) / .5);
                  var v = new ChassisVelocities(vx * scale, vy * scale, correction.omega);
                  d.path(v.toRobotRelative(d.heading()), new double[4]);
                  co.yield();
                }
              } finally {
                d.stop();
                Logger.recordOutput("Auto/Trajectory", new Pose2d[0]);
              }
            })
        .whenExited(d::stop)
        .named(AutoSource.RELATIVE);
  }
}
