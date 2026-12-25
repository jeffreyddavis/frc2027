package frc.robot;

import org.wpilib.math.geometry.Rotation2d;

/**
 * An odometry angle with a continuous reference across Pigeon restarts. Only a change between
 * consecutive trusted yaw samples can turn the odometry frame. The pose estimator owns the separate
 * field offset (driver alignment, autonomous placement and vision).
 */
final class ContinuousHeading {
  private static final double SETTLE_SECONDS = 0.080;
  private static final double MAX_GAP_SECONDS = 0.050;
  private final double maxRate;
  private Rotation2d heading = Rotation2d.ZERO;
  private Rotation2d previousYaw;
  private double lastTime = Double.NaN;
  private double trustAfter = Double.NEGATIVE_INFINITY;
  private boolean wheelMode = true;
  private int rejectedSteps;
  private int reacquisitions;
  private double lastRecoveryStepDeg;

  ContinuousHeading(double maxAngularSpeedRadPerSec) {
    // Allow transient motion above the powered turn rate and CAN timing jitter.
    maxRate = 2.0 * maxAngularSpeedRadPerSec;
  }

  void invalidate() {
    previousYaw = null;
    wheelMode = true;
  }

  Rotation2d update(double time, Rotation2d yaw, double wheelDelta) {
    double dt = time - lastTime;
    if (!Double.isFinite(time) || (Double.isFinite(lastTime) && dt <= 0.0)) {
      invalidate();
      return heading;
    }
    lastTime = time;
    boolean gap = !Double.isFinite(dt) || dt > MAX_GAP_SECONDS + 1e-9;
    if (gap) invalidate();
    double maxStep = Math.toRadians(2.0) + maxRate * (gap ? 0.0 : dt);
    // A bad encoder sample or a long gap cannot safely supply a rotation estimate.
    double delta =
        !gap && Double.isFinite(wheelDelta) && Math.abs(wheelDelta) <= maxStep ? wheelDelta : 0.0;
    boolean useWheels = true;
    if (yaw == null || !Double.isFinite(yaw.getRadians())) {
      invalidate();
    } else {
      if (previousYaw == null) {
        // Anchor to this new sensor reference. Do not overwrite the accumulated heading.
        trustAfter = time + SETTLE_SECONDS;
      } else {
        double change = yaw.minus(previousYaw).getRadians(); // Wraps through +/-180 degrees.
        if (Math.abs(change) > maxStep) {
          // A reset can occur between polls even if no disconnected frame was logged.
          rejectedSteps++;
          trustAfter = time + SETTLE_SECONDS;
        } else if (time + 1e-9 >= trustAfter) {
          delta = change;
          useWheels = false;
          if (wheelMode) {
            reacquisitions++;
            lastRecoveryStepDeg = Math.toDegrees(delta);
          }
        }
      }
      previousYaw = yaw;
    }
    wheelMode = useWheels;
    heading = heading.plus(Rotation2d.fromRadians(delta));
    return heading;
  }

  boolean usingWheels() {
    return wheelMode;
  }

  int rejectedSteps() {
    return rejectedSteps;
  }

  int reacquisitions() {
    return reacquisitions;
  }

  double lastRecoveryStepDeg() {
    return lastRecoveryStepDeg;
  }
}
