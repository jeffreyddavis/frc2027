package frc.robot;

import java.util.List;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.*;

/** Ideal wheel tracking. No slip, current model or vendor JNI. */
final class DriveIOSim implements DriveIO {
  private final SwerveDriveKinematics k;
  private final double[] distance = new double[4];
  org.wpilib.math.geometry.Pose2d truth =
      new org.wpilib.math.geometry.Pose2d(
          2, Boolean.parseBoolean(System.getenv("FRC_SIM_OFFSET")) ? 2.3 : 2, Rotation2d.ZERO);
  private double yaw, last = Double.NaN;
  private SwerveModuleVelocity[] wheels;

  DriveIOSim(SwerveDriveKinematics k) {
    this.k = k;
    stop();
  }

  public void stop() {
    wheels = k.toWheelVelocities(new ChassisVelocities());
  }

  public void write(SwerveModuleVelocity[] targets) {
    wheels = targets;
  }

  public void read(DriveInputs in, double now) {
    double dt = Double.isNaN(last) ? 0 : now - last;
    last = now;
    var velocity = k.toChassisVelocities(wheels);
    truth = truth.plus(velocity.toTwist2d(dt).exp());
    yaw += velocity.omega * dt;
    var p = new SwerveModulePosition[4];
    for (int i = 0; i < 4; i++) {
      distance[i] += wheels[i].velocity * dt;
      p[i] = new SwerveModulePosition(distance[i], wheels[i].angle);
    }
    in.measured = wheels;
    // Integration ends at the logged loop time, already in monotonic seconds.
    in.samples(List.of(new Sample(now, new Rotation2d(yaw), p)));
    in.healthy = true;
    in.fault = "";
  }
}
