package frc.robot;

import java.util.function.Supplier;
import org.wpilib.math.kinematics.SwerveModuleVelocity;

/** Recover even when a vendor constructor fails before it returns an object. */
final class RecoveringDrive implements DriveIO {
  private volatile DriveIO hardware;
  private final Retry retry = new Retry();

  RecoveringDrive(Supplier<DriveIO> factory) {
    retry.add(
        "drive hardware construction",
        () -> {
          hardware = factory.get();
          return true;
        });
    retry.start();
  }

  public void read(DriveInputs in, double now) {
    in.absoluteValid = 0;
    in.uptimeValid = in.powerDataValid = in.phoenixReset = in.uptimeDropped = false;
    var io = hardware;
    if (io == null) {
      in.incomplete = retry.remaining();
      in.samples(java.util.List.of());
    } else
      try {
        io.read(in, now);
      } catch (RuntimeException e) {
        // A vendor read may fail before publishing a batch. Never replay the previous batch as new.
        in.samples(java.util.List.of());
        in.fault = "Drive read " + e;
        for (int i = 0; i < 4; i++)
          in.measured[i] = new SwerveModuleVelocity(0, in.measured[i].angle);
      }
  }

  public void write(SwerveModuleVelocity[] v, double[] ff, int stopped) {
    var io = hardware;
    if (io != null) io.write(v, ff, stopped);
  }

  public void stop() {
    var io = hardware;
    if (io != null) io.stop();
  }

  public void close() {
    retry.close();
    if (hardware != null) hardware.close();
  }
}
