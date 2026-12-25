package frc.robot;

import java.util.*;
import org.littletonrobotics.junction.AutoLog;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.*;

interface DriveIO extends AutoCloseable {
  // Bits 0..3 are FL, FR, BL, BR. Bit 4 is yaw. Values with clear bits are ignored.
  record Sample(double time, Rotation2d yaw, SwerveModulePosition[] positions, int valid) {
    Sample(double time, Rotation2d yaw, SwerveModulePosition[] positions) {
      this(time, yaw, positions, 31);
    }
  }

  @AutoLog
  class DriveInputs {
    public boolean healthy;
    public boolean phoenixReset,
        uptimeDropped,
        uptimeValid,
        powerDataValid,
        undervoltageSticky,
        bootEnabledSticky,
        rioBrownout;
    public double pigeonUptimeSec, pigeonVolts, rioVolts;
    public int absoluteValid;
    public long[] staleEncoderReads = new long[4];
    public String fault = "", can = "", incomplete = "";
    public String[] faults = {};
    public int[] phoenixFaultWords = new int[13];
    public long dropped, busErrors, busOff, txFull;
    public double busUtilization;
    public double[] driveAmps = new double[4],
        turnAmps = new double[4],
        driveVolts = new double[4],
        turnVolts = new double[4];
    public SwerveModuleVelocity[] measured = {
      new SwerveModuleVelocity(),
      new SwerveModuleVelocity(),
      new SwerveModuleVelocity(),
      new SwerveModuleVelocity()
    };
    public double[] times = {};
    public Rotation2d[] yaw = {};
    public int[] valid = {};
    public SwerveModulePosition[] positions = {};

    void samples(List<Sample> batch) {
      times = batch.stream().mapToDouble(Sample::time).toArray();
      yaw = batch.stream().map(Sample::yaw).toArray(Rotation2d[]::new);
      valid = batch.stream().mapToInt(Sample::valid).toArray();
      positions =
          batch.stream()
              .flatMap(s -> Arrays.stream(s.positions()))
              .toArray(SwerveModulePosition[]::new);
      healthy = !batch.isEmpty() && batch.getLast().valid() == 31;
    }
  }

  default void read(DriveInputs in, double now) {}

  default void write(SwerveModuleVelocity[] targets) {}

  default void write(SwerveModuleVelocity[] targets, double[] volts) {
    write(targets);
  }

  default void write(SwerveModuleVelocity[] targets, double[] volts, int stopped) {
    write(targets, volts);
  }

  default void stop() {}

  default void close() {
    stop();
  }
}
