package frc.robot;

import static frc.robot.Sparks.*;

import com.ctre.phoenix6.*;
import com.ctre.phoenix6.hardware.*;
import com.revrobotics.*;
import com.revrobotics.spark.*;
import com.revrobotics.spark.config.*;
import java.util.*;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.*;
import org.wpilib.system.RobotController;

/** Test robot. CANcoder magnet calibration and steering SPARK settings live on the devices. */
final class DriveIORev implements DriveIO {
  // REV has no synchronized batch timestamp. Use logged loop seconds unchanged.
  static Sample loopSample(double now, Rotation2d yaw, SwerveModulePosition[] p, int mask) {
    return new Sample(now, yaw, p, mask);
  }

  static boolean encoderFresh(DriveInputs in, int module, boolean timestampValid, double age) {
    if (timestampValid && age >= -.002 && age <= .100) return true;
    in.staleEncoderReads[module]++;
    return false;
  }

  static double steer(boolean valid, java.util.function.DoubleSupplier pid) {
    return valid ? pid.getAsDouble() : 0;
  }

  record IDs(int drive, int turn, int absolute, int sign) {}

  static final IDs[] IDS = {
    new IDs(2, 3, 4, 1), new IDs(5, 6, 7, -1), new IDs(11, 12, 10, 1), new IDs(8, 9, 13, -1)
  };
  static final int PIGEON = 14;
  static final double METRES_PER_REV = 0.3191858136 / 6.75;
  final Retry retry = new Retry();
  final CANPort port;
  final CANBus bus;
  private String outputError = "";
  private final Pigeon2 gyro;
  private final PigeonHealth health;
  final FaultNames.Phoenix gyroFaults;
  final Wheel[] wheels = new Wheel[4];

  DriveIORev(CANPort port) {
    this.port = port;
    bus = new CANBus(port);
    gyro = new Pigeon2(PIGEON, bus);
    health = new PigeonHealth(gyro, retry);
    gyroFaults = FaultNames.named(gyro);
    var yaw = gyro.getYaw();
    retry.add("Pigeon yaw rate", () -> yaw.setUpdateFrequency(100).isOK());
    for (int i = 0; i < 4; i++) wheels[i] = new Wheel(port, IDS[i]);
    stop();
    retry.start();
  }

  final class Wheel {
    final IDs ids;
    final SparkMax drive, turn;
    final CANcoder absolute;
    final FaultNames.Phoenix encoderFaults;
    boolean valid;
    final PIDController pid = new PIDController(1, 0, 0);

    double angle;

    Wheel(CANPort port, IDs ids) {
      this.ids = ids;
      drive = spark(port, ids.drive());
      turn = spark(port, ids.turn());
      absolute = new CANcoder(ids.absolute(), bus);
      var config = new SparkMaxConfig();
      config.inverted(false).idleMode(SparkBaseConfig.IdleMode.kBrake).openLoopRampRate(0);
      retry.add(
          "SPARK " + ids.drive(),
          () ->
              drive.configure(
                      config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters)
                  == REVLibError.kOk);
      encoderFaults = FaultNames.named(absolute);
      pid.enableContinuousInput(0, 2 * Math.PI);
    }

    boolean read(DriveInputs in, SwerveModulePosition[] pos, int i, List<String> faults) {
      in.driveAmps[i] = Sparks.getMotorCurrent(drive).get(Double.NaN);
      in.turnAmps[i] = Sparks.getMotorCurrent(turn).get(Double.NaN);
      in.driveVolts[i] =
          drive.getBusVoltage().get(Double.NaN) * drive.getAppliedOutput().get(Double.NaN);
      in.turnVolts[i] =
          turn.getBusVoltage().get(Double.NaN) * turn.getAppliedOutput().get(Double.NaN);
      var enc = drive.getEncoder();
      var rotations = enc.getPosition();
      var rpm = enc.getVelocity();
      var a = absolute.getAbsolutePosition();
      var fault = absolute.getFaultField();
      in.phoenixFaultWords[i + 1] = fault.getValue();
      encoderFaults.read(faults, "CANcoder " + ids.absolute(), fault.getValue());
      Sparks.faults(drive, ids.drive(), faults);
      Sparks.faults(turn, ids.turn(), faults);
      var stamp = a.getTimestamp();
      if (!encoderFresh(in, i, stamp.isValid(), stamp.getLatency())
          || !a.getStatus().isOK()
          || !Double.isFinite(a.getValueAsDouble())) {
        in.measured[i] = new SwerveModuleVelocity(0, in.measured[i].angle);
        return false;
      }
      valid = true;
      in.absoluteValid |= 1 << i;
      var heading = Rotation2d.fromRotations(a.getValueAsDouble());
      angle = heading.getRadians();
      if (!rotations.isValid() || !Double.isFinite(rotations.get())) {
        in.measured[i] = new SwerveModuleVelocity(0, heading);
        return false;
      }
      // REVLib beta returns native motor rotations and RPM. Apply gearing and sign once.
      double scale = ids.sign() * METRES_PER_REV;
      pos[i] = new SwerveModulePosition(rotations.get() * scale, heading);
      in.measured[i] =
          new SwerveModuleVelocity(
              rpm.isValid() && Double.isFinite(rpm.get()) ? rpm.get() * scale / 60 : 0, heading);
      return Double.isFinite(pos[i].distance)
          && Double.isFinite(angle)
          && Double.isFinite(in.measured[i].velocity);
    }

    void write(SwerveModuleVelocity v, double ff) {
      if (!valid) pid.reset();
      turn.setVoltage(steer(valid, () -> -pid.calculate(angle, v.angle.getRadians())));
      drive.setVoltage(ids.sign() * Math.clamp(12 * v.velocity / 5.2 + ff, -12, 12));
    }
  }

  public void read(DriveInputs in, double now) {
    for (var w : wheels) w.valid = false;
    in.absoluteValid = 0;
    in.fault = outputError;
    outputError = "";
    in.incomplete = retry.remaining();
    // Poll continuously so an unplugged or late bus can recover. CAN counters are cumulative.
    boolean busOk = false;
    try {
      var status = RobotController.getCANStatus(port);
      busOk =
          Double.isFinite(status.percentBusUtilization)
              && status.percentBusUtilization >= 0
              && status.busOffCount == in.busOff;
      in.can = port.name();
      in.busUtilization = status.percentBusUtilization;
      in.busErrors = status.receiveErrorCount + status.transmitErrorCount;
      in.busOff = status.busOffCount;
      in.txFull = status.txFullCount;
    } catch (RuntimeException e) {
      in.fault = port + " " + e;
    }
    var faults = new ArrayList<String>();
    var yaw = gyro.getYaw();
    in.phoenixFaultWords[0] = gyro.getFaultField().getValue();
    gyroFaults.read(faults, "Pigeon " + PIGEON, in.phoenixFaultWords[0]);
    health.read(in);
    int mask = PigeonHealth.fresh(yaw) ? 16 : 0;
    var p = new SwerveModulePosition[4];
    for (int i = 0; i < 4; i++) {
      p[i] = new SwerveModulePosition();
      try {
        if (wheels[i].read(in, p, i, faults)) mask |= 1 << i;
      } catch (RuntimeException e) {
        in.measured[i] = new SwerveModuleVelocity(0, in.measured[i].angle);
        in.fault += " " + IDS[i] + " " + e;
      }
    }
    if (!busOk || (mask == 0 && in.absoluteValid == 0))
      in.incomplete +=
          (in.incomplete.isBlank() ? "" : ", ")
              + "bus "
              + port
              + " (check status and sensor traffic)";
    in.faults = faults.toArray(String[]::new);
    in.samples(
        List.of(
            loopSample(
                now,
                (mask & 16) == 0 ? Rotation2d.ZERO : Rotation2d.fromDegrees(yaw.getValueAsDouble()),
                p,
                mask)));
  }

  public void write(SwerveModuleVelocity[] v, double[] ff, int stopped) {
    for (int i = 0; i < 4; i++)
      try {
        if ((stopped & (1 << i)) != 0) {
          stopWheel(wheels[i]);
          wheels[i].pid.reset();
        } else wheels[i].write(v[i], ff[i]);
      } catch (RuntimeException e) {
        outputError += " " + IDS[i] + " " + e;
      }
  }

  public void stop() {
    for (var w : wheels) stopWheel(w);
  }

  private void stopWheel(Wheel w) {
    try {
      w.drive.stopMotor();
    } catch (RuntimeException e) {
      outputError += " drive " + w.ids.drive() + " " + e;
    }
    try {
      w.turn.stopMotor();
    } catch (RuntimeException e) {
      outputError += " steer " + w.ids.turn() + " " + e;
    }
  }

  public void close() {
    stop();
    retry.close();
    gyro.close();
    for (var w : wheels) {
      w.drive.close();
      w.turn.close();
      w.absolute.close();
    }
  }
}
