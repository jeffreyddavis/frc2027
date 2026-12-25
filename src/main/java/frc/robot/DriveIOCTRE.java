// Portions copyright (c) 2021-2026 Littleton Robotics. See AdvantageKit-License.md.
package frc.robot;

import com.ctre.phoenix6.*;
import com.ctre.phoenix6.configs.*;
import com.ctre.phoenix6.controls.*;
import com.ctre.phoenix6.hardware.*;
import com.ctre.phoenix6.signals.*;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import java.util.*;
import java.util.concurrent.ArrayBlockingQueue;
import java.util.function.Supplier;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.*;
import org.wpilib.system.Timer;
import org.wpilib.units.measure.*;

/**
 * The active 2026 AdvantageKit module path. Only the sampler reads fast signals. One bounded queue
 * keeps gyro, wheel positions and latency-corrected time atomic.
 */
final class DriveIOCTRE implements DriveIO {
  // Same HAL epoch as Logger. Phoenix supplies elapsed seconds, independent of device epoch.
  static double sampleTime(double monotonic, double meanLatency) {
    return monotonic - meanLatency;
  }

  private final CANBus bus;
  private final Pigeon2 gyro;
  private final PigeonHealth health;
  private final StatusSignal<Angle> yaw;
  private final Wheel[] wheels = new Wheel[4];
  private final List<BaseStatusSignal> fast = new ArrayList<>(), slow = new ArrayList<>();
  private final Map<String, FaultNames.Phoenix> named = new LinkedHashMap<>();
  private final Map<String, StatusSignal<Integer>> faults = new LinkedHashMap<>();
  private final ArrayBlockingQueue<Sample> queue = new ArrayBlockingQueue<>(64);
  private volatile boolean fd; // Only CANivore supports blocking multi-signal waits here.
  private final Thread sampler;
  private volatile long dropped;
  private volatile String sampleError = "Waiting for odometry";
  private volatile boolean running = true;
  private double latest = Double.NEGATIVE_INFINITY;
  private String writeError = "";

  private final Retry retry = new Retry();

  private void check(String name, Supplier<StatusCode> action) {
    retry.add(name, () -> action.get().isOK());
  }

  private static boolean valid(BaseStatusSignal s) {
    return s.getStatus().isOK()
        && s.getTimestamp().getLatency() < .1
        && Double.isFinite(s.getValueAsDouble());
  }

  DriveIOCTRE(String name) {
    bus =
        name.startsWith(RobotConfig.CANIVORE)
            ? new CANBus(name.substring(RobotConfig.CANIVORE.length()))
            : new CANBus(CANPort.valueOf(name));
    retry.add(
        "bus " + name,
        () -> {
          if (!bus.getStatus().Status.isOK()) return false;
          fd = name.startsWith(RobotConfig.CANIVORE) && bus.isNetworkFD();
          return true;
        });
    gyro = new Pigeon2(TunerConstants.kPigeonId, bus);
    check("Pigeon", () -> gyro.getConfigurator().apply(new Pigeon2Configuration()));
    health = new PigeonHealth(gyro, retry);
    yaw = gyro.getYaw();
    fast.add(yaw);
    faults.put("Pigeon", gyro.getFaultField());
    named.put("Pigeon", FaultNames.named(gyro));
    wheels[0] = new Wheel(TunerConstants.FrontLeft);
    wheels[1] = new Wheel(TunerConstants.FrontRight);
    wheels[2] = new Wheel(TunerConstants.BackLeft);
    wheels[3] = new Wheel(TunerConstants.BackRight);
    slow.addAll(faults.values());
    // Explicit rates keep named diagnostics available after bus optimization.
    var diagnostics = new ArrayList<BaseStatusSignal>();
    named.values().forEach(n -> diagnostics.addAll(n.signals().values()));
    check("named fault rates", () -> BaseStatusSignal.setUpdateFrequencyForAll(5, diagnostics));
    retry.add(
        "odometry rates",
        () ->
            bus.getStatus().Status.isOK()
                && BaseStatusSignal.setUpdateFrequencyForAll(
                        name.startsWith(RobotConfig.CANIVORE) && bus.isNetworkFD() ? 250 : 100,
                        fast)
                    .isOK());
    check("diagnostic rates", () -> BaseStatusSignal.setUpdateFrequencyForAll(50, slow));
    retry.afterConfiguration("optimize Pigeon", () -> gyro.optimizeBusUtilization().isOK());
    for (var w : wheels) {
      retry.afterConfiguration(
          "optimize drive " + w.drive.getDeviceID(), () -> w.drive.optimizeBusUtilization().isOK());
      retry.afterConfiguration(
          "optimize steer " + w.turn.getDeviceID(), () -> w.turn.optimizeBusUtilization().isOK());
    }
    retry.start();
    stop();
    sampler = Thread.ofPlatform().daemon().name("PhoenixOdometry").start(this::sample);
  }

  private final class Wheel {
    final TalonFX drive, turn;
    final CANcoder encoder;
    final StatusSignal<Angle> distance, angle;
    final StatusSignal<AngularVelocity> velocity;
    final StatusSignal<Current> driveCurrent, turnCurrent;
    final StatusSignal<Voltage> driveVoltage, turnVoltage;
    final double circumference;
    final VelocityVoltage speed = new VelocityVoltage(0);
    final PositionVoltage heading = new PositionVoltage(0);

    Wheel(
        SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
            constants) {
      drive = new TalonFX(constants.DriveMotorId, bus);
      turn = new TalonFX(constants.SteerMotorId, bus);
      encoder = new CANcoder(constants.EncoderId, bus);
      circumference = 2 * Math.PI * constants.WheelRadius;
      // Configure drive motor
      var driveConfig = constants.DriveMotorInitialConfigs.clone();
      driveConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
      driveConfig.Slot0 = constants.DriveMotorGains;
      driveConfig.Feedback.SensorToMechanismRatio = constants.DriveMotorGearRatio;
      driveConfig.TorqueCurrent.PeakForwardTorqueCurrent = constants.SlipCurrent;
      driveConfig.TorqueCurrent.PeakReverseTorqueCurrent = -constants.SlipCurrent;
      driveConfig.CurrentLimits.StatorCurrentLimit = constants.SlipCurrent;
      driveConfig.CurrentLimits.StatorCurrentLimitEnable = true;
      driveConfig.MotorOutput.Inverted =
          constants.DriveMotorInverted
              ? InvertedValue.Clockwise_Positive
              : InvertedValue.CounterClockwise_Positive;
      check(
          "drive " + constants.DriveMotorId,
          () -> drive.getConfigurator().apply(driveConfig, 0.25));

      // Configure turn motor
      var turnConfig = constants.SteerMotorInitialConfigs.clone();
      turnConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
      turnConfig.Slot0 = constants.SteerMotorGains;
      turnConfig.Feedback.FeedbackRemoteSensorID = constants.EncoderId;
      turnConfig.Feedback.FeedbackSensorSource =
          switch (constants.FeedbackSource) {
            case RemoteCANcoder -> FeedbackSensorSourceValue.RemoteCANcoder;
            case FusedCANcoder -> FeedbackSensorSourceValue.FusedCANcoder;
            case SyncCANcoder -> FeedbackSensorSourceValue.SyncCANcoder;
            default ->
                throw new IllegalArgumentException(
                    "Unsupported steering feedback " + constants.FeedbackSource);
          };
      turnConfig.Feedback.RotorToSensorRatio = constants.SteerMotorGearRatio;
      turnConfig.MotionMagic.MotionMagicCruiseVelocity = 100.0 / constants.SteerMotorGearRatio;
      turnConfig.MotionMagic.MotionMagicAcceleration =
          turnConfig.MotionMagic.MotionMagicCruiseVelocity / 0.100;
      turnConfig.MotionMagic.MotionMagicExpo_kV = 0.12 * constants.SteerMotorGearRatio;
      turnConfig.MotionMagic.MotionMagicExpo_kA = 0.1;
      turnConfig.ClosedLoopGeneral.ContinuousWrap = true;
      turnConfig.MotorOutput.Inverted =
          constants.SteerMotorInverted
              ? InvertedValue.Clockwise_Positive
              : InvertedValue.CounterClockwise_Positive;
      check(
          "steer " + constants.SteerMotorId, () -> turn.getConfigurator().apply(turnConfig, 0.25));

      // Configure CANCoder
      CANcoderConfiguration cancoderConfig = constants.EncoderInitialConfigs.clone();
      cancoderConfig.MagnetSensor.MagnetOffset = constants.EncoderOffset;
      cancoderConfig.MagnetSensor.SensorDirection =
          constants.EncoderInverted
              ? SensorDirectionValue.Clockwise_Positive
              : SensorDirectionValue.CounterClockwise_Positive;
      check(
          "encoder " + constants.EncoderId, () -> encoder.getConfigurator().apply(cancoderConfig));
      distance = drive.getPosition();
      angle = turn.getPosition();
      velocity = drive.getVelocity();
      fast.add(distance);
      fast.add(angle);
      slow.add(velocity);
      driveCurrent = drive.getStatorCurrent();
      turnCurrent = turn.getStatorCurrent();
      driveVoltage = drive.getMotorVoltage();
      turnVoltage = turn.getMotorVoltage();
      slow.addAll(List.of(driveCurrent, turnCurrent, driveVoltage, turnVoltage));
      slow.add(encoder.getAbsolutePosition());
      faults.put("drive " + constants.DriveMotorId, drive.getFaultField());
      named.put("drive " + constants.DriveMotorId, FaultNames.named(drive));
      faults.put("turn " + constants.SteerMotorId, turn.getFaultField());
      named.put("turn " + constants.SteerMotorId, FaultNames.named(turn));
      faults.put("encoder " + constants.EncoderId, encoder.getFaultField());
      named.put("encoder " + constants.EncoderId, FaultNames.named(encoder));
    }
  }

  private void sample() {
    double previous = Double.NEGATIVE_INFINITY;
    boolean discontinuity = false;
    try {
      while (running) {
        try {
          if (!fd) Thread.sleep(10);
          var status =
              fd
                  ? BaseStatusSignal.waitForAll(0.008, false, fast)
                  : BaseStatusSignal.refreshAll(false, fast);
          if (!status.isOK()) {
            sampleError = status.toString();
            if (fd) BaseStatusSignal.refreshAll(false, fast);
          }
          int mask = !discontinuity && PigeonHealth.fresh(yaw) ? 16 : 0;
          double time =
              sampleTime(
                  Timer.getMonotonicTimestamp(),
                  fast.stream()
                      .filter(PigeonHealth::fresh)
                      .mapToDouble(x -> Math.max(0, x.getTimestamp().getLatency()))
                      .average()
                      .orElse(0));
          if (!Double.isFinite(time) || time <= previous) {
            dropped++;
            discontinuity = true;
            continue;
          }
          previous = time;
          var p = new SwerveModulePosition[4];
          for (int i = 0; i < 4; i++) {
            var w = wheels[i];
            p[i] = new SwerveModulePosition();
            if (PigeonHealth.fresh(w.distance) && PigeonHealth.fresh(w.angle)) {
              mask |= 1 << i;
              p[i] =
                  new SwerveModulePosition(
                      w.distance.getValueAsDouble() * w.circumference,
                      Rotation2d.fromRotations(w.angle.getValueAsDouble()));
            }
          }
          var sample =
              new Sample(
                  time,
                  (mask & 16) != 0
                      ? Rotation2d.fromDegrees(yaw.getValueAsDouble())
                      : Rotation2d.ZERO,
                  p,
                  mask);
          discontinuity = !queue.offer(sample);
          if (discontinuity) dropped++;
          if (status.isOK()) sampleError = "";
          else if (fd) Thread.sleep(1);
        } catch (RuntimeException e) {
          discontinuity = true;
          sampleError = e.toString();
          dropped++;
          Thread.sleep(10);
        }
      }
    } catch (InterruptedException e) {
      Thread.currentThread().interrupt();
    } finally {
      sampleError = "Odometry thread stopped";
    }
  }

  public void read(DriveInputs in, double now) {
    var batch = new ArrayList<Sample>();
    queue.drainTo(batch);
    in.samples(batch);
    health.read(in);
    in.dropped = dropped;
    var status = BaseStatusSignal.refreshAll(slow);
    for (int i = 0; i < 4; i++) {
      var w = wheels[i];
      in.driveAmps[i] = w.driveCurrent.getValueAsDouble();
      in.turnAmps[i] = w.turnCurrent.getValueAsDouble();
      in.driveVolts[i] = w.driveVoltage.getValueAsDouble();
      in.turnVolts[i] = w.turnVoltage.getValueAsDouble();
    }
    var can = bus.getStatus();
    in.can = can.toString();
    in.busUtilization = can.BusUtilization;
    in.busErrors = can.BusErrorCount;
    in.busOff = can.BusOffCount;
    in.txFull = can.TxFullCount;
    in.incomplete = retry.remaining();
    String error = writeError;
    writeError = "";
    if (!batch.isEmpty()) {
      Sample last = batch.getLast();
      latest = last.time();
      for (int i = 0; i < 4; i++)
        if ((last.valid() & (1 << i)) != 0)
          in.measured[i] =
              new SwerveModuleVelocity(
                  valid(wheels[i].velocity)
                      ? wheels[i].velocity.getValueAsDouble() * wheels[i].circumference
                      : 0,
                  last.positions()[i].angle);
        else in.measured[i] = new SwerveModuleVelocity(0, in.measured[i].angle);
    }
    if (now - latest > .1)
      for (int i = 0; i < 4; i++)
        in.measured[i] = new SwerveModuleVelocity(0, in.measured[i].angle);
    if (!status.isOK()) error += " signals " + status;
    if (!can.Status.isOK()) error += " CAN " + can.Status;
    if (now - latest > 0.1 || !sampler.isAlive()) error += " Stale odometry " + sampleError;
    var names = new ArrayList<String>();
    int index = 0;
    for (var entry : faults.entrySet()) {
      String name = entry.getKey();
      int bits = entry.getValue().getValue();
      in.phoenixFaultWords[index++] = bits;
      var device = named.get(name);
      device.read(names, name.equals("Pigeon") ? name + " " + gyro.getDeviceID() : name, bits);
    }
    in.faults = names.toArray(String[]::new);
    in.fault = error;
  }

  public void write(SwerveModuleVelocity[] targets, double[] ff) {
    for (int i = 0; i < 4; i++) {
      Wheel w = wheels[i];
      var v = targets[i];
      try {
        var a =
            w.drive.setControl(
                w.speed.withVelocity(v.velocity / w.circumference).withFeedForward(ff[i]));
        var b = w.turn.setControl(w.heading.withPosition(v.angle.getRotations()));
        if (!a.isOK() || !b.isOK()) {
          writeError += " Module " + i + " " + a + " " + b;
        }
      } catch (RuntimeException e) {
        writeError += " Module " + i + " " + e;
      }
    }
  }

  public void stop() {
    for (var w : wheels) {
      try {
        w.drive.stopMotor();
      } catch (RuntimeException e) {
        writeError += " drive " + w.drive.getDeviceID() + " " + e;
      }
      try {
        w.turn.stopMotor();
      } catch (RuntimeException e) {
        writeError += " steer " + w.turn.getDeviceID() + " " + e;
      }
    }
  }

  public void close() {
    stop();
    retry.close();
    running = false;
    sampler.interrupt();
    try {
      sampler.join();
    } catch (InterruptedException e) {
      Thread.currentThread().interrupt();
      return;
    }
    gyro.close();
    for (var w : wheels) {
      w.drive.close();
      w.turn.close();
      w.encoder.close();
    }
  }
}
