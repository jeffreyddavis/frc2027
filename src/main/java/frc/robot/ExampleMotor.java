package frc.robot;

import com.revrobotics.spark.*;
import org.littletonrobotics.junction.*;
import org.wpilib.command3.*;
import org.wpilib.hardware.bus.CANPort;

/**
 * Unbound portable motor example. Select a real device ID only after checking its stored settings.
 */
final class ExampleMotor implements Mechanism, AutoCloseable {
  @AutoLog
  public static class MotorInputs {
    public boolean connected;
    public String[] faults = {};
    public double volts;
    public double amps;
  }

  interface IO extends AutoCloseable {
    default void read(MotorInputs in) {}

    default void voltage(double volts) {}

    default void stop() {}

    @Override
    default void close() {
      stop();
    }
  }

  static final class Real implements IO {
    private final SparkMax motor;
    private final int id;

    Real(CANPort bus, int id) {
      this.id = id;
      motor = Sparks.spark(bus, id);
      stop();
    }

    public void read(MotorInputs in) {
      var v = motor.getBusVoltage();
      var d = motor.getAppliedOutput();
      var a = Sparks.getMotorCurrent(motor);
      var names = new java.util.ArrayList<String>();
      Sparks.faults(motor, id, names);
      in.faults = names.toArray(String[]::new);
      in.connected =
          names.stream().noneMatch(FaultNames::hardware)
              && v.isValid()
              && d.isValid()
              && a.isValid();
      in.volts = in.connected ? v.get() * d.get() : 0;
      in.amps = in.connected ? a.get() : 0;
    }

    public void voltage(double v) {
      motor.setVoltage(v);
    }

    public void stop() {
      motor.stopMotor();
    }

    public void close() {
      stop();
      motor.close();
    }
  }

  private volatile IO io = new IO() {};
  private final Retry retry = new Retry();
  private final boolean installed;
  private final MotorInputsAutoLogged in = new MotorInputsAutoLogged();
  private final FaultNames faults = new FaultNames();
  private Double request;

  ExampleMotor(RobotConfig c, boolean replay) {
    installed = c.motor() != null && c.id() != RobotConfig.Id.SIM;
    if (installed && !replay) {
      retry.add(
          "Example SPARK " + c.motor(),
          () -> {
            org.wpilib.system.RobotController.getCANStatus(c.mechanismBus());
            io = new Real(c.mechanismBus(), c.motor());
            return true;
          });
      retry.start();
    }
  }

  Command runVolts(double v) {
    return runRepeatedly(() -> request = v).whenExited(this::stop).named("Example motor");
  }

  @Override
  public Command idle() {
    return runRepeatedly(this::stop).named("Motor off");
  }

  void stop() {
    request = null;
    apply(0);
  }

  void read() {
    try {
      io.read(in);
    } catch (RuntimeException e) {
      in.connected = false;
      in.amps = 0;
      in.volts = 0;
    }
    Logger.processInputs("ExampleMotor", in);
    faults.update("ExampleMotor", in.faults, Robot.seconds(Logger.getTimestampNanos()));
    Notices.warning("ExampleMotor", "Example SPARK unavailable", installed && !in.connected);
  }

  void commit(boolean enabled) {
    double v =
        enabled && in.connected && request != null && Double.isFinite(request)
            ? Math.clamp(request, -12, 12)
            : 0;
    request = null;
    apply(v);
    Logger.recordOutput("ExampleMotor/RequestedVolts", v);
  }

  private void apply(double v) {
    try {
      if (v == 0) io.stop();
      else io.voltage(v);
      Notices.warning("MotorWrite", "Example motor output", false);
    } catch (RuntimeException e) {
      Notices.warning("MotorWrite", "Example motor output " + e, true);
    }
  }

  public void close() {
    retry.close();
    io.close();
  }
}
