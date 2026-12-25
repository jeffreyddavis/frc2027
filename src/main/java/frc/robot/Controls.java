package frc.robot;

import org.littletonrobotics.junction.*;
import org.wpilib.driverstation.*;
import org.wpilib.driverstation.internal.DriverStationBackend;

final class Controls {
  // Only driver bindings use the one-based numbers printed on the stick.
  static final int PORTS = DriverStationBackend.JOYSTICK_PORTS;

  static int labelToBit(int label) {
    if (label < 1 || label > Long.SIZE)
      throw new IllegalArgumentException("Joystick label " + label);
    return label - 1;
  }

  @AutoLog
  public static class HidInputs {
    public boolean multiPort, recorded, connected, gamepad, printedLabels;
    public String type = "UNKNOWN", name = "";
    public long buttons, availableButtons;
    public int availableAxes;
    public double[] axes = {};

    boolean button(int i) {
      return (buttons & (1L << i)) != 0;
    }

    double axis(int i) {
      return i < axes.length && Double.isFinite(axes[i]) ? axes[i] : 0;
    }

    boolean xbox() {
      return type.equals(GenericHID.HIDType.XBOX_360.name())
          || type.equals(GenericHID.HIDType.XBOX_ONE.name());
    }

    boolean stick(RobotConfig config) {
      String model = name.toUpperCase(java.util.Locale.ROOT);
      return !xbox()
          && config.driverStickNames().stream().anyMatch(model::contains)
          && (!config.strictStick() || !gamepad && type.equals("UNKNOWN"));
    }

    boolean hasAxis(int i) {
      return (availableAxes & (1 << i)) != 0 && i < axes.length && Double.isFinite(axes[i]);
    }
  }

  static void read(int port, String key, HidInputsAutoLogged in, boolean replay) {
    if (!replay) {
      var hid = DriverStation.getGenericHID(port);
      in.multiPort = true;
      in.recorded = true;
      in.printedLabels = port == 0;
      in.connected = hid.isConnected();
      in.name = in.connected ? hid.getName() : "";
      in.type = in.connected ? hid.getGamepadType().name() : "UNKNOWN";
      // Alpha-8 exposes the generic gamepad flag and complete 64-bit mask on the backend.
      in.gamepad = in.connected && DriverStationBackend.getJoystickIsGamepad(port);
      in.availableButtons = in.connected ? hid.getButtonsAvailable() : 0;
      in.buttons =
          in.availableButtons == 0
              ? 0
              : DriverStationBackend.getStickButtons(port) & in.availableButtons;
      in.availableAxes = in.connected ? hid.getAxesAvailable() : 0;
      in.axes = new double[32 - Integer.numberOfLeadingZeros(in.availableAxes)];
      for (int i = 0; i < in.axes.length; i++)
        if ((in.availableAxes & (1 << i)) != 0) in.axes[i] = hid.getRawAxis(i);
    }
    Logger.processInputs(key, in);
    // Round five recorded raw index 8 as its only driver binding. Reproduce that
    // historical action without changing the logged mask or any Xbox index.
    if (replay && port == 0 && in.recorded && !in.printedLabels)
      in.buttons = in.button(8) ? 1L << labelToBit(8) : 0;
  }

  interface Row {
    String button();

    String name();

    String description();

    String modes();

    default String markdown() {
      return "| " + button() + " | " + name() + " | " + description() + " | " + modes() + " |";
    }
  }
}
