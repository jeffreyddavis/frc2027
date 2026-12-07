package frc.robot;

import org.littletonrobotics.junction.*;
import org.wpilib.driverstation.*;
import org.wpilib.driverstation.internal.DriverStationBackend;

final class Controls {
  // Only driver bindings use the one-based numbers printed on the stick.
  static int labelToBit(int label) {
    if (label < 1 || label > Long.SIZE)
      throw new IllegalArgumentException("Joystick label " + label);
    return label - 1;
  }

  @AutoLog
  public static class HidInputs {
    public boolean recorded, connected, gamepad, printedLabels;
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

    boolean expectedStick() {
      return !gamepad && type.equals(GenericHID.HIDType.UNKNOWN.name());
    }

    boolean joystick(boolean strict) {
      return connected && (availableAxes & 7) == 7 && !xbox() && (!strict || expectedStick());
    }

    String driverProblem(boolean strict) {
      if (!connected) return "Missing driver joystick on port 0";
      if (xbox()) return "Xbox on port 0. Move Xbox to 1 and joystick to 0";
      if ((availableAxes & 7) != 7) return "Port 0 needs a joystick with axes 0, 1 and 2";
      if (expectedStick()) return "";
      return "Unexpected port 0 type="
          + type
          + ", gamepad="
          + gamepad
          + (strict ? ". Drive blocked by driverStick=strict" : ". Drive allowed");
    }
  }

  static void read(int port, String key, HidInputsAutoLogged in, boolean replay) {
    if (!replay) {
      var hid = DriverStation.getGenericHID(port);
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
