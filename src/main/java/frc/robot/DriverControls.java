package frc.robot;

import java.util.*;
import org.littletonrobotics.junction.Logger;
import org.wpilib.driverstation.XboxController.Axis;
import org.wpilib.math.geometry.*;
import org.wpilib.util.Alert;

/** Select once from logged port data. No scheduler command polls hardware. */
final class DriverControls {
  record Binding(
      String button,
      String name,
      String description,
      String modes,
      java.util.function.Predicate<Input> down,
      java.util.function.BiConsumer<DriverControls, Button> action)
      implements Controls.Row {
    void apply(DriverControls controls, Input current, Input previous) {
      boolean now = down.test(current), was = down.test(previous);
      action.accept(controls, new Button(now, now && !was, !now && was));
    }
  }

  static Binding stick(
      int label,
      String name,
      String description,
      String modes,
      java.util.function.BiConsumer<DriverControls, Button> action) {
    return new Binding(
        "Stick " + label, name, description, modes, input -> input.stick(label), action);
  }

  private static Binding practice(int label, String action) {
    return stick(
        label,
        action,
        "Request logged only. Hardware off.",
        "COMPETITION Drive",
        (c, b) ->
            Logger.recordOutput(
                "Driver/" + action, c.teleop && c.drive.config.competition() && b.down));
  }

  private static final int TEST_RESET = 2, START = 8;
  static final List<Binding> BINDINGS =
      List.of(
          new Binding(
              "Xbox A",
              "Heading",
              "Face the alliance direction and press to align.",
              "Disabled or Drive",
              input -> input.xbox && input.reset,
              (c, b) -> {
                if (b.pressed) c.reset();
              }),
          stick(
              TEST_RESET,
              "Heading",
              "TEST and SIM only. Align to the alliance direction.",
              "Disabled or Drive",
              (c, b) -> {
                if (b.pressed && !c.useEight()) c.reset();
              }),
          new Binding(
              "Xbox Menu (Start) or Stick " + START,
              "Set start",
              "Hold for two seconds while disabled to set the selected auto start. A short stick 8"
                  + " tap aligns heading on COMPETITION.",
              "Disabled for start, disabled or Drive for stick heading",
              Input::startDown,
              DriverControls::heading),
          practice(1, "Feed"),
          practice(2, "Deploy"),
          practice(4, "Retract"),
          practice(14, "Agitate"));

  private boolean useEight() {
    return drive.config.competition() || legacyReplay;
  }

  final HidInputsAutoLogged[] ports = new HidInputsAutoLogged[Controls.PORTS];
  final HidInputsAutoLogged in = new HidInputsAutoLogged();
  private final Drive drive;
  private final PosePanel panel;
  private boolean disabled, teleop, red, held, waiting;
  private double unarmedSince = Double.NaN;
  private double since, neutralSince = Double.NaN, lastPoll = Double.NaN;
  private String name;
  private Pose2d start;

  record Input(
      int port,
      String type,
      String name,
      boolean xbox,
      boolean valid,
      double forward,
      double left,
      double turn,
      double scale,
      boolean reset,
      boolean startDown,
      long stickButtons) {
    boolean stick(int label) {
      return (stickButtons & (1L << Controls.labelToBit(label))) != 0;
    }
  }

  private static final Input NONE =
      new Input(-1, "", "", false, false, 0, 0, 0, 0, false, false, 0);
  Input selected = NONE;
  boolean ready;

  DriverControls(Drive drive, PosePanel panel) {
    this.drive = drive;
    this.panel = panel;
    ports[0] = in;
    for (int i = 1; i < ports.length; i++) ports[i] = new HidInputsAutoLogged();
  }

  void read(boolean replay, DriverInputsAutoLogged legacy) {
    for (int i = 0; i < ports.length; i++)
      Controls.read(i, i == 0 ? "Joystick" : i == 1 ? "Xbox" : "Hid" + i, ports[i], replay);
    if (!replay) {
      snapshot = select();
      legacy.connected = snapshot.valid;
      legacy.reset = snapshot.valid && snapshot.reset;
      legacy.forward = snapshot.valid ? snapshot.forward : 0;
      legacy.left = snapshot.valid ? snapshot.left : 0;
      legacy.twist = snapshot.valid ? snapshot.turn : 0;
    }
    Logger.processInputs("Driver", legacy);
    if (replay && !in.multiPort) {
      // Logs before multi-port driving stored just one driver and no throttle.
      legacyReplay = true;
      if (!in.recorded) {
        in.connected = legacy.connected;
        in.axes = new double[] {-legacy.left, -legacy.forward, -legacy.twist};
        in.availableAxes = 7;
        in.buttons = legacy.reset ? 128 : 0;
      }
      if (!in.xbox() && (in.availableAxes & 7) == 7) {
        in.name = "T16000M (legacy)";
        in.axes = Arrays.copyOf(in.axes, 4);
        in.axes[3] = -1;
        in.availableAxes |= 8;
        in.availableButtons |= 128;
      }
    }
  }

  static double slider(double raw) {
    return Double.isFinite(raw) ? Math.clamp(.5 - raw / 1.96, 0, 1) : 0;
  }

  Input select() {
    int stick = -1, xbox = -1;
    for (int i = 0; i < ports.length; i++) {
      var h = ports[i];
      if (!h.connected) continue;
      if (h.xbox()) {
        if (i == 1 && legacyReplay) continue;
        if (xbox < 0 || i == 1) xbox = i;
      } else if (stick < 0 && h.stick(drive.config.strictStick())) stick = i;
    }
    int port = xbox >= 0 ? xbox : stick;
    if (port < 0) return NONE;
    var h = ports[port];
    boolean pad = h.xbox();
    int turn = pad ? Axis.RIGHT_X.value : 2;
    int reset =
        pad
            ? org.wpilib.driverstation.XboxController.Button.A.value
            : Controls.labelToBit(useEight() ? START : TEST_RESET);
    boolean valid =
        h.hasAxis(0)
            && h.hasAxis(1)
            && h.hasAxis(turn)
            && (pad || h.hasAxis(3))
            && (h.availableButtons & (1L << reset)) != 0;
    return new Input(
        port,
        h.type,
        h.name,
        pad,
        valid,
        -h.axis(1),
        -h.axis(0),
        -h.axis(turn),
        !valid ? 0 : pad ? 1 : slider(h.axis(3)),
        h.button(reset),
        (h.buttons
                & h.availableButtons
                & (1L
                    << (pad
                        ? org.wpilib.driverstation.XboxController.Button.MENU.value
                        : Controls.labelToBit(START))))
            != 0,
        pad ? 0 : h.buttons & h.availableButtons);
  }

  private boolean legacyReplay;
  private Input snapshot;

  void driveStick() {
    if (!ready || !teleop || selected.scale <= 0) {
      drive.stop();
      return;
    }
    drive.manual(
        selected.forward, selected.left, selected.turn, red, selected.scale, selected.xbox);
  }

  void update(boolean disabled, boolean teleop, boolean red, String name, Pose2d start) {
    Input next = snapshot == null ? select() : snapshot;
    snapshot = null;
    Input previous = ready ? selected : NONE;
    boolean allowed = teleop || disabled && !TestControls.MODE.equals(name);
    double now = drive.now;
    if (!allowed
        || !next.valid
        || this.teleop != teleop
        || next.port != selected.port
        || !next.type.equals(selected.type)
        || !next.name.equals(selected.name)
        || !Double.isFinite(now)
        || now < lastPoll) {
      unarmedSince = Double.NaN;
      ready = false;
      neutralSince = Double.NaN;
      previous = NONE;
      held = true;
    }
    if (!ready && now - lastPoll > .1) neutralSince = Double.NaN;
    lastPoll = now;
    selected = next;
    this.disabled = disabled;
    this.teleop = teleop;
    this.red = red;
    this.name = name;
    this.start = start;
    if (!ready && allowed && next.valid && Double.isFinite(now)) {
      double threshold = next.xbox ? Drive.xboxDeadband(drive.config) : .06;
      if (next.reset
          || next.startDown
          || Math.hypot(next.forward, next.left) > threshold
          || Math.abs(next.turn) > threshold) neutralSince = Double.NaN;
      else if (Double.isNaN(neutralSince)) neutralSince = now;
      else ready = now - neutralSince >= .100 - 1e-9;
    }
    if (!teleop || !next.valid || ready) unarmedSince = Double.NaN;
    else if (Double.isNaN(unarmedSince)) unarmedSince = now;
    Notices.warning("DriverNeutral", "Centre the sticks to start driving", now - unarmedSince >= 1);
    // Clear outputs on loss without synthesizing releases or taps.
    for (var binding : BINDINGS) binding.apply(this, ready ? next : NONE, previous);
    Logger.recordOutput(
        "Driver/Selected",
        next.port < 0 ? "None" : (next.xbox ? "Xbox" : "T.16000M") + " USB " + next.port);
    Logger.recordOutput("Driver/SpeedLimitPercent", 100 * next.scale);
    Logger.recordOutput("Driver/CenteredAndReady", ready);
    Logger.recordOutput("Driver/Valid", next.valid);
    Notices.warning(
        "Joystick",
        next.port < 0
            ? "Connect an Xbox or T.16000M"
            : "Invalid driver axes or reset on USB " + next.port,
        allowed && !next.valid);
    panel.actions(drive, disabled, name, start);
  }

  record Button(boolean down, boolean pressed, boolean released) {}

  private void reset() {
    var angle = red ? Rotation2d.PI : Rotation2d.ZERO;
    boolean moved =
        Math.abs(angle.minus(drive.heading()).getDegrees()) > drive.config.vision().reseedDegrees();
    drive.resetHeading(angle);
    if (disabled && moved && (drive.seed.fresh || drive.seed.manualFresh)) {
      drive.seed.manualFresh = false;
      drive.seed.clearFreshVision();
      drive.seed.lastFix = Double.NEGATIVE_INFINITY;
      waiting = true;
    }
  }

  // Disabled taps act on release. Enabling during the gesture consumes that release.
  private void heading(Button button) {
    boolean tapEight = !selected.xbox && useEight();
    if (!disabled) {
      waiting = false;
      held = true;
      if (tapEight && teleop && button.pressed) reset();
    } else {
      if (button.pressed) {
        since = drive.now;
        held = false;
      }
      if ((button.down || button.released) && !held && drive.now - since >= 2) {
        held = true;
        panel.setStart(drive, name, start);
      }
      if (tapEight && button.released && !held) reset();
    }
    if (drive.seed.fresh || drive.seed.manualFresh) waiting = false;
    Notices.show(
        "HeadingReset", "Driver heading reset, waiting for vision", waiting, Alert.Level.LOW);
  }
}
