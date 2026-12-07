package frc.robot;

import java.util.*;
import java.util.function.BiConsumer;
import org.wpilib.math.geometry.*;
import org.wpilib.util.Alert;

final class DriverControls {
  record Button(boolean down, boolean pressed, boolean released) {}

  record Binding(
      int label,
      String name,
      String description,
      String modes,
      BiConsumer<DriverControls, Button> action)
      implements Controls.Row {
    public String button() {
      return Integer.toString(label);
    }
  }

  static final List<Binding> BINDINGS =
      List.of(
          new Binding(
              8,
              "Heading or start",
              "Tap for alliance heading. Hold two seconds while disabled to set the selected"
                  + " start.",
              "Disabled or teleop",
              DriverControls::heading));
  final HidInputsAutoLogged in = new HidInputsAutoLogged();
  private final Drive drive;
  private final PosePanel panel;
  private long previous;
  private boolean disabled, teleop, red, held, waiting;
  private double since;
  private String name;
  private Pose2d start;

  DriverControls(Drive drive, PosePanel panel) {
    this.drive = drive;
    this.panel = panel;
  }

  // Apply the same policy to motion, button edges and the legacy log channels.
  private boolean usable() {
    return in.joystick(drive.config.strictStick());
  }

  void read(boolean replay, DriverInputsAutoLogged legacy) {
    Controls.read(0, "Joystick", in, replay);
    if (!replay) {
      legacy.connected = usable();
      legacy.reset = legacy.connected && in.button(Controls.labelToBit(8));
      legacy.forward = legacy.connected ? -in.axis(1) : 0;
      legacy.left = legacy.connected ? -in.axis(0) : 0;
      legacy.twist = legacy.connected ? -in.axis(2) : 0;
    }
    org.littletonrobotics.junction.Logger.processInputs("Driver", legacy);
    // Round-four recordings only carried the three mapped axes and button 8.
    if (!in.recorded) {
      in.connected = legacy.connected;
      in.availableAxes = legacy.connected ? 7 : 0;
      in.axes = new double[] {-legacy.left, -legacy.forward, -legacy.twist};
      in.buttons = legacy.reset ? 1L << Controls.labelToBit(8) : 0;
    }
    String issue = in.driverProblem(drive.config.strictStick());
    Notices.warning("Joystick", issue, !issue.isEmpty());
  }

  void driveStick() {
    if (!usable() || !teleop) {
      drive.stop();
      return;
    }
    drive.fieldRelative(Drive.shape(drive.config, -in.axis(1), -in.axis(0), -in.axis(2), red));
  }

  void update(boolean disabled, boolean teleop, boolean red, String name, Pose2d start) {
    this.disabled = disabled;
    this.teleop = teleop;
    this.red = red;
    this.name = name;
    this.start = start;
    boolean connected = usable();
    long current = connected ? in.buttons : 0;
    if (!connected) {
      previous = 0;
      held = true;
    } // unplugging must never synthesize a tap
    for (var b : BINDINGS) {
      long mask = 1L << Controls.labelToBit(b.label);
      boolean down = (current & mask) != 0, was = (previous & mask) != 0;
      b.action.accept(this, new Button(down, down && !was, !down && was));
    }
    previous = current;
    panel.actions(drive, disabled, name, start);
  }

  // Disabled taps act on release. Enabling during the gesture consumes that release.
  private void heading(Button button) {
    var angle = red ? Rotation2d.PI : Rotation2d.ZERO;
    if (!disabled) {
      waiting = false;
      held = true;
      if (teleop && button.pressed) drive.resetHeading(angle);
    } else {
      if (button.pressed) {
        since = drive.now;
        held = false;
      }
      if ((button.down || button.released) && !held && drive.now - since >= 2) {
        held = true;
        panel.setStart(drive, name, start);
      }
      if (button.released && !held) {
        boolean moved =
            Math.abs(angle.minus(drive.heading()).getDegrees())
                > drive.config.vision().reseedDegrees();
        drive.resetHeading(angle);
        if (moved && (drive.seed.fresh || drive.seed.manualFresh)) {
          drive.seed.manualFresh = false;
          drive.seed.clearFreshVision();
          drive.seed.lastFix = Double.NEGATIVE_INFINITY;
          waiting = true;
        }
      }
    }
    if (drive.seed.fresh || drive.seed.manualFresh) waiting = false;
    Notices.show(
        "HeadingReset", "Heading reset by button 8, waiting for vision", waiting, Alert.Level.LOW);
  }
}
