package frc.robot;

import java.util.*;
import java.util.function.*;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.*;
import org.wpilib.driverstation.XboxController.*;
import org.wpilib.math.geometry.*;
import org.wpilib.math.kinematics.ChassisVelocities;

final class TestControls {
  static final String MODE = "Test controls";

  record Binding(
      String button,
      String name,
      String description,
      Predicate<Controls.HidInputs> held,
      Function<TestControls, Command> action)
      implements Controls.Row {
    public String modes() {
      return "Test controls or opted-in Drive, never FMS";
    }
  }

  static Binding key(
      Button b,
      String label,
      String name,
      String description,
      Function<TestControls, Command> action) {
    return new Binding(label, name, description, in -> in.button(b.value), action);
  }

  static final List<Binding> BINDINGS =
      List.of(
          key(
              Button.A,
              "A",
              "Straight",
              "Hold to point modules to 0 degrees with zero wheel speed.",
              c -> c.point(0)),
          key(
              Button.B,
              "B",
              "Sideways",
              "Hold to point modules to 90 degrees with zero wheel speed.",
              c -> c.point(90)),
          key(
              Button.X,
              "X",
              "Checkout",
              "Hold for a relative half-metre drive.",
              c -> Checkout.follow(c.drive)),
          key(
              Button.Y,
              "Y",
              "Align",
              "Hold for checkout and a 90 degree alignment.",
              c -> Align.demo(c.drive)),
          key(
              Button.LEFT_BUMPER,
              "LB",
              "Set start",
              "Use the last selected file start for the current alliance.",
              TestControls::place),
          key(
              Button.RIGHT_BUMPER,
              "RB",
              "Calibration",
              "Press to toggle calibration on cameras with switching enabled.",
              TestControls::calibration),
          new Binding(
              "Back + Start",
              "Zero heading",
              "Press View and Menu together for blue zero.",
              i -> i.button(Button.VIEW.value) && i.button(Button.MENU.value),
              TestControls::zero),
          new Binding(
              "LT + left stick",
              "Slow drive",
              "Hold the left trigger above halfway. Push forward or left in robot coordinates.",
              i -> i.axis(Axis.LEFT_TRIGGER.value) > .5,
              TestControls::slow));
  final HidInputsAutoLogged in = new HidInputsAutoLogged();
  private final Drive drive;
  private final Vision vision;
  private final PosePanel panel;
  private final Scheduler scheduler;
  private Binding active;
  private Command running;
  private boolean armed;
  private AutoSource.Auto lastAuto;
  private boolean red, known;

  TestControls(Drive d, Vision v, PosePanel p, Scheduler s) {
    drive = d;
    vision = v;
    panel = p;
    scheduler = s;
  }

  void remember(String name, AutoSource.Auto auto, boolean red, boolean known) {
    if (!name.isEmpty() && !name.equals("Drive") && !name.equals(MODE)) lastAuto = auto;
    this.red = red;
    this.known = known;
    Logger.recordOutput("Test/StartName", lastAuto == null ? "" : lastAuto.name());
  }

  static boolean permitted(
      Controls.HidInputs in, boolean utility, boolean teleop, boolean optIn, boolean fms) {
    return in.connected && in.xbox() && !fms && (utility || teleop && optIn);
  }

  static String problem(Controls.HidInputs in) {
    return in.connected && !in.xbox()
        ? "Port 1 needs an Xbox gamepad. Put the joystick on port 0"
        : "";
  }

  private Command point(double degrees) {
    return drive
        .runRepeatedly(() -> drive.pointModules(Rotation2d.fromDegrees(degrees)))
        .named("Point modules");
  }

  Command once(Runnable action) {
    return Command.requiring(drive)
        .executing(
            co -> {
              drive.stop();
              action.run();
              co.park();
            })
        .named("Test action");
  }

  private Command place() {
    return once(
        () ->
            panel.setStart(
                drive,
                lastAuto == null ? "selected auto" : !known ? "unknown alliance" : lastAuto.name(),
                lastAuto == null || !known ? null : lastAuto.start(red)));
  }

  private Command calibration() {
    return once(() -> vision.testCalibration = !vision.testCalibration);
  }

  // Calibration reference: face blue +X at the same tape mark on either alliance.
  private Command zero() {
    return once(() -> drive.resetHeading(Rotation2d.ZERO));
  }

  private Command slow() {
    return drive
        .runRepeatedly(
            () -> {
              double x = -in.axis(Axis.LEFT_Y.value),
                  y = -in.axis(Axis.LEFT_X.value),
                  mag = Math.hypot(x, y);
              double scale =
                  mag < .08
                      ? 0
                      : drive.config.speed() * drive.config.testSpeedFraction() / Math.max(1, mag);
              drive.robotRelative(new ChassisVelocities(x * scale, y * scale, 0));
            })
        .named("Test deadman");
  }

  private void release() {
    if (running != null) {
      scheduler.cancel(running);
      drive.stop();
    }
    active = null;
    running = null;
    drive.testing = false;
  }

  void end() {
    release();
    armed = false;
    vision.testCalibration = false;
  }

  // Return true while owning drive and on the release cycle, so normal driving resumes from zero.
  boolean update(boolean utility, boolean teleop, boolean fms) {
    boolean allowed = permitted(in, utility, teleop, drive.config.testController(), fms);
    String problem = problem(in);
    Notices.warning("TestPort", problem, !problem.isEmpty());
    Notices.show(
        "TestIgnored",
        "Test controller ignored (match/FMS)",
        in.connected && in.xbox() && !allowed,
        org.wpilib.util.Alert.Level.LOW);
    var pressed = BINDINGS.stream().filter(b -> b.held.test(in)).toList();
    boolean had = active != null;
    if (!allowed) {
      end();
      return had;
    }
    if (pressed.isEmpty()) {
      release();
      armed = true;
      return had;
    }
    if (pressed.size() != 1 || had && pressed.getFirst() != active) {
      release();
      armed = false;
      return had;
    }
    if (!had && armed) {
      active = pressed.getFirst();
      armed = false;
      drive.testing = true;
      var child = active.action.apply(this);
      // Own drive for the entire hold, including nested checkout and alignment commands.
      running =
          Command.requiring(drive)
              .executing(
                  co -> {
                    co.await(child);
                    drive.stop();
                    co.park();
                  })
              .whenExited(drive::stop)
              .named(active.name);
      scheduler.schedule(running);
    }
    return active != null;
  }
}
