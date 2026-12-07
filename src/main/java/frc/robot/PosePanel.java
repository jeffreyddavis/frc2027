package frc.robot;

import org.littletonrobotics.junction.*;
import org.wpilib.math.geometry.*;
import org.wpilib.networktables.*;
import org.wpilib.util.Alert;

final class PosePanel implements AutoCloseable {
  @AutoLog
  public static class PoseInputs {
    public boolean setStart, apply;
    public double[] manual = {0, 0, 0};
    public String preset = "";
  }

  final PoseInputsAutoLogged in = new PoseInputsAutoLogged();
  private BooleanEntry set, apply;
  private DoubleArrayEntry manual;
  private StringEntry preset;
  private boolean down, held, waiting;
  private double since;

  PosePanel(boolean replay) {
    if (replay) return;
    var table = NetworkTableInstance.getDefault().getTable("Tunables").getSubTable("Pose");
    set = table.getBooleanTopic("SetToAutoStart").getEntry(false);
    apply = table.getBooleanTopic("ApplyManual").getEntry(false);
    manual = table.getDoubleArrayTopic("Manual").getEntry(in.manual);
    preset = table.getStringTopic("Preset").getEntry("");
    set.set(false);
    apply.set(false);
    manual.setDefault(in.manual);
    preset.set("");
  }

  void read() {
    if (set != null) {
      in.setStart = set.get();
      in.apply = apply.get();
      in.manual = manual.get();
      in.preset = preset.get();
      if (in.setStart) set.set(false);
      if (in.apply) apply.set(false);
      if (!in.preset.isEmpty()) preset.set("");
    }
    Logger.processInputs("PoseActions", in);
  }

  private void info(String message) {
    Notices.show("ManualPose", message, true, Alert.Level.LOW);
  }

  void act(
      Drive d,
      boolean disabled,
      boolean teleop,
      boolean button,
      boolean red,
      String name,
      Pose2d start) {
    boolean useStart = in.setStart;
    var heading = red ? Rotation2d.PI : Rotation2d.ZERO;
    if (!disabled) {
      waiting = false;
      Notices.show(
          "HeadingReset", "Heading reset by button 8, waiting for vision", false, Alert.Level.LOW);
      if (teleop && button && !down) d.resetHeading(heading);
      down = button;
      held = true;
      Notices.show("ManualPose", "Manual pose", false, Alert.Level.LOW);
      return;
    }
    if (button && !down) {
      since = d.now;
      held = false;
    }
    if (button && !held && d.now - since >= 2) {
      held = true;
      useStart = true;
    }
    if (!button && down && !held) {
      boolean moved =
          Math.abs(heading.minus(d.heading()).getDegrees()) > d.config.vision().reseedDegrees();
      d.resetHeading(heading);
      if (moved && d.seed.fresh) {
        d.seed.clearFreshVision();
        d.seed.lastFix = Double.NEGATIVE_INFINITY;
        waiting = true;
      }
    }
    if (d.seed.fresh || d.seed.manualFresh) waiting = false;
    Notices.show(
        "HeadingReset", "Heading reset by button 8, waiting for vision", waiting, Alert.Level.LOW);
    down = button;
    Pose2d pose;
    String label;
    if (useStart) {
      pose = start;
      label = name + " start";
    } else if (in.apply) {
      try {
        pose = RobotConfig.pose(in.manual);
      } catch (IllegalArgumentException e) {
        info(e.getMessage());
        return;
      }
      label = "manual coordinates";
    } else if (!in.preset.isEmpty()) {
      pose = d.config.presets().get(in.preset);
      label = in.preset;
    } else return;
    if (pose == null) {
      info("Pose unchanged. No pose for " + label);
      return;
    }
    d.resetPose(pose);
    d.seed.manual();
    info("Pose set to " + label);
  }

  public void close() {
    if (set != null) {
      set.close();
      apply.close();
      manual.close();
      preset.close();
    }
  }
}
