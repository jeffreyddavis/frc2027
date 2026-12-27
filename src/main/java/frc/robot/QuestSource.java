package frc.robot;

import java.util.*;
import org.littletonrobotics.junction.*;
import org.wpilib.math.geometry.*;

/** Only independently field-referenced frames may establish an origin. */
final class QuestSource {
  @AutoLog
  public static class QuestInputs {
    public boolean connected, tracking;
    public boolean[] absolute = {};
    public int epoch = -1;
    public int[] epochs = {};
    public double[] times = {};
    public Pose2d[] poses = {};
  }

  final QuestInputsAutoLogged in = new QuestInputsAutoLogged();

  @AutoLog
  public static class PushInputs {
    public boolean sent;
  }

  private final PushInputsAutoLogged push = new PushInputsAutoLogged();
  private final VisionConfig config;
  private final double wait;
  private int before = -1;
  private Pose2d origin;
  private boolean acknowledged;
  private final Transform3d mount;
  private final QuestIO io;
  private double lastPush = Double.NEGATIVE_INFINITY;
  private long pushed = -1;

  QuestSource(RobotConfig c, boolean replay) {
    config = c.vision();
    wait = c.questWait();
    mount = c.questMount();
    io = replay || c.id() == RobotConfig.Id.SIM ? new QuestIODisconnected() : QuestIO.open();
  }

  // The headset tracks relative to our last blue-origin reset. Only the mount changes.
  static Pose3d toQuest(Pose2d robot, Transform3d mount) {
    return new Pose3d(robot).transformBy(mount);
  }

  static Pose2d toRobot(Pose3d pose, Transform3d mount) {
    return pose.transformBy(mount.inverse()).toPose2d();
  }

  void read(
      double now,
      boolean disabled,
      java.util.function.BiConsumer<Vision.Measurement, Boolean> sink) {
    io.read(in, now, mount);
    Logger.processInputs("Quest", in);
    Notices.warning(
        "Quest",
        "QuestNav disconnected or tracking lost",
        !in.connected || (!disabled && !in.tracking));
    Logger.recordOutput("Quest/Mode", disabled ? "RECEIVING_FROM_ROBOT" : "SENDING_TO_ROBOT");
    emit(in, disabled, sink);
  }

  boolean connected() {
    return in.connected;
  }

  void emit(
      QuestInputs frames,
      boolean disabled,
      java.util.function.BiConsumer<Vision.Measurement, Boolean> sink) {
    if (!frames.connected || !frames.tracking) return;
    for (int i = 0; i < frames.times.length; i++) {
      boolean absolute = i < frames.absolute.length && frames.absolute[i];
      if (absolute
          || (!disabled
              && ready(
                  frames.times[i],
                  frames.poses[i],
                  i < frames.epochs.length ? frames.epochs[i] : -1)))
        sink.accept(
            new Vision.Measurement(
                frames.times[i], frames.poses[i], config.questLinear(), config.questAngular()),
            absolute);
    }
  }

  boolean afterPush(double t) {
    return t > lastPush;
  }

  boolean aligned(Drive d) {
    return pushed == d.resets && acknowledged;
  }

  boolean ready(double capture, Pose2d pose, int epoch) {
    if (capture <= lastPush || origin == null) return false;
    acknowledged |=
        (before >= 0 && epoch > before)
            || pose.getTranslation().getDistance(origin.getTranslation()) <= .1;
    return acknowledged || capture - lastPush >= wait;
  }

  void align(Drive drive, double now, boolean disabled) {
    align(drive, now, disabled, in.connected, io::push);
  }

  void align(
      Drive drive,
      double now,
      boolean disabled,
      boolean connected,
      java.util.function.Consumer<Pose3d> send) {
    if (!connected) {
      pushed = -1;
      origin = null;
      acknowledged = false;
      return;
    }
    if (drive.resets == pushed && (!disabled || now - lastPush < .25)) return;
    var pose = toQuest(drive.pose(), mount);
    try {
      push.sent = false;
      send.accept(pose);
      push.sent = true;
    } catch (RuntimeException e) {
      System.err.println(e);
    }
    Logger.processInputs("QuestPush", push);
    if (!push.sent) return;
    origin = drive.pose();
    before = in.epoch;
    acknowledged = false;
    Logger.recordOutput("Quest/Push", pose);
    Logger.recordOutput("Quest/AlignedReset", drive.resets);
    lastPush = now;
    pushed = drive.resets;
  }
}
