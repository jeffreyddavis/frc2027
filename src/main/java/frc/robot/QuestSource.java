package frc.robot;

import gg.questnav.questnav.QuestNav;
import java.util.*;
import org.littletonrobotics.junction.*;
import org.wpilib.math.geometry.*;

/** The Quest is relative tracking. It cannot establish an absolute field origin. */
final class QuestSource {
  @AutoLog
  public static class QuestInputs {
    public boolean connected, tracking;
    public int epoch = -1;
    public int[] epochs = {};
    public double[] times = {};
    public Pose2d[] poses = {};
  }

  private final QuestInputsAutoLogged in = new QuestInputsAutoLogged();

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
  private final boolean live;
  private QuestNav quest;
  private double retryAt;
  private double lastPush = Double.NEGATIVE_INFINITY;
  private long pushed = -1;

  QuestSource(RobotConfig c, boolean replay) {
    config = c.vision();
    wait = c.questWait();
    mount = c.questMount();
    live = !replay && c.id() != RobotConfig.Id.SIM;
  }

  static Pose3d toQuest(Pose2d robot, Transform3d mount) {
    return new Pose3d(robot).transformBy(mount);
  }

  static Pose2d toRobot(Pose3d pose, Transform3d mount) {
    return pose.transformBy(mount.inverse()).toPose2d();
  }

  void read(double now, boolean disabled, java.util.function.Consumer<Vision.Measurement> sink) {
    if (live)
      try {
        if (quest == null && now >= retryAt) quest = new QuestNav();
        if (quest != null) {
          quest.commandPeriodic();
          in.connected = quest.isConnected();
          in.tracking = quest.isTracking();
          var frames =
              Arrays.stream(quest.getAllUnreadPoseFrames()).filter(f -> f.isTracking()).toList();
          // FrameDataProto already converts NT server ns to seconds. The robot hosts NT.
          in.epoch = quest.getResetEpoch().orElse(-1);
          in.epochs = frames.stream().mapToInt(f -> f.resetEpoch()).toArray();
          in.times = frames.stream().mapToDouble(f -> f.dataTimestamp()).toArray();
          in.poses =
              frames.stream().map(f -> toRobot(f.questPose3d(), mount)).toArray(Pose2d[]::new);
        }
      } catch (RuntimeException | LinkageError e) {
        retryAt = now + 1;
        quest = null;
        in.connected = false;
        in.tracking = false;
        in.times = new double[0];
        in.poses = new Pose2d[0];
        System.err.println(e);
      }
    Logger.processInputs("Quest", in);
    Notices.warning(
        "Quest",
        "QuestNav disconnected or tracking lost",
        !in.connected || (!disabled && !in.tracking));
    Logger.recordOutput("Quest/Mode", disabled ? "RECEIVING_FROM_ROBOT" : "SENDING_TO_ROBOT");
    if (!disabled && in.connected && in.tracking)
      for (int i = 0; i < in.times.length; i++)
        if (ready(in.times[i], in.poses[i], i < in.epochs.length ? in.epochs[i] : -1))
          sink.accept(
              new Vision.Measurement(
                  in.times[i], in.poses[i], config.questLinear(), config.questAngular()));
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
    align(
        drive,
        now,
        disabled,
        in.connected,
        p -> {
          if (quest != null) quest.setPose(p);
        });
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
