package frc.robot;

import gg.questnav.questnav.QuestNav;
import java.util.Arrays;
import org.wpilib.math.geometry.*;

final class QuestIOVendored implements QuestIO {
  private QuestNav quest;
  private double retryAt;

  public void read(QuestSource.QuestInputs in, double now, Transform3d mount) {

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
        in.absolute = new boolean[frames.size()];
        in.times = frames.stream().mapToDouble(f -> f.dataTimestamp()).toArray();
        in.poses =
            frames.stream()
                .map(f -> QuestSource.toRobot(f.questPose3d(), mount))
                .toArray(Pose2d[]::new);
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
  }

  public void push(Pose3d pose) {
    quest.setPose(pose);
  }
}
