package frc.robot;

import static org.junit.jupiter.api.Assertions.*;

import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.*;

class ReviewTest {
  @Test
  void onlyIndependentQuestPosesCanSeed() throws Exception {
    var q = new QuestSource(RobotTest.sim(), true);
    var in = new QuestSource.QuestInputs();
    in.connected = in.tracking = true;
    in.times = new double[] {1, 2};
    in.poses = new Pose2d[] {new Pose2d(), new Pose2d()};
    in.absolute = new boolean[] {false, true};
    var times = new java.util.ArrayList<Double>();
    q.emit(
        in,
        true,
        (m, a) -> {
          assertTrue(a);
          times.add(m.time());
        });
    assertEquals(java.util.List.of(2.0), times);
  }

  @Test
  void namedDeviceFaults() {
    assertTrue(FaultNames.ENCODER_SIGNALS.containsKey("BadMagnet"));
    assertFalse(FaultNames.ENCODER_SIGNALS.containsKey("ProcTemp"));
    assertTrue(FaultNames.TALON_SIGNALS.containsKey("RemoteSensorReset"));
    assertTrue(FaultNames.TALON_SIGNALS.containsKey("UsingFusedCANcoderWhileUnlicensed"));
    assertTrue(FaultNames.TALON_SIGNALS.containsKey("FollowerMissingLeader"));
    assertTrue(FaultNames.PIGEON_SIGNALS.containsKey("BootIntoMotion"));
    assertFalse(FaultNames.PIGEON_SIGNALS.containsKey("BadMagnet"));
  }

  @Test
  void staleSteering() {
    assertEquals(
        0,
        DriveIORev.steer(
            false,
            () -> {
              throw new AssertionError();
            }));
    assertEquals(2, DriveIORev.steer(true, () -> 2));
  }

  @Test
  void waitForPush() throws Exception {
    var c = RobotTest.sim();
    var q = new QuestSource(c, true);
    try (var d = new Drive(c, new MigrationTest.Fake())) {
      q.align(d, 1, true, true, p -> {});
      var old = new Pose2d(2, 0, Rotation2d.ZERO);
      assertFalse(q.ready(1.01, old, -1));
      assertFalse(q.ready(1, new Pose2d(), -1));
      assertTrue(q.ready(1.25, old, -1));
      q.align(d, 2, true, true, p -> {});
      assertTrue(q.ready(2.01, new Pose2d(), -1));
      q.in.epoch = 7;
      q.align(d, 3, true, true, p -> {});
      assertFalse(q.ready(3.01, old, 7));
      assertTrue(q.ready(3.02, old, 8));
      assertTrue(q.aligned(d));
      d.resetPose(new Pose2d());
      assertFalse(q.aligned(d));
    }
  }
}
