package frc.robot;

import static org.junit.jupiter.api.Assertions.*;

import org.junit.jupiter.api.*;
import org.wpilib.math.geometry.*;

class QuestClientTest {
  @BeforeAll
  static void init() {
    assertTrue(org.wpilib.hardware.hal.HAL.initialize());
  }

  @Test
  void questServerNanos() {
    var proto = new gg.questnav.questnav.protos.wpilib.FrameDataProto();
    var msg = proto.createMessage();
    Pose3d.proto.pack(msg.getMutablePose3D(), new Pose3d());
    msg.setServerTimestamp(12340000000L);
    assertEquals(12.34, proto.unpack(msg).dataTimestamp(), 1e-10);
  }

  @Test
  void questClientLoadsAndPublishesOnDesktop() {
    var client = new gg.questnav.questnav.QuestNav();
    client.setPose(new Pose3d());
    client.commandPeriodic();
    assertNotNull(client.getAllUnreadPoseFrames());
  }
}
