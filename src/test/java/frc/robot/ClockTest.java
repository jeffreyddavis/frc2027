package frc.robot;

import static org.junit.jupiter.api.Assertions.*;

import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.*;

class ClockTest {
  @Test
  void commonSeconds() throws Exception {
    assertTrue(org.wpilib.hardware.hal.HAL.initialize());
    double now = Robot.seconds(12340000000L);
    assertEquals(12.34, now, 1e-10);
    assertEquals(12.31, DriveIOCTRE.sampleTime(now, (.02 + .04) / 2), 1e-10);
    assertEquals(now, DriveIORev.loopSample(now, Rotation2d.ZERO, null, 0).time());
    var in = new DriveIO.DriveInputs();
    new DriveIOSim(RobotTest.sim().kinematics()).read(in, now);
    assertEquals(now, in.times[0]);
    double[] packet = {1, 2, 0, 0, 0, 0, 40, 1, 0, 1, 1, 1, 0, 0, 0, 1, 1, .1};
    assertEquals(12.30, Vision.decode(12340000000L, packet, 12.5, 1).orElseThrow().time(), 1e-10);
  }

  @Test
  void questServerNanos() {
    var proto = new gg.questnav.questnav.protos.wpilib.FrameDataProto();
    var msg = proto.createMessage();
    Pose3d.proto.pack(msg.getMutablePose3D(), new Pose3d());
    msg.setServerTimestamp(12340000000L);
    assertEquals(12.34, proto.unpack(msg).dataTimestamp(), 1e-10);
  }
}
