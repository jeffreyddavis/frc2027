package frc.robot;

import static org.junit.jupiter.api.Assertions.*;

import org.junit.jupiter.api.*;
import org.wpilib.math.geometry.*;
import org.wpilib.math.kinematics.*;

class AlignTest {
  @BeforeAll
  static void init() {
    assertTrue(org.wpilib.hardware.hal.HAL.initialize());
  }

  @Test
  void continuousSettleAndWrap() throws Exception {
    var c = RobotTest.sim();
    var speed = new ChassisVelocities();
    var io =
        new DriveIO() {
          public void read(DriveInputs in, double now) {
            in.measured = c.kinematics().toWheelVelocities(speed);
          }
        };
    try (var d = new Drive(c, io)) {
      var target = new Pose2d[] {new Pose2d()};
      var a = Align.toPose(d, () -> target[0], c.align());
      d.read(1);
      a.begin();
      assertFalse(a.step());
      for (int i = 0; i < 4; i++) {
        target[0] = new Pose2d(i == 0 ? .04 : 0, 0, Rotation2d.fromDegrees(i == 1 ? 3 : 0));
        speed.vx = i == 2 ? .06 : 0;
        speed.omega = i == 3 ? .1 : 0;
        d.read(1.1 + i * .2);
        assertFalse(a.step());
      }
      speed.omega = 0;
      d.resetHeading(Rotation2d.fromDegrees(179.5));
      target[0] = new Pose2d(0, 0, Rotation2d.fromDegrees(-179.5));
      d.read(1.8);
      assertFalse(a.step());
      d.read(2.04);
      assertFalse(a.step());
      d.read(2.06);
      assertTrue(a.step());
      assertEquals(Align.Outcome.SUCCESS, a.outcome().orElseThrow());
      a.onCancel();
      assertEquals(Align.Outcome.INTERRUPTED, a.outcome().orElseThrow());
    }
  }

  @Test
  void deadlineWinsAndStaleLocalizationBlocks() throws Exception {
    for (boolean cameras : new boolean[] {true, false}) {
      var c = RobotConfig.parse(RobotConfig.SIM + "\nsimVision=" + cameras, null);
      try (var d = new Drive(c, new MigrationTest.Fake())) {
        d.seed.vision(0);
        var a = Align.toPose(d, Pose2d::new, c.align());
        d.read(2);
        a.begin();
        assertFalse(a.step());
        d.read(4);
        assertTrue(a.step());
        assertEquals(
            cameras ? Align.Outcome.NO_LOCALIZATION : Align.Outcome.TIMEOUT,
            a.outcome().orElseThrow());
      }
    }
  }
}
