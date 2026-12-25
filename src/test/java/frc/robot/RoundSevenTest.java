package frc.robot;

import static org.junit.jupiter.api.Assertions.*;

import org.junit.jupiter.api.*;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.ValueSource;
import org.wpilib.math.geometry.*;
import org.wpilib.math.kinematics.*;

class RoundSevenTest {
  @BeforeAll
  static void init() {
    PracticeTest.init();
  }

  static RobotConfig profile(String id) throws Exception {
    return RobotConfig.parse(RobotTest.profile(id), RobotTest.ID);
  }

  @ParameterizedTest(name = "{0} slow loop")
  @ValueSource(strings = {"TEST", "COMPETITION"})
  void slowLoop(String id) throws Exception {
    var c = profile(id);
    for (String fault : new String[] {"healthy", "reset", "uptime", "stale", "jump", "both bad"}) {
      var io = new PracticeTest.Wheels();
      try (var d = new Drive(c, io)) {
        io.yaw = 175;
        for (int i = 0; i <= 5; i++) d.read(i * .02);
        io.yaw = -170.6; // 180 degrees/s over 80 ms across the wrap.
        io.reset = fault.equals("reset");
        io.uptime = fault.equals("uptime");
        if (fault.equals("stale")) io.mask = 15;
        if (fault.equals("jump") || fault.equals("both bad")) io.yaw = 0;
        double wheelDegrees =
            switch (fault) {
              case "healthy" -> 3;
              case "both bad" -> 180;
              default -> 14.4;
            };
        var corners = c.kinematics().getModules();
        for (int i = 0; i < 4; i++)
          io.pos[i] =
              new SwerveModulePosition(
                  corners[i].getNorm() * Math.toRadians(wheelDegrees),
                  corners[i].getAngle().orElseThrow().plus(Rotation2d.fromDegrees(90)));
        d.read(.18);
        double expected = io.reset || io.uptime || fault.equals("both bad") ? 0 : 14.4;
        assertEquals(expected, d.heading().getDegrees(), 1e-7, fault);
        assertEquals(!fault.equals("healthy"), d.continuous.usingWheels(), fault);
        io.reset = io.uptime = false;
        io.mask = 31;
        io.yaw += 3.6;
        d.read(.20);
        assertEquals(
            fault.equals("healthy") ? 18 : expected, d.heading().getDegrees(), 1e-7, fault);
      }
    }
  }

  @Test
  void revEncoderFreshness() {
    var in = new DriveIO.DriveInputs();
    assertTrue(DriveIORev.encoderFresh(in, 2, true, .060));
    assertTrue(DriveIORev.encoderFresh(in, 2, true, .100));
    assertFalse(PigeonHealth.fresh(.060));
    assertFalse(DriveIORev.encoderFresh(in, 2, true, .120));
    assertFalse(DriveIORev.encoderFresh(in, 2, false, .010));
    assertFalse(DriveIORev.encoderFresh(in, 1, true, Double.NaN));
    assertTrue(DriveIORev.encoderFresh(in, 2, true, .01));
    assertArrayEquals(new long[] {0, 1, 2, 0}, in.staleEncoderReads);
  }

  @Test
  void revHeadingUsesPhysicalBound() throws Exception {
    var io = new PracticeTest.Wheels();
    try (var d = new Drive(profile("TEST"), io)) {
      for (int i = 0; i <= 5; i++) d.read(i * .02);
      io.yaw = 20; // Above 18.58 degrees for 4.4196 m/s but below 20.76 for 5 m/s.
      d.read(.12);
      assertEquals(1, d.continuous.rejectedSteps());
      assertEquals(0, d.heading().getDegrees(), 1e-9);
    }
  }
}
