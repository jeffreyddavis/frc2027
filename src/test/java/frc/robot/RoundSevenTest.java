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

  @ParameterizedTest(name = "{0} neutral and drift")
  @ValueSource(strings = {"TEST", "COMPETITION"})
  void neutral(String id) throws Exception {
    var io = new PracticeTest.Wheels();
    try (var d = new Drive(profile(id), io);
        var panel = new PosePanel(true)) {
      var driver = new DriverControls(d, panel);
      var pad = driver.ports[1];
      ControllerTest.pad(pad);
      pad.axes[1] = pad.axes[2] = .07;
      for (int i = 0; i <= 15; i++) {
        d.now = .02 * i;
        driver.update(false, true, false, "Drive", null);
        driver.driveStick();
        d.commit(true, .02);
      }
      assertTrue(driver.ready);
      assertNotNull(io.command);
      assertEquals(0, io.peak(), 1e-9);
      pad.connected = false;
      ControllerTest.stick(driver.in);
      driver.in.axes[0] = .07;
      String message = "Centre the sticks to start driving";
      for (int i = 0; i <= 50; i++) {
        d.now = 1 + i * .02;
        driver.update(false, true, false, "Drive", null);
        assertFalse(driver.ready);
        assertEquals(i == 50, Notices.warnings().contains(message));
      }
      driver.in.axes[0] = 0;
      for (int i = 1; i <= 6; i++) {
        d.now = 2 + i * .02;
        driver.update(false, true, false, "Drive", null);
      }
      assertTrue(driver.ready);
      assertFalse(Notices.warnings().contains(message));
    }
  }

  @ParameterizedTest(name = "{0} Xbox Menu")
  @ValueSource(strings = {"TEST", "COMPETITION"})
  void menuHold(String id) throws Exception {
    try (var d = new Drive(profile(id), new PracticeTest.Wheels());
        var panel = new PosePanel(true)) {
      var driver = new DriverControls(d, panel);
      ControllerTest.stick(driver.in);
      var pad = driver.ports[1];
      ControllerTest.pad(pad);
      var start = new Pose2d(3, 4, Rotation2d.PI);
      long menu = 1L << org.wpilib.driverstation.XboxController.Button.MENU.value;
      for (int i = 0; i <= 240; i++) {
        d.now = i * .02;
        pad.buttons = i < 120 || i >= 130 ? menu : 0;
        driver.update(true, false, false, "File", start);
        if (i < 120) assertFalse(driver.ready);
        assertEquals(i < 230 ? 0 : 1, d.resets);
      }
      assertEquals(start, d.pose());
      assertTrue(d.seed.manualFresh);
      pad.buttons = 0;
      driver.update(true, false, false, "File", start);
      pad.buttons = menu;
      driver.update(true, false, false, "File", start);
      pad.buttons = 0;
      driver.update(true, false, false, "File", start);
      assertEquals(1, d.resets);
    }
  }

  @ParameterizedTest(name = "{0} substitute stick")
  @ValueSource(strings = {"TEST", "COMPETITION"})
  void substitute(String id) throws Exception {
    for (boolean listed : new boolean[] {false, true}) {
      String override = listed ? "\ndriverStickNames=T.16000M,  eXtReMe 3d " : "";
      var config = RobotConfig.parse(RobotTest.profile(id) + override, RobotTest.ID);
      var io = new PracticeTest.Wheels();
      try (var d = new Drive(config, io);
          var panel = new PosePanel(true)) {
        var driver = new DriverControls(d, panel);
        ControllerTest.stick(driver.in);
        driver.in.name = "Logitech Extreme 3D";
        for (int i = 0; i <= 12; i++) {
          d.now = i * .02;
          if (i > 6) driver.in.axes[1] = -1;
          driver.update(false, true, false, "Drive", null);
          driver.driveStick();
          d.commit(true, .02);
        }
        assertEquals(listed, driver.ready);
        assertEquals(listed, io.peak() > 0);
        driver.update(false, false, false, "", null);
      }
    }
    assertThrows(
        IllegalArgumentException.class,
        () ->
            RobotConfig.parse(RobotTest.profile(id) + "\ndriverStickNames=example,", RobotTest.ID));
  }
}
