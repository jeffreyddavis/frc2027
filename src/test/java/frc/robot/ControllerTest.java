package frc.robot;

import static org.junit.jupiter.api.Assertions.*;

import org.junit.jupiter.api.*;
import org.wpilib.command3.*;
import org.wpilib.driverstation.XboxController.*;
import org.wpilib.math.geometry.*;
import org.wpilib.math.kinematics.*;
import org.wpilib.simulation.DriverStationSim;

class ControllerTest {
  @BeforeAll
  static void init() {
    assertTrue(org.wpilib.hardware.hal.HAL.initialize());
  }

  @AfterEach
  void reset() {
    DriverStationSim.resetData();
    DriverStationSim.notifyNewData();
  }

  @Test
  void gatesAndPortWarnings() throws Exception {
    var in = new HidInputsAutoLogged();
    in.connected = true;
    in.type = "XBOX_ONE";
    assertTrue(in.xbox());
    assertTrue(TestControls.permitted(in, true, false));
    assertFalse(TestControls.permitted(in, false, false));
    assertFalse(TestControls.permitted(in, true, true));
    in.connected = false;
    assertFalse(TestControls.permitted(in, true, false));
    in.connected = true;
    in.type = "UNKNOWN";
    assertFalse(in.stick(RobotTest.sim()));
    assertFalse(TestControls.problem(in).isBlank());
    assertEquals(.25, RobotTest.sim().testSpeedFraction());
    assertThrows(
        IllegalArgumentException.class,
        () -> RobotConfig.parse(RobotConfig.SIM + "\ntestSpeedFraction=1.1", null));
  }

  @Test
  void rawPortAndReplay() throws Exception {
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setJoystickGamepadType(1, 3);
    DriverStationSim.setJoystickIsGamepad(1, true);
    DriverStationSim.setJoystickAxesAvailable(1, 31);
    DriverStationSim.setJoystickButtonsAvailable(1, Long.MIN_VALUE | (1L << 10) | 1);
    DriverStationSim.setJoystickAxis(1, 4, .75);
    DriverStationSim.setJoystickButton(1, 0, true);
    DriverStationSim.setJoystickButton(1, 10, true);
    DriverStationSim.setJoystickButton(1, 63, true);
    DriverStationSim.notifyNewData();
    var input = new HidInputsAutoLogged();
    Controls.read(1, "TestXbox", input, false);
    var table = new org.littletonrobotics.junction.LogTable(0);
    input.toLog(table);
    var replay = new HidInputsAutoLogged();
    replay.fromLog(table);
    assertTrue(replay.xbox());
    assertTrue(replay.gamepad);
    assertEquals("XBOX_ONE", replay.type);
    assertEquals(31, replay.availableAxes);
    assertEquals(Long.MIN_VALUE | (1L << 10) | 1, replay.availableButtons);
    assertEquals(replay.availableButtons, replay.buttons);
    assertTrue(replay.button(Controls.labelToBit(64)));
    assertEquals(7, Controls.labelToBit(8));
    assertTrue(replay.button(Button.A.value));
    assertTrue(replay.button(Button.RIGHT_BUMPER.value));
    assertEquals(.75, replay.axis(Axis.LEFT_TRIGGER.value));
  }

  @Test
  void utilityStopsOnReleaseFmsAndExit() throws Exception {
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
    var c =
        RobotConfig.parse(RobotConfig.SIM + "\ntestController=true\ntestSpeedFraction=.1", null);
    class Wheels implements DriveIO {
      SwerveModuleVelocity[] output;

      public void write(SwerveModuleVelocity[] v) {
        output = v;
      }

      public void stop() {
        output = null;
      }
    }
    var wheels = new Wheels();
    var s = Scheduler.createIndependentScheduler();
    try (var d = new Drive(c, wheels);
        var v = new Vision(c, true);
        var p = new PosePanel(true)) {
      var driver = new DriverControls(d, p);
      var pad = new TestControls(d, v, p, s, driver.ports[1]);
      pad.in.availableButtons = 0xffff;
      pad.in.availableAxes = 31;
      pad.in.connected = true;
      pad.in.type = "XBOX_360";
      pad.in.axes = new double[] {0, -1, 0, 0, 0};
      var drive = d.idle();
      s.schedule(drive);
      pad.update(true, false);
      pad.in.axes[4] = 1;
      assertTrue(pad.update(true, false));
      s.run();
      d.commit(true, .02);
      assertFalse(s.isScheduledOrRunning(drive));
      assertEquals(c.speed() * .1, wheels.output[0].velocity, 1e-8);
      pad.in.axes[4] = 0;
      pad.update(true, false);
      s.run();
      d.commit(true, .02);
      assertNull(wheels.output);
      pad.in.buttons = 1L << Button.B.value;
      pad.update(true, false);
      s.run();
      d.commit(true, .02);
      for (var module : wheels.output) {
        assertEquals(0, module.velocity);
        assertEquals(90, module.angle.getDegrees(), 1e-8);
      }
      pad.update(true, true);
      s.run();
      d.commit(true, .02);
      assertNull(wheels.output);
      pad.update(true, false);
      assertFalse(d.testing); // held through lockout
      pad.in.buttons = 0;
      pad.update(true, false);
      pad.in.buttons = 1L << Button.RIGHT_BUMPER.value;
      pad.update(true, false);
      s.run();
      assertTrue(v.testCalibration);
      pad.update(false, false);
      assertFalse(v.testCalibration);
      assertFalse(d.testing);
      pad.remember(
          "File",
          new AutoSource.Auto("File", new Pose2d(2, 2, Rotation2d.ZERO), d::idle),
          false,
          true);
      pad.remember(TestControls.MODE, null, true, true);
      pad.in.buttons = 0;
      pad.update(true, false);
      pad.in.buttons = 1L << Button.LEFT_BUMPER.value;
      pad.update(true, false);
      s.run();
      assertEquals(14.54, d.pose().getX(), 1e-8);
      assertEquals(180, Math.abs(d.heading().getDegrees()), 1e-8);
      pad.in.buttons = 0;
      pad.update(true, false);
      long beforeChord = d.resets;
      var forbiddenStart = new Pose2d(6, 3, Rotation2d.PI);
      for (int i = 0; i <= 130; i++) {
        d.now = i * .02;
        pad.in.buttons = i >= 10 ? (1L << Button.VIEW.value) | (1L << Button.MENU.value) : 0;
        driver.update(i < 120, false, true, TestControls.MODE, forbiddenStart);
        pad.update(i >= 120, false);
        s.run();
        assertFalse(driver.ready);
        assertEquals(beforeChord, d.resets);
      }
      // Releasing and pressing in Utility gives only the existing blue-zero action.
      pad.in.buttons = 0;
      pad.update(true, false);
      for (int i = 0; i < 110; i++) {
        d.now += .02;
        pad.in.buttons = (1L << Button.VIEW.value) | (1L << Button.MENU.value);
        driver.update(false, false, true, TestControls.MODE, forbiddenStart);
        pad.update(true, false);
        s.run();
      }
      assertEquals(beforeChord + 1, d.resets);
      assertEquals(14.54, d.pose().getX(), 1e-8);
      assertEquals(0, d.heading().getDegrees(), 1e-8);
      pad.in.buttons = 0;
      pad.update(true, false);
      pad.in.buttons = 1L << Button.Y.value;
      pad.update(true, false);
      for (int i = 1; i < 25; i++) {
        d.read(i * .02);
        s.run();
        d.commit(true, .02);
      }
      assertNotNull(wheels.output);
      pad.end();
      s.run();
      d.commit(true, .02);
      assertNull(wheels.output);
      assertTrue(s.getRunningCommandsFor(d).isEmpty());
    } finally {
      s.cancelAll();
    }
  }

  static void stick(Controls.HidInputs h) {
    h.connected = true;
    h.name = "Thrustmaster t.16000m";
    h.availableAxes = 15;
    h.axes = new double[] {0, 0, 0, -1};
    h.availableButtons = 0xffff;
  }

  static void pad(Controls.HidInputs h) {
    stick(h);
    h.type = "XBOX_ONE";
    h.name = "pad";
    h.availableAxes = 7;
  }

  static void arm(DriverControls driver, Drive drive, boolean teleop) {
    stick(driver.in);
    for (int i = 0; i <= 6; i++) {
      drive.now += .02;
      driver.update(!teleop, teleop, false, "Drive", null);
    }
    assertTrue(driver.ready);
  }

  @Test
  void xboxIsOnlyADriverEvenWithLegacyOptIn() throws Exception {
    var c = RobotConfig.parse(RobotConfig.SIM + "\ntestController=true", null);
    var io = new MigrationTest.Fake();
    try (var d = new Drive(c, io);
        var panel = new PosePanel(true);
        var v = new Vision(c, true)) {
      var s = Scheduler.createIndependentScheduler();
      var driver = new DriverControls(d, panel);
      var h = driver.ports[1];
      pad(h);
      var tests = new TestControls(d, v, panel, s, h);
      arm(driver, d, true);
      assertFalse(tests.update(false, false));
      h.axes = new double[] {0, -1, 0, 1, 1, 1};
      h.availableAxes = 63;
      d.resetHeading(Rotation2d.PI);
      for (var binding : TestControls.BINDINGS) {
        h.buttons =
            switch (binding.button()) {
              case "A" -> 1;
              case "B" -> 2;
              case "X" -> 4;
              case "Y" -> 8;
              case "LB" -> 1L << Button.LEFT_BUMPER.value;
              case "RB" -> 1L << Button.RIGHT_BUMPER.value;
              case "Back + Start" -> (1L << Button.VIEW.value) | (1L << Button.MENU.value);
              default -> 0;
            };
        h.axes[4] = binding.button().startsWith("LT") ? 1 : 0;
        assertFalse(tests.update(false, false));
        driver.update(false, true, false, "Drive", null);
        driver.driveStick();
        d.commit(true, .02);
        assertFalse(d.testing || v.testCalibration);
        assertTrue(s.getRunningCommandsFor(d).isEmpty());
        assertEquals(0, d.heading().getDegrees(), 1e-8);
        // The first REV input slew step is still inside the Xbox deadband.
        driver.driveStick();
        d.commit(true, .02);
        assertTrue(io.output[0].velocity > 0);
      }
    }
  }

  @Test
  void selectionAndValidity() throws Exception {
    assertThrows(
        IllegalArgumentException.class,
        () -> RobotConfig.parse(RobotConfig.SIM + "\ndriverStick=other", null));
    try (var d = new Drive(RobotTest.sim(), new MigrationTest.Fake());
        var panel = new PosePanel(true)) {
      var driver = new DriverControls(d, panel);
      var h = driver.ports;
      stick(h[0]);
      h[0].name = "other";
      h[0].gamepad = true;
      assertEquals(-1, driver.select().port());
      stick(h[4]);
      stick(h[3]);
      h[3].name = "usb T16000M";
      assertEquals(3, driver.select().port());
      h[3].gamepad = true;
      assertFalse(h[3].stick(RobotConfig.parse(RobotConfig.SIM + "\ndriverStick=strict", null)));
      pad(h[2]);
      pad(h[0]);
      h[0].type = "XBOX_360";
      assertEquals(0, driver.select().port());
      pad(h[1]);
      h[1].axes[3] = Double.NaN;
      assertEquals(1, driver.select().port());
      assertEquals(1, driver.select().scale());
      h[1].availableButtons = 2;
      assertFalse(driver.select().valid());
      h[1].availableButtons = 1;
      h[1].availableAxes = 11;
      assertFalse(driver.select().valid());
      h[1].availableAxes = 7;
      h[1].axes[2] = Double.NaN;
      assertFalse(driver.select().valid());
      h[1].axes = new double[2];
      assertFalse(driver.select().valid());
    }
  }
}
