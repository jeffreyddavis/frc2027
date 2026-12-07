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
    assertTrue(DriverControls.problem(in).contains("Xbox"));
    assertFalse(in.joystick());
    for (boolean utility : new boolean[] {false, true})
      for (boolean teleop : new boolean[] {false, true})
        for (boolean opt : new boolean[] {false, true})
          for (boolean fms : new boolean[] {false, true})
            assertEquals(
                !fms && (utility || teleop && opt),
                TestControls.permitted(in, utility, teleop, opt, fms));
    in.connected = false;
    assertFalse(TestControls.permitted(in, true, false, false, false));
    assertTrue(DriverControls.problem(in).contains("Missing"));
    in.connected = true;
    in.type = "UNKNOWN";
    in.availableAxes = 7;
    assertTrue(in.joystick());
    assertFalse(TestControls.problem(in).isBlank());
    assertFalse(RobotTest.sim().testController());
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
    DriverStationSim.setJoystickButtonsAvailable(1, (1L << 10) | 1);
    DriverStationSim.setJoystickAxis(1, 4, .75);
    DriverStationSim.setJoystickButton(1, 0, true);
    DriverStationSim.setJoystickButton(1, 10, true);
    DriverStationSim.notifyNewData();
    var input = new HidInputsAutoLogged();
    Controls.read(1, "TestXbox", input, false);
    var table = new org.littletonrobotics.junction.LogTable(0);
    input.toLog(table);
    var replay = new HidInputsAutoLogged();
    replay.fromLog(table);
    assertTrue(replay.xbox());
    assertTrue(replay.button(Button.A.value));
    assertTrue(replay.button(Button.RIGHT_BUMPER.value));
    assertEquals(.75, replay.axis(Axis.LEFT_TRIGGER.value));
  }

  @Test
  void interruptsDriveAndStopsOnReleaseFmsAndExit() throws Exception {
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
      var pad = new TestControls(d, v, p, s);
      pad.in.connected = true;
      pad.in.type = "XBOX_360";
      pad.in.axes = new double[] {0, -1, 0, 0, 0};
      var drive = d.idle();
      s.schedule(drive);
      pad.update(false, true, false);
      pad.in.axes[4] = 1;
      assertTrue(pad.update(false, true, false));
      s.run();
      d.commit(true, .02);
      assertFalse(s.isScheduledOrRunning(drive));
      assertEquals(c.speed() * .1, wheels.output[0].velocity, 1e-8);
      pad.in.axes[4] = 0;
      pad.update(false, true, false);
      s.run();
      d.commit(true, .02);
      assertNull(wheels.output);
      pad.in.buttons = 1L << Button.B.value;
      pad.update(true, false, false);
      s.run();
      d.commit(true, .02);
      for (var module : wheels.output) {
        assertEquals(0, module.velocity);
        assertEquals(90, module.angle.getDegrees(), 1e-8);
      }
      pad.update(true, false, true);
      s.run();
      d.commit(true, .02);
      assertNull(wheels.output);
      pad.update(true, false, false);
      assertFalse(d.testing); // held through lockout
      pad.in.buttons = 0;
      pad.update(true, false, false);
      pad.in.buttons = 1L << Button.RIGHT_BUMPER.value;
      pad.update(true, false, false);
      s.run();
      assertTrue(v.testCalibration);
      pad.update(false, false, false);
      assertFalse(v.testCalibration);
      assertFalse(d.testing);
      pad.remember(
          "File",
          new AutoSource.Auto("File", new Pose2d(2, 2, Rotation2d.ZERO), d::idle),
          false,
          true);
      pad.remember(TestControls.MODE, null, true, true);
      pad.in.buttons = 0;
      pad.update(true, false, false);
      pad.in.buttons = 1L << Button.LEFT_BUMPER.value;
      pad.update(true, false, false);
      s.run();
      assertEquals(14.54, d.pose().getX(), 1e-8);
      pad.in.buttons = 0;
      pad.update(true, false, false);
      pad.in.buttons = 1L << Button.Y.value;
      pad.update(true, false, false);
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
}
