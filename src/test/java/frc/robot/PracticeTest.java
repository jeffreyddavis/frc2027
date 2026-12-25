package frc.robot;

import static org.junit.jupiter.api.Assertions.*;

import java.io.*;
import java.nio.charset.StandardCharsets;
import java.util.*;
import org.junit.jupiter.api.*;
import org.wpilib.math.geometry.*;
import org.wpilib.math.kinematics.*;

/** Actual controller and drive code with synthetic devices, no CAN constructors. */
class PracticeTest {
  @BeforeAll
  static void init() {
    assertTrue(org.wpilib.hardware.hal.HAL.initialize());
  }

  static List<RobotConfig> profiles() throws Exception {
    return List.of(
        RobotConfig.parse(RobotTest.profile("TEST"), RobotTest.ID),
        RobotConfig.parse(RobotTest.profile("COMPETITION"), RobotTest.ID));
  }

  static final class Wheels implements DriveIO {
    final SwerveModulePosition[] pos = new SwerveModulePosition[4];
    int mask = 31;
    double yaw;
    boolean reset, uptime, missing;
    SwerveModuleVelocity[] command;

    Wheels() {
      Arrays.fill(pos, new SwerveModulePosition());
    }

    public void read(DriveInputs in, double now) {
      in.absoluteValid = 15;
      in.samples(List.of(new Sample(now, Rotation2d.fromDegrees(yaw), pos, mask)));
      if (missing) in.yaw = new Rotation2d[0];
      in.phoenixReset = reset;
      in.uptimeDropped = uptime;
    }

    public void write(SwerveModuleVelocity[] command) {
      this.command = command;
    }

    public void stop() {
      command = null;
    }

    double peak() {
      return command == null
          ? 0
          : Arrays.stream(command).mapToDouble(w -> Math.abs(w.velocity)).max().orElseThrow();
    }
  }

  @Test
  void sliderAndCombinedCaps() throws Exception {
    assertEquals(0, DriverControls.slider(Double.NaN));
    for (var c : profiles()) {
      var io = new Wheels();
      try (var d = new Drive(c, io)) {
        d.read(0);
        for (double[] axes : new double[][] {{1, 0, 0}, {1, 1, 0}, {1, 1, 1}, {0, 0, 1}}) {
          d.stop();
          int mark = 4;
          for (double raw : new double[] {-1, -.49, 0, .49, 1}) {
            double f = DriverControls.slider(raw);
            assertEquals(mark-- * .25, f, 1e-10);
            double cap = (c.competition() ? 5.76 : 5) * f;
            for (int cycle = 0; cycle < 70; cycle++) {
              d.manual(axes[0], axes[1], axes[2], false, f);
              d.commit(true, .02);
              assertTrue(io.peak() <= cap + 1e-8);
            }
            if (axes[1] == 0 && axes[2] == 0) assertEquals(cap, io.peak(), 1e-8);
            else if (f > 0) assertTrue(io.peak() > .05);
          }
          assertNull(io.command);
        }
        d.path(new ChassisVelocities(2, 0, 0), new double[4]);
        d.commit(true, .02);
        assertEquals(2, io.peak(), 1e-8);
        d.manual(1, 0, 0, false, 1);
        d.commit(true, .02);
        assertEquals(c.competition() ? 5.76 : Drive.shape(c, .06, 0, 0, false).vx, io.peak(), 1e-8);
        d.manual(1, 0, 0, false, Double.NaN);
        d.commit(true, .02);
        assertNull(io.command);
      }
    }
  }

  @Test
  void profilesAndVoltage() throws Exception {
    var rev = profiles().getFirst();
    var comp = profiles().getLast();
    assertEquals(Math.PI, rev.turn());
    assertEquals(
        4 * Math.PI,
        RobotConfig.parse(RobotTest.profile("TEST") + "\nfastTurn=true", RobotTest.ID).turn());
    assertEquals(0, Drive.shape(rev, .015, .015, .02, false).vx);
    assertEquals(5 * (.35 * .5 + .65 * .125), Drive.shape(rev, .5125, 0, 0, false).vx, 1e-8);
    assertEquals(Math.PI * (.35 * .5 + .65 * .125), Drive.shape(rev, 0, 0, .51, true).omega, 1e-8);
    var ramp =
        Drive.limit(rev, new ChassisVelocities(1, 0, 0), new ChassisVelocities(-2, 1, 2), .02);
    assertEquals(.7, ramp.vx, 1e-9);
    assertEquals(.14, ramp.vy, 1e-9);
    assertEquals(.24, ramp.omega, 1e-9);
    assertEquals(comp.turn() * 4 / 9, Drive.shape(comp, 0, 0, 1, false).omega, 1e-9);
    assertEquals(-comp.speed(), Drive.shape(comp, 1, 0, 0, true).vx, 1e-9);
    for (var module :
        List.of(
            TunerConstants.FrontLeft,
            TunerConstants.FrontRight,
            TunerConstants.BackLeft,
            TunerConstants.BackRight)) {
      var gains = module.DriveMotorGains;
      assertEquals(.06, gains.kP);
      assertEquals(0, gains.kI);
      assertEquals(0, gains.kD);
      assertEquals(.26267, gains.kS);
      assertEquals(.65899, gains.kV);
      assertEquals(.0508, module.WheelRadius, 1e-9);
      assertEquals(5.357142857142857, module.DriveMotorGearRatio, 1e-9);
      double rps = comp.speed() / (2 * Math.PI * module.WheelRadius);
      assertEquals(18.05, rps, .01);
      assertEquals(12.15, gains.kS + rps * gains.kV, .01);
    }
    var forbidden =
        RobotTest.profile("COMPETITION")
            .replace("motor=OFF", "motor=50")
            .replace("mechanismBus=NONE", "mechanismBus=CAN_S2");
    assertThrows(IllegalArgumentException.class, () -> RobotConfig.parse(forbidden, RobotTest.ID));
  }

  @Test
  void driverTransferAndAutonomous() throws Exception {
    for (var c : profiles()) {
      var io = new Wheels();
      try (var d = new Drive(c, io);
          var p = new PosePanel(true)) {
        var driver = new DriverControls(d, p);
        var stick = driver.in;
        var pad = driver.ports[1];
        Runnable cycle =
            () -> {
              d.now += .02;
              driver.update(false, true, false, "Drive", null);
              driver.driveStick();
              d.commit(true, .02);
            };
        cycle.run();
        assertNull(io.command);
        ControllerTest.arm(driver, d, false);
        stick.axes[3] = 1;
        ControllerTest.pad(pad);
        pad.axes[1] = -1;
        for (int i = 0; i < 10; i++) cycle.run();
        assertFalse(driver.ready);
        pad.axes[1] = 0;
        for (int i = 0; i < 5; i++) cycle.run();
        assertFalse(driver.ready);
        cycle.run();
        assertTrue(driver.ready);
        pad.axes[1] = -1;
        for (int i = 0; i < 60; i++) cycle.run();
        assertEquals(c.speed(), io.peak(), 1e-8);
        stick.axes[1] = -1;
        stick.axes[3] = -1;
        pad.connected = false;
        cycle.run();
        assertNull(io.command);
        stick.axes[1] = 0;
        stick.buttons = c.competition() ? 128 : 2;
        for (int i = 0; i < 12; i++) cycle.run();
        assertEquals(0, d.resets);
        assertFalse(driver.ready);
        stick.buttons = 0;
        for (int i = 0; i < 6; i++) cycle.run();
        assertTrue(driver.ready);
        stick.axes[1] = -1;
        cycle.run();
        assertEquals(c.competition() ? 5.76 : Drive.shape(c, .06, 0, 0, false).vx, io.peak(), 1e-8);
        stick.axes[3] = Double.NaN;
        cycle.run();
        assertNull(io.command);
        stick.axes[3] = -1;
        cycle.run();
        assertFalse(driver.ready);
        stick.axes[1] = 0;
        for (int i = 0; i < 6; i++) cycle.run();
        stick.buttons = c.competition() ? 128 : 2;
        driver.update(false, true, true, "Drive", null);
        assertEquals(180, d.heading().getDegrees(), 1e-8);
        stick.buttons = 0;
        cycle.run();
        stick.axes[3] = 1;
        stick.buttons = c.competition() ? 128 : 2;
        driver.update(false, false, false, "auto", null);
        driver.driveStick();
        d.commit(true, .02);
        assertNull(io.command);
        assertEquals(1, d.resets);
        d.resetPose(new Pose2d(2, 3, Rotation2d.ZERO));
        d.path(new ChassisVelocities(1, 0, 0), new double[4]);
        d.commit(true, .02);
        assertEquals(1, io.peak(), 1e-9);
        cycle.run();
        assertFalse(driver.ready);
        assertEquals(2, d.resets);
      }
    }
  }

  @Test
  void recordedIndicationsWithSyntheticTurning() throws Exception {
    List<String[]> events;
    try (var reader =
        new BufferedReader(
            new InputStreamReader(
                getClass().getResourceAsStream("/heading-events.csv"), StandardCharsets.UTF_8))) {
      events = reader.lines().skip(1).map(s -> s.split(",")).toList();
    }
    for (var c : profiles()) {
      var io = new Wheels();
      var corners = c.kinematics().getModules();
      try (var d = new Drive(c, io)) {
        int next = 0, buttons = 0, drops = 0, resets = 0;
        double expected = 0, sensor = 32;
        for (int i = 0; i <= 54000; i++) {
          double time = i * .004;
          io.reset = io.uptime = false;
          boolean button = false;
          while (next < events.size() && Double.parseDouble(events.get(next)[0]) <= time) {
            switch (events.get(next++)[1]) {
              case "drop" -> {
                io.mask = 15;
                drops++;
              }
              case "reset_indication" -> {
                io.mask = 31;
                sensor = 0;
                io.reset = ++resets % 2 == 0;
                io.uptime = !io.reset;
              }
              case "button_8" -> {
                button = true;
                buttons++;
              }
              default -> fail();
            }
          }
          double step = i == 0 ? 0 : .30 * Math.cos(time * .32);
          expected += step;
          sensor += step;
          io.yaw = Math.IEEEremainder(sensor, 360);
          for (int j = 0; j < 4; j++) {
            var corner = corners[j];
            io.pos[j] =
                new SwerveModulePosition(
                    io.pos[j].distance + corner.getNorm() * Math.toRadians(step),
                    corner.getAngle().orElseThrow().plus(Rotation2d.fromDegrees(90)));
          }
          d.read(time);
          if (button) {
            expected = buttons % 2 == 1 ? 0 : 180;
            d.resetHeading(Rotation2d.fromDegrees(expected));
          }
          assertEquals(0, d.heading().minus(Rotation2d.fromDegrees(expected)).getDegrees(), 1e-6);
        }
        assertEquals(36, next);
        assertEquals(11, drops);
        assertEquals(19, resets);
        assertEquals(6, buttons);
        assertFalse(d.continuous.usingWheels());
      }
    }
  }

  @Test
  void timingWrapAndSilentReboot() throws Exception {
    assertTrue(PigeonHealth.fresh(-.002));
    assertTrue(PigeonHealth.fresh(.03));
    assertFalse(PigeonHealth.fresh(.0301));
    assertFalse(PigeonHealth.fresh(-.003));
    assertFalse(PigeonHealth.fresh(Double.NaN));
    for (var c : profiles()) {
      var io = new Wheels();
      try (var d = new Drive(c, io)) {
        io.yaw = 179;
        for (int i = 0; i <= 5; i++) d.read(i * .02);
        io.yaw = -179;
        d.read(.12);
        assertEquals(2, d.heading().getDegrees(), 1e-8);
        io.yaw = 0;
        d.read(.14);
        assertEquals(1, d.continuous.rejectedSteps());
        assertTrue(d.continuous.usingWheels());
        io.missing = true;
        d.read(.16);
        io.missing = false;
        io.yaw = 45;
        d.read(.18);
        d.read(.18);
        d.read(Double.NaN);
        io.yaw = Double.NaN;
        d.read(.2);
        io.yaw = 12;
        d.read(.22);
        d.read(.32);
        assertEquals(2, d.heading().getDegrees(), 1e-8);
        assertTrue(d.continuous.usingWheels());
      }
    }
    var h = new ContinuousHeading(11);
    h.update(0, null, 0);
    assertEquals(0, h.update(.01, null, 2 * Math.PI).getRadians());
    assertEquals(.01, h.update(.07, null, .01).getRadians(), 1e-9);
  }

  @Test
  void disabledResetsAndLostDriverStation() throws Exception {
    for (var c : profiles()) {
      var io = new Wheels();
      try (var d = new Drive(c, io);
          var p = new PosePanel(true)) {
        var driver = new DriverControls(d, p);
        var pad = driver.ports[5];
        ControllerTest.arm(driver, d, false);
        d.resetPose(new Pose2d(3, 4, Rotation2d.fromDegrees(45)));
        driver.in.buttons = c.competition() ? 128 : 2;
        driver.update(true, false, true, "auto", null);
        driver.in.buttons = 0;
        driver.update(true, false, true, "auto", null);
        assertEquals(180, d.heading().getDegrees(), 1e-8);
        ControllerTest.pad(pad);
        pad.buttons = 1;
        for (int i = 0; i < 10; i++) {
          d.now += .02;
          driver.update(true, false, false, "auto", null);
        }
        assertFalse(driver.ready);
        assertEquals(2, d.resets);
        pad.buttons = 0;
        ControllerTest.arm(driver, d, false);
        pad.buttons = 1;
        driver.update(true, false, false, "auto", null);
        driver.update(true, false, false, "auto", null);
        assertEquals(3, d.resets);
        assertEquals(new Pose2d(3, 4, Rotation2d.ZERO), d.pose());
        pad.buttons = 0;
        pad.axes[1] = -1;
        driver.update(false, true, false, "Drive", null);
        assertFalse(driver.ready);
        pad.axes[1] = 0;
        ControllerTest.arm(driver, d, true);
        pad.axes[1] = -1;
        driver.update(false, true, false, "Drive", null);
        driver.driveStick();
        d.commit(true, .02);
        driver.driveStick();
        d.commit(true, .02);
        assertTrue(io.peak() > 0);
        // DS lost with a still-populated device snapshot.
        driver.update(false, false, false, "Drive", null);
        driver.driveStick();
        d.commit(false, .02);
        assertNull(io.command);
        driver.update(false, true, false, "Drive", null);
        assertFalse(driver.ready);
      }
    }
  }

  @Test
  void batchUsesFreshnessPerSampleAndFieldOffsetSurvives() throws Exception {
    for (var c : profiles()) {
      var corners = c.kinematics().getModules();
      class Batch implements DriveIO {
        List<Sample> samples = new ArrayList<>();

        void sample(double time, double raw, double travel, boolean valid) {
          var positions =
              Arrays.stream(corners)
                  .map(
                      corner ->
                          new SwerveModulePosition(
                              Math.toRadians(travel) * corner.getNorm(),
                              corner.getAngle().orElseThrow().plus(Rotation2d.fromDegrees(90))))
                  .toArray(SwerveModulePosition[]::new);
          samples.add(new Sample(time, Rotation2d.fromDegrees(raw), positions, valid ? 31 : 15));
        }

        public void read(DriveInputs in, double now) {
          in.samples(samples);
          in.absoluteValid = 15;
          samples.clear();
        }
      }
      var io = new Batch();
      try (var d = new Drive(c, io)) {
        for (int i = 0; i < 6; i++) io.sample(.02 * i, 113, 0, true);
        d.read(.1);
        d.resetPose(new Pose2d(1, 2, Rotation2d.fromDegrees(75)));
        io.sample(.12, 113, 5, false);
        io.sample(.14, 0, 10, true);
        d.read(.14);
        assertEquals(85, d.heading().getDegrees(), 1e-7);
        assertTrue(d.continuous.usingWheels());
        for (int i = 8; i <= 11; i++) io.sample(.02 * i, 0, 10, true);
        io.sample(.24, 5, 10, true);
        d.read(.24);
        assertEquals(90, d.heading().getDegrees(), 1e-7);
        assertFalse(d.continuous.usingWheels());
        assertEquals(0, d.continuous.rejectedSteps());
        assertEquals(1, d.pose().getX(), 1e-7);
        assertEquals(2, d.pose().getY(), 1e-7);
      }
    }
  }
}
