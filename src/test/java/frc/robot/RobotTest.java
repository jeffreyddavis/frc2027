package frc.robot;

import static org.junit.jupiter.api.Assertions.*;

import java.nio.file.Files;
import java.nio.file.Path;
import java.util.*;
import org.junit.jupiter.api.*;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.*;
import org.wpilib.math.kinematics.*;

class RobotTest {
  static final String ID = "1234567890abcdef1234567890abcdef";

  static String profile(String id) throws Exception {
    return Files.readString(Path.of("config", id + ".properties"))
        .replace("REPLACE_WITH_ETC_MACHINE_ID", ID)
        .replace("SELECT_NATIVE_PORT", "CAN_S2");
  }

  static RobotConfig sim() throws Exception {
    return RobotConfig.parse(RobotConfig.SIM, null);
  }

  @BeforeAll
  static void hal() {
    assertTrue(HAL.initialize());
  }

  @Test
  void identityAndRouting() throws Exception {
    var test = RobotConfig.parse(profile("TEST"), ID);
    var comp = RobotConfig.parse(profile("COMPETITION"), ID);
    assertEquals(RobotConfig.Id.TEST, test.id());
    assertFalse(test.competition());
    assertTrue(comp.competition());
    assertEquals("CANivore:Steve", comp.driveBus());
    assertEquals(
        "CAN_S3",
        RobotConfig.parse(profile("COMPETITION").replace("CANivore:Steve", "CAN_S3"), ID)
            .driveBus());
    assertInstanceOf(DriveIOSim.class, sim().drive(false));
    for (var config : List.of(test, comp, sim())) {
      assertFalse(config.drive(true) instanceof DriveIOCTRE);
      assertFalse(config.drive(true) instanceof DriveIORev);
      assertNull(config.motor());
      assertTrue(config.cameras().isEmpty());
      try (var motor = new ExampleMotor(config, false);
          var vision = new Vision(config, false)) {
        motor.read();
        motor.commit(true);
      }
    }
  }

  @Test
  void rejectsUnsafeProfiles() throws Exception {
    String t = profile("TEST");
    for (String bad :
        List.of(
            "",
            RobotConfig.SIM,
            t.replace(ID, "0".repeat(32)),
            t.replace("TEST", "UNKNOWN"),
            t.replace("CAN_S2", "rio"),
            t.replace("CAN_S2", "CANivore:Steve"),
            t + "robot=COMPETITION\n",
            t + "typo=true",
            t.replace("NONE", "CAN_S2"),
            t.replace("OFF", "21"),
            t.replace("false", "yes"),
            t.replace("cameras=", "cameras=missing"))) {
      assertThrows(IllegalArgumentException.class, () -> RobotConfig.parse(bad, ID), bad);
    }
    assertThrows(IllegalArgumentException.class, () -> RobotConfig.parse(t, "f".repeat(32)));
    for (String id : List.of("TEST", "COMPETITION"))
      assertThrows(
          IllegalArgumentException.class,
          () -> RobotConfig.parse(Files.readString(Path.of("config", id + ".properties")), ID));
  }

  @Test
  void portableConfigAndCamera() throws Exception {
    for (String id : List.of("TEST", "COMPETITION")) {
      String p =
          profile(id)
              .replace("NONE", "CAN_S1")
              .replace("OFF", "20")
              .replaceFirst("cameras=", "cameras=cam\ncamera.cam=60,1,2,3,4,5,6");
      var c = RobotConfig.parse(p, ID);
      assertEquals(20, c.motor());
      assertEquals("CAN_S1", c.mechanismBus().name());
      assertArrayEquals(new double[] {1, 2, 3, 4, 5, 6}, c.cameras().getFirst().mount());
      try (var motor = new ExampleMotor(c, true);
          var vision = new Vision(c, true)) {
        motor.commit(true);
      }
    }
  }

  @Test
  void hardwareParity() throws Exception {
    assertEquals(0.3191858136, 6.75 * DriveIORev.METRES_PER_REV, 1e-10);
    assertArrayEquals(
        new int[] {1, -1, 1, -1},
        Arrays.stream(DriveIORev.IDS).mapToInt(DriveIORev.IDs::sign).toArray());
    var modules =
        List.of(
            TunerConstants.FrontLeft,
            TunerConstants.FrontRight,
            TunerConstants.BackLeft,
            TunerConstants.BackRight);
    var locations = RobotConfig.parse(profile("COMPETITION"), ID).kinematics().getModules();
    double[] offsets = {0.01611328125, 0.454345703125, 0.2158203125, 0.194580078125};
    for (int i = 0; i < 4; i++) {
      var m = modules.get(i);
      assertEquals(offsets[i], m.EncoderOffset);
      assertEquals(locations[i].getX(), m.LocationX, 1e-9);
      assertEquals(locations[i].getY(), m.LocationY, 1e-9);
      assertEquals(0.0508, m.WheelRadius, 1e-9);
      assertEquals(5.357142857142857, m.DriveMotorGearRatio);
      assertEquals(18.75, m.SteerMotorGearRatio);
    }
    assertEquals(30, modules.getFirst().SteerMotorId);
  }

  @Test
  void framesAndModuleOrder() throws Exception {
    for (String id : List.of("TEST", "COMPETITION")) {
      var c = RobotConfig.parse(profile(id), ID);
      var k = c.kinematics();
      var spin = k.toWheelVelocities(new ChassisVelocities(0, 0, 1));
      assertEquals(135, spin[0].angle.getDegrees(), 1e-8);
      assertEquals(45, spin[1].angle.getDegrees(), 1e-8);
      assertEquals(1, k.toChassisVelocities(spin).omega, 1e-9);
      assertEquals(
          -1, new ChassisVelocities(1, 0, 0).toRobotRelative(Rotation2d.CCW_90DEG).vy, 1e-9);
      assertEquals(-c.speed(), Drive.shape(c, 1, 0, 0, true).vx, 1e-9);
      assertEquals(0, Drive.shape(c, 0.01, 0, 0, false).vx);
    }
  }

  @Test
  void limitsRampAndBrake() throws Exception {
    var c =
        RobotConfig.parse(
            RobotConfig.SIM + "\nacceleration=5\nbraking=10\nangularAcceleration=20", null);
    var v = Drive.limit(c, new ChassisVelocities(), new ChassisVelocities(10, 10, 20), .02);
    assertEquals(.1, Math.hypot(v.vx, v.vy), 1e-9);
    assertEquals(.4, v.omega, 1e-9);
    assertEquals(
        .8, Drive.limit(c, new ChassisVelocities(1, 0, 0), new ChassisVelocities(), .02).vx, 1e-9);
  }

  static double[] packet() {
    return new double[] {1, 0, 0, 0, 0, 0, 80, 1, 0, 2, 1, 4, 0, 0, 0, 2, 2, .1};
  }

  @Test
  void timestampAndNoise() {
    var m = Vision.decode(10_000_000_000L, packet(), 10.01, 60).orElseThrow();
    assertEquals(9.92, m.time(), 1e-9);
    assertEquals(4.8, m.xy(), 1e-9);
    assertEquals(9.6, m.theta(), 1e-9);
  }

  @Test
  void rejectsBadFrames() {
    for (int i : new int[] {0, 2, 6, 7, 9, 17}) {
      var a = packet();
      a[i] =
          switch (i) {
            case 2 -> 2;
            case 6 -> -1;
            case 7 -> 0;
            case 9 -> 4;
            case 17 -> .4;
            default -> Double.NaN;
          };
      assertTrue(Vision.decode(10_000_000_000L, a, 10, 60).isEmpty());
    }
    assertTrue(Vision.decode(10_000_000_000L, new double[8], 10, 60).isEmpty());
    assertTrue(Vision.decode(10_000_000_000L, packet(), 12, 60).isEmpty());
    assertTrue(Vision.decode(10_000_000_000L, packet(), 9, 60).isEmpty());
  }

  @Test
  void delayedFusionUsesHistoryAndResetClearsIt() throws Exception {
    var c = sim();
    var io = new DriveIOSim(c.kinematics());
    try (var d = new Drive(c, io)) {
      d.read(1);
      io.write(c.kinematics().toWheelVelocities(new ChassisVelocities(1, 0, 0)));
      d.read(1.5);
      d.read(2);
      assertEquals(1, d.pose().getX(), 1e-9);
      var m = new Vision.Measurement(1.5, new Pose2d(.6, 0, Rotation2d.ZERO), .01, .01);
      assertEquals("accepted", d.addVision(m));
      assertTrue(d.pose().getX() > 1);
      assertEquals(
          "innovation",
          d.addVision(new Vision.Measurement(1.6, new Pose2d(10, 0, Rotation2d.ZERO), .1, .1)));
      d.resetHeading(Rotation2d.PI);
      assertEquals(Math.PI, d.heading().getRadians(), 1e-8);
      assertNotEquals("accepted", d.addVision(m));
    }
  }

  @Test
  void noRequestDisableAndDisconnectStopImmediately() throws Exception {
    var c = sim();
    var io = new DriveIOSim(c.kinematics());
    try (var d = new Drive(c, io)) {
      d.read(1);
      d.robotRelative(new ChassisVelocities(2, 0, 0));
      d.commit(true, .02);
      d.read(1.02);
      assertTrue(d.measured().vx > 0);
      d.commit(true, .02);
      d.read(1.04);
      assertEquals(0, d.measured().vx);
      d.robotRelative(new ChassisVelocities(2, 0, 0));
      d.commit(false, .02);
      d.read(1.06);
      assertEquals(0, d.measured().vx);
    }
    // A device reporting unhealthy must still receive commands while enabled.
    boolean[] wrote = {false};
    try (var d =
        new Drive(
            c,
            new DriveIO() {
              public void write(SwerveModuleVelocity[] v) {
                wrote[0] = true;
              }
            })) {
      d.read(1);
      d.robotRelative(new ChassisVelocities(2, 0, 0));
      d.commit(true, .02);
      assertTrue(wrote[0]);
    }
  }

  @Test
  void checkoutRespectsInitialHeadingAndRequirement() throws Exception {
    var c = sim();
    try (var d = new Drive(c, c.drive(false))) {
      var p = Paths.checkout(new Pose2d(2, 3, Rotation2d.CCW_90DEG));
      assertEquals(2, p.getPathPoses().getLast().getX(), 1e-9);
      assertEquals(3.5, p.getPathPoses().getLast().getY(), 1e-9);
      com.pathplanner.lib.command3.AutoBuilder.resetForTesting();
      Paths.configure(d, () -> false);
      assertTrue(Paths.follow(p).requires(d));
    }
  }

  @Test
  void profileLimitsAndSeed() throws Exception {
    String text = RobotConfig.SIM + "\nspeedFraction=0.2\nstartPose=3,4,90\nacceleration=1";
    var c = RobotConfig.parse(text, null);
    assertEquals(0.2 * 4.4196, c.speed(), 1e-10);
    assertEquals(
        .02,
        Drive.limit(c, new ChassisVelocities(), new ChassisVelocities(1, 0, 0), .02).vx,
        1e-10);
    try (var d = new Drive(c, c.drive(false))) {
      d.read(1);
      assertEquals(3, d.pose().getX());
      assertEquals(90, d.heading().getDegrees(), 1e-8);
    }
    assertThrows(
        IllegalArgumentException.class, () -> RobotConfig.parse(text.replace("0.2", "1.1"), null));
    assertThrows(
        IllegalArgumentException.class,
        () -> RobotConfig.parse(text.replace("3,4", "NaN,4"), null));
  }

  @Test
  void networkTablesCameraFusesOnlyOnce() throws Exception {
    var c =
        RobotConfig.parse(
            RobotConfig.SIM.replace("cameras=", "cameras=fixture\ncamera.fixture=1,device"), null);
    var table = org.wpilib.networktables.NetworkTableInstance.getDefault().getTable("fixture");
    try (var d = new Drive(c, c.drive(false));
        var vision = new Vision(c, false);
        var pub = table.getDoubleArrayTopic("botpose_wpiblue").publish()) {
      d.read(9.5);
      d.read(10);
      pub.set(packet(), 10_000_000_000L);
      vision.update(d, 10);
      double corrected = d.pose().getX();
      assertTrue(corrected > 0 && corrected < 1);
      vision.update(d, 10.02);
      assertEquals(corrected, d.pose().getX());
    }
  }

  @Test
  void highRateBatchSurvivesLogRoundTrip() throws Exception {
    var batch = new ArrayList<DriveIO.Sample>();
    for (int i = 0; i < 5; i++) {
      var positions = new SwerveModulePosition[4];
      Arrays.fill(positions, new SwerveModulePosition(.004 * i, Rotation2d.ZERO));
      batch.add(new DriveIO.Sample(1 + .004 * i, Rotation2d.ZERO, positions));
    }
    var original = new DriveInputsAutoLogged();
    original.healthy = true;
    original.samples(batch);
    var table = new org.littletonrobotics.junction.LogTable(0);
    original.toLog(table);
    var replay =
        new DriveIO() {
          public void read(DriveInputs in, double now) {
            ((DriveInputsAutoLogged) in).fromLog(table);
          }
        };
    try (var d = new Drive(sim(), replay)) {
      d.read(1.02);
      assertEquals(.016, d.pose().getX(), 1e-9);
      assertEquals(
          "accepted",
          d.addVision(new Vision.Measurement(1.008, new Pose2d(.008, 0, Rotation2d.ZERO), .1, .1)));
      d.read(1.04);
      assertEquals(.016, d.pose().getX(), 1e-9);
    }
  }
}
