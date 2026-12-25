package frc.robot;

import static frc.robot.Vision.Reason.*;
import static org.junit.jupiter.api.Assertions.*;

import java.nio.file.*;
import java.util.*;
import org.junit.jupiter.api.*;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.*;
import org.wpilib.math.kinematics.*;

class MigrationTest {
  @BeforeAll
  static void init() {
    assertTrue(HAL.initialize());
  }

  static final class Fake implements DriveIO {
    double distance, yaw;
    int mask = 31, writes;
    SwerveModuleVelocity[] output;
    SwerveModulePosition[] custom;

    public void read(DriveInputs in, double now) {
      var p = new SwerveModulePosition[4];
      Arrays.fill(p, new SwerveModulePosition(distance, Rotation2d.ZERO));
      in.samples(List.of(new Sample(now, new Rotation2d(yaw), custom == null ? p : custom, mask)));
      in.healthy = false;
      in.fault = "transient";
      in.faults = new String[] {"drive 1 StatorCurrLimit"};
    }

    public void write(SwerveModuleVelocity[] v) {
      writes++;
      output = v;
    }
  }

  @Test
  void gyroDropoutIntegratesTwistAndRecoveryIsContinuous() throws Exception {
    var c = RobotTest.sim();
    var io = new Fake();
    try (var d = new Drive(c, io)) {
      d.read(1);
      io.mask = 15;
      io.yaw = 2;
      var wheels = c.kinematics().toWheelVelocities(new ChassisVelocities(0, 0, .2));
      io.custom =
          Arrays.stream(wheels)
              .map(w -> new SwerveModulePosition(w.velocity, w.angle))
              .toArray(SwerveModulePosition[]::new);
      d.read(1.02);
      assertEquals(.2, d.heading().getRadians(), 1e-8);
      io.mask = 31;
      d.read(1.04);
      assertEquals(.2, d.heading().getRadians(), 1e-8);
      d.read(1.06);
      d.read(1.08);
      d.read(1.10);
      io.yaw += .1;
      d.read(1.12);
      assertEquals(.3, d.heading().getRadians(), 1e-8);
    }
  }

  @Test
  void missingWheelEstimatedAndRemainingModulesStillCommanded() throws Exception {
    var io = new Fake();
    try (var d = new Drive(RobotTest.sim(), io)) {
      d.read(1);
      io.distance = 1;
      io.mask = 30;
      d.read(1.02);
      assertEquals(1, d.pose().getX(), 1e-8);
      d.robotRelative(new ChassisVelocities(1, 0, 0));
      d.commit(true, .02);
      assertEquals(1, io.writes);
      assertEquals(4, io.output.length);
      io.mask = 31;
      d.read(1.04);
      assertEquals(1, d.pose().getX(), 1e-8);
      io.distance = 2;
      d.read(1.06);
      assertEquals(2, d.pose().getX(), 1e-8);
      d.robotRelative(new ChassisVelocities(Double.NaN, 0, 0));
      d.commit(true, .02);
      assertEquals(1, io.writes);
    }
  }

  static Vision.Measurement fix(double t, double x) {
    return new Vision.Measurement(t, new Pose2d(x, 0, Rotation2d.ZERO), .1, .1, 2);
  }

  static Vision.Reason seed(Drive d, double end, double x) {
    // Start after the baseline sample so history covers every capture.
    Vision.Reason result = null;
    for (int i = 0; i < 5; i++) {
      double now = end + i * .01;
      d.read(now);
      result = d.addVision(fix(now, x), true, true, true);
    }
    return result;
  }

  @Test
  void disabledMeanAndShortDisable() throws Exception {
    try (var d = new Drive(RobotTest.sim(), new Fake())) {
      d.read(.9);
      assertEquals(INNOVATION, d.addVision(fix(.9, 3), true, false, true));
      for (int i = 0; i < 5; i++) {
        double now = 1 + i * .1;
        d.read(now);
        d.addVision(
            new Vision.Measurement(
                now, new Pose2d(0, 0, Rotation2d.fromDegrees(i == 0 ? 8 : 0)), .1, .1),
            true,
            true,
            true);
        assertEquals(i == 4 ? 1 : 0, d.resets);
      }
      assertEquals(1.6, d.heading().getDegrees(), .01);
      d.seed.clearFreshVision();
      seed(d, 2, 0);
      assertTrue(d.seed.fresh);
      assertEquals(1, d.resets);
      // Separate the two placements by more than the one-second averaging window.
      seed(d, 3.1, .1);
      assertEquals(2, d.resets);
      assertEquals(.1, d.pose().getX(), 1e-8);
    }
  }

  @Test
  void disabledSeedsDespiteFiveMetreErrorAndFaults() throws Exception {
    try (var d = new Drive(RobotTest.sim(), new Fake())) {
      d.read(1);
      assertEquals(SEED, seed(d, 1, 5));
      assertEquals(5, d.pose().getX());
      assertEquals(PoseSeeder.State.VISION, d.seed.state);
      d.seed.autoStart(d, new Pose2d());
      assertEquals(5, d.pose().getX());
    }
  }

  @Test
  void enabledRejectsIsolatedOutlierAndReseedsOnlyOnAgreement() throws Exception {
    try (var d = new Drive(RobotTest.sim(), new Fake())) {
      d.read(1);
      assertEquals(INNOVATION, d.addVision(fix(1, 9)));
      for (int i = 1; i <= 5; i++) {
        double time = 1 + i * .1;
        d.read(time);
        assertEquals(
            i == 5 ? RESEED_ENABLED : CHECKING_RELOCATION,
            d.addVision(fix(time, 5), false, true, true));
      }
      assertEquals(5, d.pose().getX());
      assertEquals(PoseSeeder.State.VISION, d.seed.state);
    }
  }

  @Test
  void headingResetAllowsVision() throws Exception {
    try (var d = new Drive(RobotTest.sim(), new Fake())) {
      d.read(1);
      d.resetHeading(Rotation2d.PI);
      d.read(1.02);
      assertEquals(SEED, seed(d, 1.02, 5));
      assertEquals(5, d.pose().getX());
    }
  }

  @Test
  void headingResetAllowsFallback() throws Exception {
    try (var d = new Drive(RobotTest.sim(), new Fake())) {
      d.read(1);
      d.resetHeading(Rotation2d.ZERO);
      var start = new Pose2d(2, 3, Rotation2d.PI);
      d.seed.autoStart(d, start);
      assertEquals(start, d.pose());
      assertEquals(PoseSeeder.State.AUTO_FALLBACK, d.seed.state);
    }
  }

  @Test
  void eachRunUsesOnlyFreshDisabledVision() throws Exception {
    try (var d = new Drive(RobotTest.sim(), new Fake())) {
      var start = new Pose2d(2, 3, Rotation2d.PI);
      for (int i = 0; i < 2; i++) {
        d.resetPose(new Pose2d());
        d.seed.autoStart(d, start);
        assertEquals(start, d.pose());
      }
      d.read(1);
      seed(d, 1, 6);
      d.seed.autoStart(d, start);
      assertEquals(6, d.pose().getX());
      d.seed.autoStart(d, start);
      assertEquals(start, d.pose());
      d.read(2);
      seed(d, 2, 5);
      d.seed.autoStart(d, start);
      assertEquals(5, d.pose().getX());
    }
  }

  @Test
  void holdRejectsMisplacedVisionStart() throws Exception {
    try (var d =
        new Drive(RobotConfig.parse(RobotConfig.SIM + "\nautoStartMode=hold", null), new Fake())) {
      d.read(1);
      seed(d, 1, 5);
      assertFalse(d.seed.autoStart(d, new Pose2d()));
      assertTrue(d.seed.held);
      assertEquals(5, d.pose().getX());
    }
  }

  @Test
  void runBoundsCorrectionUntilNearTarget() throws Exception {
    try (var d = new Drive(RobotTest.sim(), new Fake())) {
      d.read(1);
      seed(d, 1, 5);
      assertTrue(d.seed.autoStart(d, new Pose2d()));
      var v = new ChassisVelocities(3, 4, -4);
      var bounded = d.seed.correction(d, new Pose2d(), v);
      assertEquals(1, Math.hypot(bounded.vx, bounded.vy), 1e-9);
      assertEquals(-Math.PI / 2, bounded.omega, 1e-9);
      assertSame(v, d.seed.correction(d, d.pose(), v));
    }
  }

  @Test
  void disabledRelocationIgnoresWeakKalmanWeight() throws Exception {
    var c = RobotTest.sim();
    var sim = new DriveIOSim(c.kinematics());
    try (var d = new Drive(c, sim)) {
      d.read(1);
      for (int i = 0; i < 5; i++) {
        double now = 1 + i * .01;
        d.read(now);
        d.addVision(new Vision.Measurement(now, sim.truth, 27, 81), true, true, true);
      }
      sim.truth = sim.truth.transformBy(new Transform2d(2, 0, Rotation2d.ZERO));
      for (int i = 1; i <= 5; i++) {
        double now = 1 + .1 * i;
        d.read(now);
        d.addVision(new Vision.Measurement(now, sim.truth, 27, 81), true, true, true);
      }
      assertEquals(sim.truth, d.pose());
      assertTrue(d.seed.fresh);
    }
  }

  @Test
  void movingRecoveryPreservesTravelAfterCapture() throws Exception {
    for (double error : new double[] {3, 4}) {
      var io = new Fake();
      try (var d = new Drive(RobotTest.sim(), io)) {
        d.read(1);
        for (int i = 1; i <= 5; i++) {
          double now = 1 + i * .1;
          io.distance = .2 * i;
          d.read(now);
          var frame =
              new Vision.Measurement(
                  now - .05, new Pose2d(io.distance - .1 + error, 0, Rotation2d.ZERO), 27, 81);
          var result = d.addVision(frame, false, true, true);
          if (i == 5) assertEquals(RESEED_ENABLED, result);
        }
        assertEquals(1 + error, d.pose().getX(), .01);
      }
    }
  }

  @Test
  void enabledVisionToVisionAndRepeatedHeadingResetsPushQuest() throws Exception {
    var c = RobotTest.sim();
    var q = new QuestSource(c, true);
    var sent = new ArrayList<Pose3d>();
    try (var d = new Drive(c, new Fake())) {
      d.read(1);
      seed(d, 1, 5);
      q.align(d, 1.04, true, true, sent::add);
      for (int i = 1; i <= 5; i++) {
        double now = 1.04 + i * .1;
        d.read(now);
        d.addVision(fix(now, 9), false, true, true);
        q.align(d, now, false, true, sent::add);
      }
      assertEquals(2, sent.size());
      assertEquals(9, QuestSource.toRobot(sent.getLast(), c.questMount()).getX(), 1e-8);
      for (int i = 0; i < 2; i++) {
        d.resetHeading(Rotation2d.PI);
        q.align(d, 2 + i, false, true, sent::add);
      }
      assertEquals(4, sent.size());
      assertEquals(4, d.resets);
    }
  }

  @Test
  void delayedCameraStillFusesAfterNewerQuest() throws Exception {
    try (var d = new Drive(RobotTest.sim(), new Fake())) {
      d.read(1);
      d.read(1.5);
      assertEquals(ACCEPTED, d.addVision(fix(1.45, 0), false, false, false));
      assertEquals(ACCEPTED, d.addVision(fix(1.2, .2), false, true, true));
      assertTrue(d.pose().getX() > 0);
      assertEquals(ACCEPTED, d.addVision(fix(1.49, .1), false, false, false));
      d.read(3);
      assertEquals(OUTSIDE_HISTORY_OLD, d.addVision(fix(1.1, 0)));
    }
  }

  @Test
  void missingWheelAndGyroRecoverStraightAndRotationalMotion() throws Exception {
    var c = RobotTest.sim();
    for (int missing = 0; missing < 4; missing++) {
      var io = new Fake();
      try (var d = new Drive(c, io)) {
        d.read(1);
        io.mask = 15 ^ (1 << missing);
        io.distance = 1;
        d.read(1.02);
        assertEquals(1, d.pose().getX(), 1e-8);
        assertEquals(0, d.heading().getRadians(), 1e-8);
        io.custom =
            Arrays.stream(c.kinematics().toWheelVelocities(new ChassisVelocities(0, 0, .2)))
                .map(w -> new SwerveModulePosition(1 + w.velocity, w.angle))
                .toArray(SwerveModulePosition[]::new);
        d.read(1.04);
        assertEquals(.2, d.heading().getRadians(), 1e-8);
        assertEquals(1, d.pose().getX(), 1e-8);
      }
    }
  }

  @Test
  void revLossAndRecoveryBothRequireHalfASecond() throws Exception {
    class Modules implements DriveIO {
      int valid = 15, running;

      public void read(DriveInputs in, double now) {
        in.absoluteValid = valid;
      }

      public void write(SwerveModuleVelocity[] v, double[] ff, int stopped) {
        running = 15 & ~stopped;
      }
    }
    var io = new Modules();
    var c = RobotConfig.parse(RobotTest.profile("TEST"), RobotTest.ID);
    try (var d = new Drive(c, io)) {
      double[] times = {1, 1.49, 1.5, 2, 2.3, 2.4, 2.89, 2.91};
      int[] good = {13, 13, 13, 15, 13, 15, 15, 15}, expected = {15, 15, 13, 13, 13, 13, 13, 15};
      for (int i = 0; i < times.length; i++) {
        io.valid = good[i];
        d.read(times[i]);
        d.robotRelative(new ChassisVelocities(1, 0, 0));
        d.commit(true, .02);
        assertEquals(expected[i], io.running);
      }
    }
  }

  @Test
  void hardwareAlertsDebounceAndPowerEventsCountEdges() {
    var list = new ArrayList<String>();
    FaultNames.add(
        list, "drive 1", (1 << 20) | (1 << 3) | (1 << 18) | (1 << 22), FaultNames.Device.TALON);
    assertEquals(
        List.of(
            "drive 1 Undervoltage",
            "drive 1 RemoteSensorDataInvalid",
            "drive 1 StatorCurrLimit",
            "drive 1 UsingFusedCANcoderWhileUnlicensed"),
        list);
    var f = new FaultNames();
    var all = list.toArray(String[]::new);
    f.update("Test", all, 1);
    assertFalse(f.alerting(all[1], 1.49));
    f.update("Test", all, 1.5);
    assertTrue(f.alerting(all[1], 1.5));
    assertFalse(f.alerting(all[2], 1.5));
    assertEquals(1, f.count("StatorCurrLimit"));
    f.update("Test", new String[0], 2);
    f.update("Test", all, 3);
    assertEquals(2, f.count("Undervoltage"));
    assertFalse(f.alerting(all[1], 3));
    assertTrue(FaultNames.hardware("SPARK 2 sensor"));
    assertFalse(FaultNames.hardware("SPARK 2 brownout"));
  }

  @Test
  void cameraWatchRequiresContinuousDisabledConnection() {
    var watch = new Vision.PoseWatch();
    assertFalse(watch.missing(0, true, true, false));
    assertTrue(watch.missing(10, true, true, false));
    assertFalse(watch.missing(11, true, true, true));
    assertFalse(watch.missing(20, true, true, false));
    assertFalse(watch.missing(21, false, true, false));
    assertFalse(watch.missing(33, true, true, false));
  }

  @Test
  void optimizationWaitsAndRepeatsAfterReconfiguration() {
    try (var r = new Retry()) {
      int[] calls = {0, 0};
      r.add("motor", () -> ++calls[0] > 1);
      r.afterConfiguration("rates", () -> ++calls[1] > 0);
      r.attempt();
      assertEquals(0, calls[1]);
      r.attempt();
      r.attempt();
      assertEquals(1, calls[1]);
      r.add("motor", () -> true);
      r.attempt();
      assertEquals(2, calls[1]);
    }
  }

  @Test
  void commissioningFeedforwardScale() throws Exception {
    assertEquals(
        .5, RobotConfig.parse(RobotTest.profile("TEST"), RobotTest.ID).pathFeedforwardScale());
    assertEquals(
        1,
        RobotConfig.parse(RobotTest.profile("COMPETITION"), RobotTest.ID).pathFeedforwardScale());
    assertEquals(
        0,
        RobotConfig.parse(RobotConfig.SIM + "\npathFeedforwardScale=0", null)
            .pathFeedforwardScale());
    assertThrows(
        IllegalArgumentException.class,
        () -> RobotConfig.parse(RobotConfig.SIM + "\npathFeedforwardScale=NaN", null));
  }

  @Test
  void secondaryCannotSeedAndHasNoHeadingWeight() {
    var m =
        Vision.decode(10_000_000_000L, RobotTest.packet(), 10, 300, .02, .06, true).orElseThrow();
    assertEquals(Double.POSITIVE_INFINITY, m.theta());
    assertEquals(24, m.xy(), 1e-8);
  }

  @Test
  void twoWeakCamerasCanAgreeAndSwitchModes() throws Exception {
    var c =
        RobotConfig.parse(
            RobotConfig.SIM.replace(
                "cameras=",
                "cameras=one,two\n"
                    + "camera.one=1,device\n"
                    + "camera.two=1,device\n"
                    + "mt2.one=true\n"
                    + "switchModes.one=true\n"
                    + "disabledPipeline.one=3\n"
                    + "enabledPipeline.one=4\n"
                    + "calibrationPipeline.one=5"),
            null);
    var nt = org.wpilib.networktables.NetworkTableInstance.getDefault();
    var one = nt.getTable("one");
    try (var d = new Drive(c, new Fake());
        var vision = new Vision(c, false);
        var a = one.getDoubleArrayTopic("botpose_wpiblue").publish();
        var b = nt.getTable("two").getDoubleArrayTopic("botpose_wpiblue").publish();
        var orb = one.getDoubleArrayTopic("botpose_orb_wpiblue").publish();
        var pipeline = one.getDoubleTopic("pipeline").subscribe(-1);
        var imu = one.getDoubleTopic("imumode_set").subscribe(-1);
        var yaw = one.getDoubleArrayTopic("robot_orientation_set").subscribe(new double[0]);
        var calibration =
            nt.getTable("Tunables")
                .getSubTable("Vision")
                .getBooleanTopic("CalibrateLimelights")
                .publish()) {
      d.read(9.5);
      d.read(10);
      var packet = RobotTest.packet();
      packet[0] = 5;
      packet[9] = 2.5;
      orb.set(packet, 9990000000L);
      a.set(packet, 10000000000L);
      vision.update(d, 10, true);
      assertEquals(3, pipeline.get());
      assertEquals(PoseSeeder.State.UNSEEDED, d.seed.state);
      calibration.set(true);
      b.set(packet, 10010000000L);
      d.read(10.02);
      vision.update(d, 10.02, true);
      assertEquals(5, pipeline.get());
      assertEquals(1, imu.get());
      for (int i = 1; i <= 5; i++) {
        double now = 10.02 + .04 * i;
        packet[0] += .001;
        a.set(packet, Math.round(now * 1e9));
        b.set(packet, Math.round((now + .001) * 1e9));
        d.read(now);
        vision.update(d, now, true);
      }
      assertEquals(PoseSeeder.State.VISION, d.seed.state);
      vision.update(d, 10.3, false);
      assertEquals(4, pipeline.get());
      assertEquals(0, imu.get());
      assertEquals(d.heading().getDegrees(), yaw.get()[0], 1e-8);
    }
  }

  @Test
  void questMountRoundTrip() throws Exception {
    var c = RobotConfig.parse(RobotConfig.SIM + "\nquest=on", null);
    var p = new Pose2d(1, 5, Rotation2d.CCW_90DEG);
    assertEquals(p, QuestSource.toRobot(QuestSource.toQuest(p, c.questMount()), c.questMount()));
    assertEquals(.1651, c.questMount().getZ(), 1e-8);
  }

  @Test
  void shortAndLongWheelLossRebaseWithoutDoubleCounting() throws Exception {
    var io = new Fake();
    try (var d = new Drive(RobotTest.sim(), io)) {
      d.read(1);
      io.mask = 30;
      d.read(1.02);
      io.mask = 31;
      io.distance = .04;
      d.read(1.04);
      assertEquals(.04, d.pose().getX(), 1e-9);
      io.mask = 30;
      d.read(1.06);
      d.read(1.6);
      io.mask = 31;
      io.distance = .08;
      d.read(1.62);
      assertEquals(.08, d.pose().getX(), 1e-9);
    }
  }

  @Test
  void repeatedTimestampAndRelativeSourcesCannotReseed() throws Exception {
    try (var d = new Drive(RobotTest.sim(), new Fake())) {
      d.read(1);
      for (int i = 0; i < 6; i++) assertEquals(INNOVATION, d.addVision(fix(1, 5)));
      for (int i = 1; i <= 6; i++) {
        double time = 1 + i * .1;
        d.read(time);
        assertEquals(INNOVATION, d.addVision(fix(time, 5), false, true, false));
      }
      assertEquals(PoseSeeder.State.UNSEEDED, d.seed.state);
    }
  }

  @Test
  void lateHardwareAndTransientReadRecoverWithoutRestart() throws Exception {
    var calls = new java.util.concurrent.atomic.AtomicInteger();

    try (var drive =
        new RecoveringDrive(
            () -> {
              if (calls.incrementAndGet() == 1)
                throw new IllegalStateException("simulated late bus");
              return new DriveIO() {
                boolean first = true;

                public void read(DriveInputs in, double now) {
                  if (first) {
                    first = false;
                    throw new IllegalStateException("simulated read");
                  }
                  in.fault = "";
                  in.healthy = true;
                }
              };
            })) {
      var in = new DriveIO.DriveInputs();
      long deadline = System.nanoTime() + 5_000_000_000L;
      do {
        drive.read(in, 1);
        if (in.fault.contains("simulated read")) break;
        Thread.sleep(10);
      } while (System.nanoTime() < deadline);
      assertTrue(in.fault.contains("simulated read"));
      assertFalse(in.healthy);
      drive.read(in, 2);
      assertTrue(in.healthy);
      assertEquals(2, calls.get());
    }
  }

  @Test
  void configRetryDoesNotRepeatSuccess() {
    try (var retry = new Retry()) {
      int[] calls = {0, 0};
      retry.add("a", () -> ++calls[0] > 0);
      retry.add("b", () -> ++calls[1] > 1);
      retry.attempt();
      assertEquals("b", retry.remaining());
      retry.attempt();
      assertEquals("", retry.remaining());
      assertArrayEquals(new int[] {1, 2}, calls);
    }
  }

  @Test
  void driverSlewIsConfigurableFieldRelativeAndPathsBypassIt() throws Exception {
    var goal = new ChassisVelocities(2, 0, 0);
    assertEquals(.14, Drive.limit(RobotTest.sim(), new ChassisVelocities(), goal, .02).vx, 1e-9);
    var c = RobotConfig.parse(RobotConfig.SIM + "\nacceleration=1", null);
    var io = new Fake();
    try (var d = new Drive(c, io)) {
      d.read(1);
      d.fieldRelative(goal);
      d.commit(true, .02);
      assertEquals(.02, io.output[0].velocity, 1e-9);
      d.stop();
      d.resetHeading(Rotation2d.PI);
      d.fieldRelative(goal);
      d.commit(true, .02);
      assertEquals(-.02, io.output[0].velocity, 1e-9);
      d.commit(true, .02);
      d.fieldRelative(goal);
      d.commit(true, .02);
      assertEquals(-.02, io.output[0].velocity, 1e-9);
      d.path(goal, new double[4]);
      d.commit(true, .02);
      assertEquals(2, io.output[0].velocity, 1e-9);
      d.commit(false, .02);
      d.fieldRelative(goal);
      d.commit(true, .02);
      assertEquals(-.02, io.output[0].velocity, 1e-9);
    }
  }
}
