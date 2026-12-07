package frc.robot;

import static frc.robot.MigrationTest.fix;
import static frc.robot.Vision.Reason.*;
import static org.junit.jupiter.api.Assertions.*;

import org.junit.jupiter.api.*;
import org.wpilib.math.geometry.*;
import org.wpilib.math.kinematics.*;
import org.wpilib.networktables.*;

class DelayedTest {
  @Test
  void slowSeedAndRefinementLimits() throws Exception {
    for (double distance : new double[] {3, 6})
      try (var d = new Drive(RobotTest.sim(), new MigrationTest.Fake())) {
        for (int i = 0; i < 5; i++) {
          double now = 1 + i / 6.0;
          d.read(now);
          d.addVision(fix(now, 0), true, true, true);
        }
        assertEquals(PoseSeeder.State.VISION, d.seed.state);
        double last = -10;
        for (int i = 0; i < 150; i++) {
          double now = 2 + i * .02;
          d.read(now);
          long before = d.resets;
          var p = new Pose2d((i / 10) % 2 == 0 ? .06 : -.06, 0, Rotation2d.ZERO);
          d.addVision(new Vision.Measurement(now, p, 100, 100, distance), true, true, true);
          if (d.resets != before) {
            assertTrue(now - last >= 1);
            last = now;
          }
        }
        if (distance == 6) assertEquals(0, d.seed.refineResets);
        else assertTrue(d.seed.refineResets > 0 && d.seed.refineResets <= 3);
      }
  }

  @Test
  void slowWindowNoticeClears() throws Exception {
    var c = RobotTest.sim().vision();
    var seed = new PoseSeeder();
    for (int i = 0; i <= 5; i++) seed.observeWindow(i, false, c);
    assertTrue(seed.waiting(5, c));
    seed.observeWindow(6, true, c);
    assertFalse(seed.waiting(6, c));
  }

  private double convergence(boolean paired) throws Exception {
    String name = paired ? "pairWeight" : "singleWeight";
    var c =
        RobotConfig.parse(
            RobotConfig.SIM.replace(
                "cameras=",
                "cameras=" + name + "\ncamera." + name + "=1,device\nmt2." + name + "=" + paired),
            null);
    var table = NetworkTableInstance.getDefault().getTable(name);
    try (var d = new Drive(c, new MigrationTest.Fake());
        var v = new Vision(c, false);
        var mt1 =
            table.getDoubleArrayTopic("botpose_wpiblue").publish(PubSubOption.KEEP_DUPLICATES);
        var mt2 =
            table
                .getDoubleArrayTopic("botpose_orb_wpiblue")
                .publish(PubSubOption.KEEP_DUPLICATES)) {
      var packet = RobotTest.packet();
      packet[0] = .5;
      d.read(1);
      for (int i = 1; i <= 12; i++) {
        double now = 1 + i * .1;
        long stamp = Math.round(now * 1e9);
        d.read(now);
        mt1.set(packet, stamp);
        if (paired) mt2.set(packet, stamp);
        v.update(d, now);
      }
      assertEquals(12, v.count("Vision/" + name, ACCEPTED));
      assertEquals(2.12, d.seed.lastFix, 1e-8);
      double error = .5 - d.pose().getX();
      if (paired) {
        mt2.set(packet, 2300000000L);
        d.read(2.3);
        v.update(d, 2.3);
        d.read(2.4);
        v.update(d, 2.4);
        assertEquals(13, v.count("Vision/" + name, ACCEPTED));
        assertEquals(2.12, d.seed.lastFix, 1e-8);
      }
      return Math.abs(error);
    }
  }

  @Test
  void pairedConvergesAtLeastAsFast() throws Exception {
    double single = convergence(false);
    assertTrue(single < .5);
    assertTrue(convergence(true) <= single + 1e-9);
  }

  @BeforeAll
  static void init() {
    assertTrue(org.wpilib.hardware.hal.HAL.initialize());
  }

  @Test
  void travelAndReset() throws Exception {
    var io = new MigrationTest.Fake();
    try (var d = new Drive(RobotTest.sim(), io)) {
      assertEquals(NO_HISTORY, d.addVision(fix(1, 0)));
      d.read(1);
      io.distance = .6;
      d.read(1.2);
      assertEquals(ACCEPTED, d.addVision(fix(1.1, .3)));
      assertEquals(0, d.residual[0], 1e-8);
      assertEquals(OUTSIDE_HISTORY_NEW, d.addVision(fix(1.21, .6)));
      d.resetPose(new Pose2d());
      d.read(1.22);
      assertEquals(OUTSIDE_HISTORY_OLD, d.addVision(fix(1.1, .3)));
    }
  }

  @Test
  void recoveryRequiresTrustDistanceTimeAndSlowCapture() throws Exception {
    var c = RobotTest.sim();
    for (double error : new double[] {.35, .5, 3})
      for (boolean trust : new boolean[] {true, false})
        for (boolean spin : new boolean[] {true, false}) {
          var io =
              new DriveIO() {
                public void read(DriveInputs in, double now) {
                  in.measured =
                      c.kinematics()
                          .toWheelVelocities(
                              new ChassisVelocities(0, 0, spin && now < 2 ? 2 * Math.PI : 0));
                  var p = new SwerveModulePosition[4];
                  java.util.Arrays.fill(p, new SwerveModulePosition());
                  in.samples(java.util.List.of(new Sample(now, Rotation2d.ZERO, p)));
                }
              };
          try (var d = new Drive(c, io)) {
            d.read(1);
            for (int i = 0; i < 6; i++) d.read(1.03 + .08 * i);
            d.read(2);
            for (int i = 0; i < 5; i++) {
              var r = d.addVision(fix(1 + .08 * i, error), false, trust, true);
              if (error < 1) assertEquals(ACCEPTED, r);
              assertEquals(i == 4 && error == 3 && trust && !spin ? 1 : 0, d.resets);
            }
          }
        }
    try (var d = new Drive(c, new MigrationTest.Fake())) {
      for (int i = 0; i < 6; i++) {
        double now = 1 + i * .02;
        d.read(now);
        assertEquals(CHECKING_RELOCATION, d.addVision(fix(now, 3), false, true, true));
      }
      d.read(1.31);
      assertEquals(RESEED_ENABLED, d.addVision(fix(1.31, 3), false, true, true));
    }
  }

  @Test
  void wrapAndDisagreement() throws Exception {
    var a = new Pose2d(0, 0, Rotation2d.fromDegrees(179));
    var b = new Pose2d(0, 0, Rotation2d.fromDegrees(-179));
    assertTrue(PoseSeeder.agree(a, b, .1, 3));
    var pair = new Disagreement();
    pair.add("a-b", 1, a, b);
    assertFalse(pair.report("a-b", 1));
    pair.add("a-b", 2, a, new Pose2d());
    assertTrue(pair.report("a-b", 2));
    assertFalse(pair.report("a-b", 8));
    try (var d = new Drive(RobotTest.sim(), new MigrationTest.Fake())) {
      for (int i = 0; i < 5; i++) {
        double now = 1 + .1 * i;
        d.read(now);
        d.addVision(new Vision.Measurement(now, i % 2 == 0 ? a : b, .1, .1), false, true, true);
      }
      assertEquals(1, d.resets);
      d.read(2);
      assertEquals(ACCEPTED, d.addVision(new Vision.Measurement(2, b, .1, .1)));
    }
  }

  @Test
  void pairDuplicateClockAndReconnect() throws Exception {
    var c =
        RobotConfig.parse(
            RobotConfig.SIM.replace(
                "cameras=",
                "cameras=alpha,beta\ncamera.alpha=1,device\ncamera.beta=1,device\nmt2.alpha=true"),
            null);
    var nt = NetworkTableInstance.getDefault();
    var table = nt.getTable("alpha");
    String k = "Vision/alpha";
    try (var v = new Vision(c, false);
        var d = new Drive(c, new MigrationTest.Fake());
        var a = table.getDoubleArrayTopic("botpose_wpiblue").publish(PubSubOption.KEEP_DUPLICATES);
        var b = table.getDoubleArrayTopic("botpose_orb_wpiblue").publish();
        var hb = table.getDoubleTopic("hb").publish();
        var hb2 = nt.getTable("beta").getDoubleTopic("hb").publish()) {
      d.read(9);
      d.read(10);
      var p = RobotTest.packet();
      p[0] = 0;
      a.set(p, 10000000000L);
      a.set(p, 10000000000L);
      p[0] = 1;
      p[5] = 170;
      b.set(p, 10002000000L);
      hb2.set(1, 10000000000L);
      v.update(d, 10);
      assertEquals(1, v.count(k, ACCEPTED));
      assertEquals(1, v.tags(10.49));
      assertEquals(0, v.tags(10.5));
      assertEquals(1, v.count(k, PAIRED));
      assertEquals(1, v.count(k, DUPLICATE));
      assertTrue(d.pose().getX() > 0);
      assertEquals(0, d.heading().getDegrees(), 1e-8);
      p[6] = 1500;
      a.set(p, 10005000000L);
      p[6] = 0;
      a.set(p, 10050000000L);
      v.update(d, 10.01);
      assertEquals(1, v.count(k, EXPIRED));
      assertEquals(1, v.count(k, FUTURE));
      hb2.set(2, 10600000000L);
      v.update(d, 10.6);
      assertEquals(1, v.connected());
      hb.set(1, 10650000000L);
      p[5] = 0;
      a.set(p, 10050000000L);
      d.read(10.65);
      v.update(d, 10.65);
      v.update(d, 10.73);
      assertEquals(2, v.connected());
      assertEquals(2, v.count(k, ACCEPTED));
      assertEquals(1, v.count(k, DUPLICATE));
    }
  }

  @Test
  void uncertaintyGrows() throws Exception {
    var m = fix(1, 0);
    var w = Vision.weight(m, 2, .2, RobotTest.sim().vision());
    assertTrue(w.xy() > m.xy() && w.theta() > m.theta());
  }
}
