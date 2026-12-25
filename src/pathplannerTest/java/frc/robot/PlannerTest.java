package frc.robot;

import static org.junit.jupiter.api.Assertions.*;

import com.pathplanner.lib.command3.AutoBuilder;
import com.pathplanner.lib.path2.*;
import java.nio.file.*;
import java.util.*;
import org.junit.jupiter.api.*;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.*;
import org.wpilib.math.kinematics.*;

class PlannerTest {
  @Test
  void waypointAllowsFull720DegreesPerSecondSquared() throws Exception {
    AutoBuilder.resetForTesting();
    try (var d = new Drive(RobotTest.sim(), new MigrationTest.Fake())) {
      Paths.configure(d, () -> false);
      var w =
          new GraphWaypoint(
              new Translation2d(),
              Rotation2d.fromDegrees(90),
              null,
              Rotation2d.ZERO,
              false,
              3,
              10,
              Math.toRadians(720),
              List.of());
      var graph =
          new GraphController(
              List.of(new GraphController.Target(w, 0)),
              .02,
              .02,
              new Pose2d(),
              new ChassisVelocities(),
              true);
      for (int i = 1; i <= 5; i++) {
        d.read(.02 * i);
        var v = graph.calculate(d.pose(), new ChassisVelocities());
        assertEquals(i * .02 * Math.toRadians(720), v.omega, 1e-8);
        assertFalse(d.feedback.limited);
      }
      var stop =
          graph.calculate(new Pose2d(0, 0, Rotation2d.fromDegrees(90)), new ChassisVelocities());
      assertEquals(0, stop.omega, 1e-9);
    } finally {
      AutoBuilder.resetForTesting();
    }
  }

  @Test
  void emptyAutos(@org.junit.jupiter.api.io.TempDir Path dir) {
    assertTrue(Paths.discover(dir).isEmpty());
  }

  @BeforeAll
  static void init() {
    assertTrue(HAL.initialize());
  }

  @Test
  void graphUsesFiveAndCapsBothAxesBeforeSetpointGeneration() throws Exception {
    AutoBuilder.resetForTesting();
    try (var d = new Drive(RobotTest.sim(), new MigrationTest.Fake())) {
      Paths.configure(d, () -> false);
      var waypoint =
          new GraphWaypoint(
              new Translation2d(2, 0),
              Rotation2d.ZERO,
              null,
              Rotation2d.ZERO,
              true,
              5,
              10,
              100,
              List.of());
      var graph =
          new GraphController(
              List.of(new GraphController.Target(waypoint, 0)),
              .02,
              .02,
              new Pose2d(),
              new ChassisVelocities(),
              true);
      d.resetPose(new Pose2d(1, 1, Rotation2d.PI));
      d.seed.fresh = true;
      assertTrue(d.seed.autoStart(d, new Pose2d()));
      var v = graph.calculate(d.pose(), new ChassisVelocities());
      assertEquals(.06, Math.hypot(v.vx, v.vy), 1e-8);
      assertEquals(Math.PI / 2, Math.abs(v.omega), 1e-8);
      assertTrue(d.feedback.limited);
      for (int i = 1; i <= 25; i++) {
        d.read(i * .02);
        v = graph.calculate(d.pose(), new ChassisVelocities());
      }
      assertEquals(1, Math.hypot(v.vx, v.vy), 1e-8);
      assertEquals(Math.PI / 2, Math.abs(v.omega), 1e-8);
      d.resetPose(new Pose2d(1.9, 0, Rotation2d.ZERO));
      for (int i = 26; i <= 40; i++) {
        d.read(i * .02);
        graph.calculate(d.pose(), new ChassisVelocities());
      }
      v = graph.calculate(d.pose(), new ChassisVelocities());
      assertEquals(.5, v.vx, 1e-8);
      assertFalse(d.seed.limited);
    } finally {
      AutoBuilder.resetForTesting();
    }
  }

  @Test
  void allDeployedFilesLoadWithPinnedLibrary() throws Exception {
    AutoBuilder.resetForTesting();
    try (var d = new Drive(RobotTest.sim(), new MigrationTest.Fake())) {
      Paths.configure(d, () -> false);
      var root = Paths.root();
      assertTrue(Files.isRegularFile(root.resolve("settings.json")));
      var gui = com.pathplanner.lib.config.RobotConfig.fromGUISettings();
      assertEquals(74.088, gui.massKG, 1e-9);
      try (var files = Files.walk(root)) {
        for (var file : files.filter(Files::isRegularFile).toList()) {
          String name = file.getFileName().toString();
          if (name.endsWith(".path"))
            assertNotNull(
                PathGraph.fromPathFile(
                        root.resolve("paths")
                            .relativize(file)
                            .toString()
                            .replace('\\', '/')
                            .replaceFirst("\\.path$", ""))
                    .getStartNode());
          if (name.endsWith(".auto"))
            assertNotNull(
                Paths.load(
                        root.resolve("autos")
                            .relativize(file)
                            .toString()
                            .replace('\\', '/')
                            .replaceFirst("\\.auto$", ""))
                    .command());
        }
      }
      var auto = Paths.load("Test - Forward 0.5m");
      assertEquals(2, auto.start(false).getX(), 1e-8);
      assertEquals(14.54, auto.start(true).getX(), 1e-8);
      assertEquals(Math.PI, Math.abs(auto.start(true).getRotation().getRadians()), 1e-8);
      assertTrue(auto.command().requires(d));
      assertNotSame(auto.command(), auto.command());
      var original = d.pose();
      AutoBuilder.resetOdom(auto.start(true)).run(null);
      assertEquals(original, d.pose());
    } finally {
      AutoBuilder.resetForTesting();
    }
  }

  @Test
  void replayedSymmetryMatchesPlannerAndFileStart() throws Exception {
    var old = frc.robot.field.FieldGeometry.current();
    var previous = com.pathplanner.lib.util.FlippingUtil.symmetryType;
    AutoBuilder.resetForTesting();
    try (var d = new Drive(RobotTest.sim(), new MigrationTest.Fake())) {
      assertTrue(RobotTest.sim().fieldSymmetry().isEmpty());
      assertThrows(
          IllegalArgumentException.class,
          () -> RobotConfig.parse(RobotConfig.SIM + "\nfieldSymmetry=other", null));
      for (String mode : List.of("mirrored", "rotational")) {
        var c = RobotConfig.parse(RobotConfig.SIM + "\nfieldSymmetry=" + mode, null);
        var chosen = old.withSymmetry(c.fieldSymmetry());
        var live = new SetupInputsAutoLogged();
        live.symmetry = chosen.symmetry().name();
        var table = new org.littletonrobotics.junction.LogTable(0);
        live.toLog(table);
        var replay = new SetupInputsAutoLogged();
        replay.fromLog(table);
        frc.robot.field.FieldGeometry.install(
            old.length(),
            old.width(),
            old.source(),
            old.layoutJson(),
            old.warning(),
            replay.symmetry);
        AutoBuilder.resetForTesting();
        Paths.configure(d, () -> true);
        var auto = Paths.load("Test - Forward 0.5m");
        assertEquals(mode.equals("mirrored") ? 2 : 6.07, auto.start(true).getY(), 1e-9);
        var p = new Pose2d(2, 3, Rotation2d.fromDegrees(35));
        assertEquals(
            chosen.alliance(p, true), com.pathplanner.lib.util.FlippingUtil.flipFieldPose(p));
      }
    } finally {
      AutoBuilder.resetForTesting();
      frc.robot.field.FieldGeometry.install(
          old.length(),
          old.width(),
          old.source(),
          old.layoutJson(),
          old.warning(),
          old.symmetry().name());
      com.pathplanner.lib.util.FlippingUtil.symmetryType = previous;
    }
  }

  @Test
  void revPlanningSpeedIsIndependentOfStickScale() throws Exception {
    var rev = RoundSevenTest.profile("TEST");
    assertEquals(5, rev.speed());
    assertEquals(4.4196, Paths.model(rev).moduleConfig.maxDriveVelocityMPS, 1e-9);
    assertEquals(4.4196, Paths.model(RobotTest.sim()).moduleConfig.maxDriveVelocityMPS, 1e-9);
    assertEquals(
        5.76,
        Paths.model(RoundSevenTest.profile("COMPETITION")).moduleConfig.maxDriveVelocityMPS,
        1e-9);
  }
}
