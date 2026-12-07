package frc.robot;

import static frc.robot.PoseSeeder.State.*;
import static frc.robot.Readiness.Level.*;
import static org.junit.jupiter.api.Assertions.*;

import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.*;

class ReadinessTest {
  @Test
  void table() throws Exception {
    var c = RobotTest.sim().ready();
    var p = new Pose2d(1, 2, Rotation2d.ZERO);
    var blue = Readiness.Placement.of(new Pose2d(), p, false);
    var red = Readiness.Placement.of(new Pose2d(), p, true);
    assertEquals(1, blue.forward());
    assertEquals(2, blue.left());
    assertEquals(-1, red.forward());
    assertEquals(-2, red.left());
    var ok = Readiness.Placement.of(p, p, false);
    var none = Readiness.Placement.of(p, null, false);
    record Row(
        String name,
        boolean known,
        String fault,
        boolean cameras,
        PoseSeeder.State state,
        double age,
        Readiness.Placement error,
        Readiness.Level level,
        String reason) {}
    for (var row :
        new Row[] {
          new Row("a", true, "", true, VISION, 1, ok, READY, "verified"),
          new Row("a", false, "", true, VISION, 1, ok, NOT_READY, "alliance"),
          new Row("a", true, "module", true, VISION, 1, ok, NOT_READY, "incomplete"),
          new Row("00 Hold", true, "", false, UNSEEDED, -1, none, CHECK, "NO AUTO POSE"),
          new Row("", true, "", true, VISION, 1, none, TELEOP, "teleop selected, pose VISION"),
          new Row("Drive", false, "module", false, MANUAL, -1, none, NOT_READY, "incomplete"),
          new Row("Drive", false, "", false, MANUAL, -1, none, TELEOP, "pose MANUAL"),
          new Row(TestControls.MODE, false, "", false, MANUAL, -1, none, TELEOP, "test controls"),
          new Row("relative", true, "", true, VISION, 1, none, NOT_READY, "no auto"),
          new Row("a", true, "", false, UNSEEDED, -1, ok, CHECK, "no cameras"),
          new Row("a", true, "", true, MANUAL, -1, ok, CHECK, "manual"),
          new Row("a", true, "", true, UNSEEDED, -1, ok, CHECK, "no vision"),
          new Row("a", true, "", true, VISION, 2, ok, CHECK, "old"),
          new Row("a", true, "", true, VISION, 1, red, CHECK, "move"),
          new Row(
              "a",
              true,
              "",
              true,
              VISION,
              1,
              Readiness.Placement.of(new Pose2d(1, 2, Rotation2d.PI), p, false),
              CHECK,
              "heading")
        }) {
      var r =
          Readiness.evaluate(
              new Readiness.Inputs(
                  row.name,
                  row.known,
                  false,
                  row.fault,
                  row.cameras,
                  row.state,
                  true,
                  row.age,
                  row.error,
                  c));
      assertEquals(row.level, r.level());
      assertTrue(r.reason().contains(row.reason));
    }
  }

  @Test
  void fieldRequiresAnAutoAndDriveFaultsTakePriority() throws Exception {
    var limits = RobotTest.sim().ready();
    var none = Readiness.Placement.of(new Pose2d(), null, false);
    for (String name : new String[] {"", "Drive", TestControls.MODE}) {
      var r =
          Readiness.evaluate(
              new Readiness.Inputs(name, true, true, "", false, UNSEEDED, false, -1, none, limits));
      assertEquals(NOT_READY, r.level());
      assertTrue(r.reason().contains("no auto selected"));
      for (boolean fms : new boolean[] {true, false}) {
        r =
            Readiness.evaluate(
                new Readiness.Inputs(
                    name, true, fms, "gyro", false, UNSEEDED, false, -1, none, limits));
        assertEquals(NOT_READY, r.level());
        assertTrue(r.reason().contains("gyro"));
      }
    }
    assertEquals(
        CHECK,
        Readiness.evaluate(
                new Readiness.Inputs(
                    "00 Hold", true, true, "", false, UNSEEDED, false, -1, none, limits))
            .level());
  }

  @Test
  void closingAnOldOpModeCannotClearItsReplacement() {
    var selection = new Robot.Selection();
    var old = selection.new Mode("Drive");
    var newer = selection.new Mode("File");
    old.close();
    assertEquals("File", selection.name());
    var sameName = selection.new Mode("File");
    newer.close();
    assertEquals("File", selection.name());
    sameName.close();
    assertEquals("", selection.name());
  }
}
