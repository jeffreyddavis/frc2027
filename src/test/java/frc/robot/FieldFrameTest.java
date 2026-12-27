package frc.robot;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.field.FieldGeometry;
import java.util.List;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.*;

class FieldFrameTest {
  @Test
  void limelightAndQuestUseBlueCoordinatesOnBothAlliances() {
    var field = FieldGeometry.PRACTICE;
    var blue = new Pose2d(2, 3, Rotation2d.fromDegrees(25));
    var mount = new Transform3d(.25, -.1, .4, new Rotation3d(0, 0, Math.PI / 2));
    for (boolean red : List.of(false, true)) {
      var expected = field.alliance(blue, red);
      double[] packet = {
        red ? 14.54 : 2, red ? 5.07 : 3, 0, 0, 0, red ? -155 : 25,
        40, 1, 0, 1, 1, 1, 0, 0, 0, 1, 1, .1
      };
      for (boolean mt2 : List.of(false, true)) {
        var frame = Vision.decode(12340000000L, packet, 12.5, 1, .02, .04, mt2).orElseThrow();
        assertEquals(expected, frame.pose());
        assertEquals(12.30, frame.time(), 1e-10);
      }
      var headset = QuestSource.toQuest(expected, mount);
      assertEquals(new Pose3d(expected).transformBy(mount), headset);
      assertEquals(expected, QuestSource.toRobot(headset, mount));
    }
  }
}
