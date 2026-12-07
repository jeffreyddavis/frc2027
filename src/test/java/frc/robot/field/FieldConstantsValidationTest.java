package frc.robot.field;

import static org.junit.jupiter.api.Assertions.*;

import java.nio.file.*;
import java.util.*;
import org.junit.jupiter.api.*;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.*;

class FieldConstantsValidationTest {
  @Test
  void precedenceMismatchAndFlip(@org.junit.jupiter.api.io.TempDir Path dir) throws Exception {
    assertEquals(FieldGeometry.PRACTICE, FieldGeometry.select(dir, null));
    Path grid = dir.resolve("pathplanner/navgrid.json");
    Files.createDirectories(grid.getParent());
    Files.writeString(
        grid,
        """
        {"field_size":{"x":14.2,"y":7.4}}
        """);
    var g = FieldGeometry.select(dir, null);
    assertEquals("navgrid", g.source());
    assertEquals(14.2, g.length());
    assertEquals(7.4, g.width());
    var p = new Pose2d(2, 3, Rotation2d.ZERO);
    assertEquals(p, g.alliance(p, false));
    var red = g.alliance(p, true);
    assertEquals(12.2, red.getX(), 1e-9);
    assertEquals(4.4, red.getY(), 1e-9);
    assertEquals(180, red.getRotation().getDegrees(), 1e-8);
    Path file = dir.resolve("layout.json");
    Files.writeString(
        file,
        """
        {"name":"Example","season":"2027","game":"Practice","program":"FRC","field-dimensions":{"length":14.21,"width":7.4}}
        """);
    FieldProvider provider = root -> FieldGeometry.season(Field.loadFromFile(file));
    var season = FieldGeometry.select(dir, provider);
    assertEquals("FieldConstants", season.source());
    assertTrue(season.warning().isBlank());
    assertFalse(season.layoutJson().isBlank());
    Files.writeString(
        grid,
        """
        {"field_size":{"x":14.21,"y":7.42}}
        """);
    assertTrue(FieldGeometry.select(dir, provider).warning().contains("mismatch"));
    Files.writeString(grid, "{}");
    assertFalse(FieldGeometry.select(dir, null).warning().isBlank());
  }

  @Test
  @Disabled("enable when 2027 FieldConstants arrives")
  void officialLayout() throws Exception {
    var g = FieldGeometry.load(Path.of("src/main/deploy"));
    var actual = g.layout().orElseThrow();
    var ref = Field.loadFromFile(Path.of("src/test/resources/official-2027.json"));
    var errors = new ArrayList<String>();
    if (Math.abs(ref.getFieldLength() - g.length()) > .01
        || Math.abs(ref.getFieldWidth() - g.width()) > .01) errors.add("field dimensions");
    assertFalse(ref.getTags().isEmpty());
    assertEquals(ref.getTags().size(), actual.getTags().size());
    for (var tag : ref.getTags()) {
      var p = actual.getTagPose(tag.getID());
      var q = tag.getPose();
      if (p.isEmpty()
          || p.get().getTranslation().getDistance(q.getTranslation()) > .01
          || p.get().getRotation().rotateBy(q.getRotation().inverse()).getAngle()
              > Math.toRadians(1)) errors.add("tag " + tag.getID());
    }
    System.out.println(
        "Manually check drawing revision, origin, alliance symmetry, each used element, camera maps"
            + " and Elastic background.");
    assertTrue(errors.isEmpty(), errors.toString());
  }

  @Test
  void mirroredProviderAndOverride(@org.junit.jupiter.api.io.TempDir Path dir) throws Exception {
    FieldProvider provider =
        new FieldProvider() {
          public FieldGeometry load(Path deploy) {
            return FieldGeometry.PRACTICE;
          }

          public FieldGeometry.Symmetry symmetry() {
            return FieldGeometry.Symmetry.MIRRORED;
          }
        };
    var g = FieldGeometry.select(dir, provider).withSymmetry(Optional.empty());
    var blue = new Pose2d(2, 3, Rotation2d.fromDegrees(35));
    assertEquals(blue, g.alliance(blue, false));
    var red = g.alliance(blue, true);
    assertEquals(14.54, red.getX(), 1e-9);
    assertEquals(3, red.getY(), 1e-9);
    assertEquals(145, red.getRotation().getDegrees(), 1e-9);
    assertEquals(blue, g.alliance(red, true));
    var rotated =
        g.withSymmetry(Optional.of(FieldGeometry.Symmetry.ROTATIONAL)).alliance(blue, true);
    assertEquals(5.07, rotated.getY(), 1e-9);
    assertEquals(-145, rotated.getRotation().getDegrees(), 1e-9);
  }
}
