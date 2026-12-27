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
      // The reference file stores center-origin poses. Compare in our blue-wall frame.
      var q = tag.getPose().relativeTo(new Pose3d(
          ref.getFieldLength() / 2, ref.getFieldWidth() / 2, 0, new Rotation3d(0, 0, Math.PI)));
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
  void centeredTagsStayBlueAcrossProviderAllianceAndReplay() throws Exception {
    var old = FieldGeometry.current();
    var raw = new Pose3d(6, 1, 1.5, new Rotation3d(.12, -.25, Math.toRadians(-150)));
    var field = new Field("Example", "2027", "Practice", null, 16, 8, "FRC",
        List.of(new org.wpilib.fields.FieldTag(42, raw)));
    var expected = new Pose3d(2, 3, 1.5, new Rotation3d(.12, -.25, Math.toRadians(30)));
    try {
      var live = FieldGeometry.season(field);
      var json = live.layoutJson();
      FieldGeometry.install(16, 8, live.source(), json, "", "ROTATIONAL");
      for (var g : List.of(live, FieldGeometry.current())) {
        var layout = g.layout().orElseThrow();
        assertEquals(raw, layout.getTags().getFirst().getPose());
        var pose = layout.getTagPose(42).orElseThrow();
        assertEquals(expected, pose);
        assertEquals(expected.toPose2d(), g.alliance(pose.toPose2d(), false));
        assertEquals(new Pose2d(14, 5, Rotation2d.fromDegrees(-150)),
            g.alliance(pose.toPose2d(), true));
        assertEquals(new Pose2d(14, 3, Rotation2d.fromDegrees(150)),
            g.withSymmetry(Optional.of(FieldGeometry.Symmetry.MIRRORED))
                .alliance(pose.toPose2d(), true));
        assertEquals(expected, layout.getTagPose(42).orElseThrow());
      }
    } finally {
      FieldGeometry.install(old.length(), old.width(), old.source(), old.layoutJson(),
          old.warning(), old.symmetry().name());
    }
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
