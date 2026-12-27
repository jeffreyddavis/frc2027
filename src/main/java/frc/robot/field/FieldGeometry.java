package frc.robot.field;

import io.avaje.jsonb.Jsonb;
import java.io.IOException;
import java.nio.file.*;
import java.util.*;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.*;

public record FieldGeometry(
    double length,
    double width,
    String source,
    Optional<Field> layout,
    String warning,
    Symmetry symmetry) {
  public static final FieldGeometry PRACTICE =
      new FieldGeometry(16.54, 8.07, "2026 fallback", Optional.empty(), "");
  private static FieldGeometry active = PRACTICE;

  // Both transforms use blue-origin coordinates. Reflection reverses the
  // sense of rotation. Driver-relative stick and MOVE directions depend
  // only on the station wall and never pass through this transform.
  public Pose2d alliance(Pose2d blue, boolean red) {
    if (!red) return blue;
    var yaw = blue.getRotation();
    return symmetry == Symmetry.MIRRORED
        ? new Pose2d(length - blue.getX(), blue.getY(), Rotation2d.PI.minus(yaw))
        : new Pose2d(length - blue.getX(), width - blue.getY(), yaw.plus(Rotation2d.PI));
  }

  public static FieldGeometry season(Field layout) {
    return new FieldGeometry(
        layout.getFieldLength(), layout.getFieldWidth(), "FieldConstants", Optional.of(layout), "");
  }

  public String layoutJson() {
    // WPILib serializes raw center-frame tags. The origin only affects getTagPose().
    return layout
        .map(l -> l.getJson() != null ? l.getJson() : Jsonb.instance().type(Field.class).toJson(l))
        .orElse("");
  }

  public static void install(
      double length, double width, String source, String json, String warning, String symmetry) {
    active =
        new FieldGeometry(
            length,
            width,
            source,
            json.isBlank()
                ? Optional.empty()
                : Optional.of(Jsonb.instance().type(Field.class).fromJson(json)),
            warning,
            Symmetry.valueOf(symmetry));
  }

  public static FieldGeometry load(Path deploy) throws IOException {
    FieldProvider provider = null;
    try {
      provider =
          Class.forName("frc.robot.field.FieldConstantsProvider")
              .asSubclass(FieldProvider.class)
              .getDeclaredConstructor()
              .newInstance();
    } catch (ClassNotFoundException absent) {
      /* Expected until kickoff. */
    } catch (ReflectiveOperationException | LinkageError e) {
      throw new IOException("Cannot initialize FieldConstantsProvider", e);
    }
    return select(deploy, provider);
  }

  public FieldGeometry {
    if (!(length > 0 && width > 0 && Double.isFinite(length + width)))
      throw new IllegalArgumentException("Invalid field dimensions");
    // Apply the same reference frame to live and replayed layouts. This sets an absolute
    // origin, so copying a geometry or overriding symmetry never compounds a transform.
    layout.ifPresent(field -> field.setOrigin(Field.OriginPosition.BLUE_ALLIANCE_WALL_RIGHT_SIDE));
  }

  public enum Symmetry {
    ROTATIONAL,
    MIRRORED
  }

  public static FieldGeometry current() {
    return active;
  }

  FieldGeometry(
      double length, double width, String source, Optional<Field> layout, String warning) {
    this(length, width, source, layout, warning, Symmetry.ROTATIONAL);
  }

  public FieldGeometry withSymmetry(Optional<Symmetry> override) {
    return new FieldGeometry(length, width, source, layout, warning, override.orElse(symmetry));
  }

  static FieldGeometry select(Path deploy, FieldProvider provider) throws IOException {
    FieldGeometry grid = new PracticeFieldProvider().load(deploy);
    if (provider == null) return grid;
    var season = provider.load(deploy);
    String warning = grid.warning;
    if (grid.source.equals("navgrid")
        && (Math.abs(grid.length - season.length) > .010000001
            || Math.abs(grid.width - season.width) > .010000001))
      warning =
          "Field size mismatch. Provider "
              + season.length
              + " x "
              + season.width
              + " m, navgrid "
              + grid.length
              + " x "
              + grid.width
              + " m";
    return new FieldGeometry(
        season.length, season.width, season.source, season.layout, warning, provider.symmetry());
  }
}

final class PracticeFieldProvider implements FieldProvider {
  public FieldGeometry load(Path deploy) throws IOException {
    Path file = deploy.resolve("pathplanner/navgrid.json");
    if (Files.notExists(file)) return FieldGeometry.PRACTICE;
    try {
      var grid = Jsonb.instance().type(Map.class).fromJson(Files.readString(file));
      if (!(grid.get("field_size") instanceof Map<?, ?> size))
        throw new IllegalArgumentException("missing field_size");
      return new FieldGeometry(
          ((Number) size.get("x")).doubleValue(),
          ((Number) size.get("y")).doubleValue(),
          "navgrid",
          Optional.empty(),
          "");
    } catch (RuntimeException | IOException e) {
      var fallback = FieldGeometry.PRACTICE;
      return new FieldGeometry(
          fallback.length(),
          fallback.width(),
          fallback.source(),
          Optional.empty(),
          "Invalid navgrid field_size. Check the deployed field dimensions");
    }
  }
}
