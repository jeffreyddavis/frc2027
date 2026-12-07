package frc.robot.field;

import java.io.IOException;
import java.nio.file.Path;

/** Implement FieldConstantsProvider here when the season layout becomes available. */
public interface FieldProvider {
  FieldGeometry load(Path deploy) throws IOException;

  default FieldGeometry.Symmetry symmetry() {
    return FieldGeometry.Symmetry.ROTATIONAL;
  }
}
