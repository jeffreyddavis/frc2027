package frc.robot.field;

import java.io.IOException;
import java.nio.file.Path;

/** Pass the native center-origin WPILib layout to FieldGeometry.season without flipping tags. */
public interface FieldProvider {
  FieldGeometry load(Path deploy) throws IOException;

  default FieldGeometry.Symmetry symmetry() {
    return FieldGeometry.Symmetry.ROTATIONAL;
  }
}
