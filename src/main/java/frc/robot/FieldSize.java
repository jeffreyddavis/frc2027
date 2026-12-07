package frc.robot;

import java.nio.file.*;
import org.wpilib.fields.Field;

record FieldSize(double length, double width) {
  static final FieldSize PRACTICE = new FieldSize(16.54, 8.07);
  static FieldSize current = PRACTICE;

  FieldSize {
    if (!(length > 0 && width > 0 && Double.isFinite(length + width)))
      throw new IllegalArgumentException("Invalid field dimensions");
  }

  static FieldSize load(Path file) throws java.io.IOException {
    if (Files.notExists(file)) return PRACTICE;
    var layout = Field.loadFromFile(file);
    return new FieldSize(layout.getFieldLength(), layout.getFieldWidth());
  }
}
