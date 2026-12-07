package frc.robot;

import frc.robot.field.FieldGeometry;
import java.util.*;
import java.util.function.BooleanSupplier;
import org.wpilib.command3.Command;
import org.wpilib.math.geometry.*;

/** The default implementation keeps drive, Hold and checkout independent of optional libraries. */
interface AutoSource {

  String RELATIVE = "Checkout 0.5 m (relative)";

  record Auto(String name, Pose2d blueStart, java.util.function.Supplier<Command> factory) {
    Command command() {
      return factory.get();
    }

    Pose2d start(boolean red) {
      return FieldGeometry.current().alliance(blueStart, red);
    }
  }

  default void connect(Drive drive, BooleanSupplier red) {}

  default List<Auto> autos() {
    return List.of();
  }

  default Pose2d target() {
    return null;
  }

  static AutoSource open(Drive drive, BooleanSupplier red) {
    try {
      var source =
          Class.forName("frc.robot.Paths")
              .asSubclass(AutoSource.class)
              .getDeclaredConstructor()
              .newInstance();
      source.connect(drive, red);
      return source;
    } catch (ReflectiveOperationException | RuntimeException | LinkageError e) {
      Notices.warning(
          "Planner", "PathPlanner is off. Hold and built-in drive remain available. " + e, true);
      return new AutoSource() {};
    }
  }
}
