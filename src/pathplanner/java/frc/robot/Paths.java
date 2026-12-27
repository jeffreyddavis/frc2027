package frc.robot;

import com.pathplanner.lib.command3.*;
import com.pathplanner.lib.config.ModuleConfig;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.path2.*;
import com.pathplanner.lib.util.*;
import frc.robot.field.FieldGeometry;
import java.io.*;
import java.nio.file.*;
import java.util.*;
import java.util.function.BooleanSupplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.math.geometry.*;
import org.wpilib.math.system.DCMotor;
import org.wpilib.system.Filesystem;

final class Paths implements AutoSource {
  private Pose2d target;

  public Pose2d target() {
    return target;
  }

  public List<Auto> autos() {
    return discover();
  }

  public void connect(Drive drive, BooleanSupplier red) {
    configure(drive, red);
    GraphController.logTarget =
        p -> {
          target = p;
          drive.track(p);
        };
  }

  static DCMotor motor(RobotConfig c) {
    return c.competition() ? DCMotor.getKrakenX60Foc(1) : DCMotor.getNeo(1);
  }

  static com.pathplanner.lib.config.RobotConfig model(RobotConfig c) {
    ModuleConfig module;
    double mass, moi;
    if (c.competition()) {
      var m = TunerConstants.FrontLeft;
      mass = 74.088;
      moi = 6.883;
      module =
          new ModuleConfig(
              m.WheelRadius,
              m.SpeedAt12Volts,
              1.2,
              motor(c),
              m.DriveMotorGearRatio,
              m.SlipCurrent,
              1);
    } else {
      // TODO measure TEST mass, MOI and traction. Verify the stored SPARK current limit.
      // Planning assumptions only. These do not configure motor controllers.
      mass = 74.088;
      moi = 6.883;
      module =
          new ModuleConfig(
              .3191858136 / (2 * Math.PI),
              RobotConfig.REV_PHYSICAL_MPS,
              1.2,
              motor(c),
              6.75,
              40,
              1);
    }
    return new com.pathplanner.lib.config.RobotConfig(
        mass, moi, module, c.kinematics().getModules());
  }

  static void registerNamedCommands() {
    // NamedCommands.registerCommand("Align", Align.toPose(drive, targetSupplier,
    // drive.config.align()));
    // Example after adding a mechanism: NamedCommands.registerCommand("Acquire", intake.acquire());
  }

  static void configure(Drive drive, BooleanSupplier red) {
    var field = FieldGeometry.current();
    FlippingUtil.fieldSizeX = field.length();
    FlippingUtil.fieldSizeY = field.width();
    FlippingUtil.symmetryType =
        switch (field.symmetry()) {
          case ROTATIONAL -> FlippingUtil.FieldSymmetry.kRotational;
          case MIRRORED -> FlippingUtil.FieldSymmetry.kMirrored;
        };
    registerNamedCommands();
    double resistance = motor(drive.config).R;
    AutoBuilder.configure(
        drive::pose,
        ignored ->
            Logger.recordOutput("Auto/Reset", "PathPlanner tried to reset odometry; ignored"),
        drive::measured,
        (v, ff) -> {
          Logger.recordOutput("Auto/TorqueCurrent", ff.torqueCurrentsAmps());
          // Only add torque voltage. Existing velocity loops already supply back EMF.
          drive.path(
              v,
              Arrays.stream(ff.torqueCurrentsAmps())
                  .map(i -> i * resistance * drive.config.pathFeedforwardScale())
                  .toArray());
        },
        new PPHolonomicDriveController(new PIDConstants(5, 0, 0), new PIDConstants(5, 0, 0)),
        model(drive.config),
        red,
        drive);
    PathPlannerLogging.setLogActivePathCallback(
        path -> Logger.recordOutput("Auto/Trajectory", path.toArray(Pose2d[]::new)));
    // The replacement controller sets fieldSpeeds to zero. This hook sees only feedback.
    // GraphFollower generates the wheel setpoint and torque feedforward afterwards.
    GraphController.guard =
        (target, v, waypoint) -> {
          var bounded = drive.seed.correction(drive, target, v);
          return drive
              .feedback
              .apply(
                  drive.config,
                  drive.now,
                  bounded.toFieldRelative(drive.heading()),
                  0,
                  0,
                  waypoint.maxAngularAccelerationRadPerSecSq(),
                  GraphController.PERIOD_SECONDS)
              .toRobotRelative(drive.heading());
        };
    GraphController.logTarget = drive::track;
    PathPlannerLogging.setLogTargetPoseCallback(pose -> Logger.recordOutput("Auto/Waypoint", pose));
  }

  static Path root() {
    return Filesystem.getDeployDirectory().toPath().resolve("pathplanner");
  }

  static Auto load(String name) throws Exception {
    // Validate references directly. PathPlannerAuto catches some load failures and returns an empty
    // command.
    var graph = AutoGraph.fromFile(name);
    if (graph.getStartNode() == null) throw new IllegalArgumentException("No start node");
    for (String path : graph.getPathNames())
      if (PathGraph.fromPathFile(path).getStartNode() == null)
        throw new IllegalArgumentException("Empty path " + path);
    var auto = new PathPlannerAuto(name);
    Pose2d start = Objects.requireNonNull(auto.getStartingPose(), "Auto failed to load");
    if (!Double.isFinite(start.getX() + start.getY() + start.getRotation().getRadians()))
      throw new IllegalArgumentException("Invalid start");
    return new Auto(
        name,
        start,
        () -> {
          var fresh = new PathPlannerAuto(name);
          if (!start.equals(fresh.getStartingPose()))
            throw new IllegalStateException(
                "Auto changed or failed to load. Restart to refresh selection.");
          return fresh;
        });
  }

  static List<Auto> discover() {
    return discover(root().resolve("autos"));
  }

  static List<Auto> discover(Path dir) {
    List<Auto> autos = new ArrayList<>();
    try (var files = Files.walk(dir)) {
      for (var file : files.filter(f -> f.toString().endsWith(".auto")).sorted().toList()) {
        String name =
            dir.relativize(file).toString().replace('\\', '/').replaceFirst("\\.auto$", "");
        try {
          if (name.equals("00 Hold")
              || name.equals(RELATIVE)
              || name.equals(Align.DEMO)
              || name.equals(TestControls.MODE)
              || name.equals("Drive")) throw new IllegalArgumentException("Reserved OpMode name");
          autos.add(load(name));
        } catch (Exception | LinkageError e) {
          Notices.warning(
              "Auto" + Integer.toHexString(name.hashCode()), "Skipping " + name + " " + e, true);
        }
      }
    } catch (IOException | UncheckedIOException e) {
      Notices.warning("AutoFiles", "Cannot list autos " + e, true);
    }
    return autos;
  }
}
