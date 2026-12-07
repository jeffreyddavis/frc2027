package frc.robot;

import com.pathplanner.lib.command3.*;
import com.pathplanner.lib.config.ModuleConfig;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.path.*;
import com.pathplanner.lib.path2.*;
import com.pathplanner.lib.util.*;
import java.io.*;
import java.nio.file.*;
import java.util.*;
import java.util.function.BooleanSupplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.math.geometry.*;
import org.wpilib.math.system.DCMotor;
import org.wpilib.system.Filesystem;

final class Paths {
  static final String RELATIVE = "Checkout 0.5 m (relative)";

  record Auto(String name, Pose2d blueStart, Command command) {
    Pose2d start(boolean red) {
      return red ? FlippingUtil.flipFieldPose(blueStart) : blueStart;
    }
  }

  static DCMotor motor(RobotConfig c) {
    return c.competition() ? DCMotor.getKrakenX60Foc(1) : DCMotor.getNEO(1);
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
      module = new ModuleConfig(.3191858136 / (2 * Math.PI), 4.4196, 1.2, motor(c), 6.75, 40, 1);
    }
    return new com.pathplanner.lib.config.RobotConfig(
        mass, moi, module, c.kinematics().getModules());
  }

  static void registerNamedCommands() {
    // Example after adding a mechanism: NamedCommands.registerCommand("Acquire", intake.acquire());
  }

  static void configure(Drive drive, BooleanSupplier red) {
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
          drive.path(v, Arrays.stream(ff.torqueCurrentsAmps()).map(i -> i * resistance).toArray());
        },
        new PPHolonomicDriveController(new PIDConstants(5, 0, 0), new PIDConstants(5, 0, 0)),
        model(drive.config),
        red,
        drive);
    PathPlannerLogging.setLogActivePathCallback(
        path -> Logger.recordOutput("Auto/Trajectory", path.toArray(Pose2d[]::new)));
    GraphController.guard = (target, v) -> drive.seed.correction(drive, target, v);
    GraphController.logTarget = pose -> Logger.recordOutput("Auto/TargetPose", pose);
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
    return new Auto(name, start, auto);
  }

  static List<Auto> discover() {
    List<Auto> autos = new ArrayList<>();
    var dir = root().resolve("autos");
    try (var files = Files.walk(dir)) {
      for (var file : files.filter(f -> f.toString().endsWith(".auto")).sorted().toList()) {
        String name =
            dir.relativize(file).toString().replace('\\', '/').replaceFirst("\\.auto$", "");
        try {
          if (name.equals("00 Hold") || name.equals(RELATIVE))
            throw new IllegalArgumentException("Reserved OpMode name");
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

  static PathPlannerPath checkout(Pose2d start) {
    var end = start.transformBy(new Transform2d(.5, 0, Rotation2d.ZERO));
    var path =
        new PathPlannerPath(
            PathPlannerPath.waypointsFromPoses(start, end),
            new PathConstraints(.5, .75, 1, 2),
            new IdealStartingState(0, start.getRotation()),
            new GoalEndState(0, start.getRotation()));
    path.preventFlipping = true;
    return path;
  }

  static Command follow(PathPlannerPath path) {
    return AutoBuilder.followPath(path);
  }
}
