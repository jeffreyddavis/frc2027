package frc.robot;

import static org.wpilib.driverstation.DriverStationDisplay.*;

import java.util.*;
import org.littletonrobotics.junction.*;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.geometry.Pose2d;

final class Dashboard {
  @AutoLog
  public static class DashboardInputs {
    public String selectedAuto = "", match = "";
  }

  private final Readiness.MatchProgress progress = new Readiness.MatchProgress();
  final DashboardInputsAutoLogged in = new DashboardInputsAutoLogged();
  final Map<String, AutoSource.Auto> autos = new HashMap<>();

  Pose2d read(String live, boolean replay, boolean red) {
    if (!replay) {
      in.selectedAuto = live;
      in.match =
          RobotState.isFMSAttached()
              ? MatchState.getEventName()
                  + "/"
                  + MatchState.getMatchType()
                  + "/"
                  + MatchState.getMatchNumber()
                  + "/"
                  + MatchState.getReplayNumber()
              : "";
    }
    Logger.processInputs("Selection", in);
    var auto = autos.get(in.selectedAuto);
    return auto == null ? null : auto.start(red);
  }

  static void failure(String message, boolean replay) {
    Logger.recordOutput("Dashboard/Ready", false);
    Logger.recordOutput("Dashboard/Level", "NOT_READY");
    Logger.recordOutput("Dashboard/Reason", message);
    if (!replay) {
      addData("READY", "\033[31mNOT_READY");
      addData("DRIVE", message);
      updateLines();
    }
  }

  void report(
      Drive d,
      Vision vision,
      Pose2d start,
      boolean known,
      boolean red,
      boolean disabled,
      boolean replay,
      boolean fms) {
    String name = in.selectedAuto;
    var seed = d.seed;
    int count = vision.connected();
    double age = Double.isFinite(seed.lastFix) ? Math.max(0, d.now - seed.lastFix) : -1;
    var e = Readiness.Placement.of(d.pose(), start, red);
    var r =
        Readiness.evaluate(
            new Readiness.Inputs(
                name,
                known,
                progress.requiresAuto(fms, in.match, !disabled && RobotState.isAutonomousEnabled()),
                d.incomplete(),
                d.config.hasCameras(),
                seed.state,
                seed.fresh || seed.manualFresh,
                age,
                e,
                d.config.ready()));
    seed.report(d, age, count, e, disabled);
    Logger.recordOutput("Pose/SelectedAuto", name);
    Logger.recordOutput("Dashboard/SelectedAuto", name);
    Logger.recordOutput("Dashboard/Ready", r.level() == Readiness.Level.READY);
    Logger.recordOutput("Dashboard/Level", r.level().name());
    Logger.recordOutput("Dashboard/Reason", r.reason());
    Logger.recordOutput("Dashboard/SeedState", seed.state.name());
    Logger.recordOutput("Dashboard/FixAgeSec", age);
    Logger.recordOutput("Dashboard/TagCount", vision.tags(d.now));
    Logger.recordOutput("Dashboard/CameraCount", count);
    Logger.recordOutput("Dashboard/ErrorToStartMeters", e.metres());
    Logger.recordOutput("Dashboard/HeadingErrorDeg", e.degrees());
    Logger.recordOutput("Dashboard/MoveForwardMeters", e.forward());
    Logger.recordOutput("Dashboard/MoveLeftMeters", e.left());
    Logger.recordOutput("Dashboard/RobotPose", d.pose());
    Pose2d[] starts = start == null ? new Pose2d[0] : new Pose2d[] {start};
    Logger.recordOutput("Dashboard/AutoStartPose", starts);
    // These are blue-wall Pose2d topics for Elastic (wall_blue), not a WPILib Field2d.
    Logger.recordOutput("Dashboard/Field/Robot", d.pose());
    Logger.recordOutput("Dashboard/Field/Start", starts);
    String alliance = !known ? "UNKNOWN" : red ? "RED" : "BLUE";
    Logger.recordOutput("Dashboard/Alliance", alliance);
    Logger.recordOutput("Dashboard/Quest", vision.questConnected());
    if (replay) return;
    if (disabled) {
      addData("AUTO", name.isEmpty() ? "none" : name + (start == null ? " - no start pose" : ""));
      String color =
          switch (r.level()) {
            case TELEOP -> "";
            case READY -> "\033[32m";
            case CHECK -> "\033[33m";
            case NOT_READY -> "\033[31m";
          };
      addData("READY", color + r.level() + " " + r.reason());
      addData(
          "POSE",
          String.format(
              Locale.ROOT,
              "%s fix %s tags %d cameras %d Quest %s",
              seed.state,
              age < 0 ? "--" : String.format(Locale.ROOT, "%.2fs", age),
              vision.tags(d.now),
              count,
              vision.questConnected() ? "yes" : "no"));
      addData(
          "ERROR",
          start == null
              ? "--"
              : String.format(Locale.ROOT, "%.2f m, %+.1f deg", e.metres(), e.degrees()));
      addData(
          "MOVE",
          start == null || !known
              ? "--"
              : String.format(Locale.ROOT, "forward %+.2f m, left %+.2f m", e.forward(), e.left()));
      addData("ALLIANCE", alliance);
      addData("DRIVE", d.incomplete().isBlank() ? "OK" : d.incomplete());
    } else {
      addData("MODE", name.isEmpty() ? "none" : name);
      addData("POSE", seed.state.name());
      addData("WARNINGS", Notices.warnings());
      if (!d.alignOutcome.isEmpty()) addData("ALIGN", d.alignOutcome);
    }
    updateLines();
  }
}
