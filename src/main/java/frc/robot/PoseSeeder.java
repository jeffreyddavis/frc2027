package frc.robot;

import org.littletonrobotics.junction.Logger;
import org.wpilib.math.geometry.*;
import org.wpilib.util.Alert;

/** Only trusted absolute observations may initialize or rescue localization. */
final class PoseSeeder {
  enum State {
    UNSEEDED,
    MANUAL,
    VISION,
    AUTO_FALLBACK
  }

  boolean manualFresh;

  void manual() {
    state = State.MANUAL;
    manualFresh = true;
    fresh = false;
    lastFix = Double.NEGATIVE_INFINITY;
    clear();
    teleopUnseeded = false;
  }

  boolean fresh;

  void clearFreshVision() {
    fresh = false;
    clear();
  }

  State state = State.UNSEEDED;
  double lastFix = Double.NEGATIVE_INFINITY;
  private final java.util.ArrayDeque<Vision.Measurement> window = new java.util.ArrayDeque<>();
  private int reseeds;
  private boolean teleopUnseeded;

  static boolean agree(Pose2d a, Pose2d b, double metres, double degrees) {
    var delta = a.minus(b);
    return delta.getTranslation().getNorm() <= metres
        && Math.abs(delta.getRotation().getDegrees()) <= degrees;
  }

  void clear() {
    window.clear();
  }

  // Field-axis capture errors remove odometry travel between observations.
  // Keep distinct timestamps and require pairwise agreement, including across +/-180.
  Pose2d rescue(Vision.Measurement m, boolean disabled, VisionConfig c) {
    if (window.stream().anyMatch(f -> f.time() == m.time())) return null;
    if (!window.isEmpty() && m.time() < window.getLast().time()) return null;
    while (!window.isEmpty()
        && (m.time() - window.getFirst().time() > (disabled ? .5 : 1)
            || window.stream()
                .anyMatch(f -> !agree(f.pose(), m.pose(), c.reseedMetres(), c.reseedDegrees()))))
      window.removeFirst();
    window.add(m);
    if (disabled && window.size() > c.reseedFrames()) window.removeFirst();
    if (window.size() < c.reseedFrames()
        || (!disabled && m.time() - window.getFirst().time() < .3 - 1e-9)) return null;
    double x = 0, y = 0, sin = 0, cos = 0;
    for (var f : window) {
      var p = f.pose();
      x += p.getX();
      y += p.getY();
      sin += p.getRotation().getSin();
      cos += p.getRotation().getCos();
    }
    return new Pose2d(x / window.size(), y / window.size(), new Rotation2d(Math.atan2(sin, cos)));
  }

  void resetFromVision(double time) {
    Logger.recordOutput("Pose/VisionReseeds", ++reseeds);
    Logger.recordOutput("Pose/LastReseedSeconds", time);
    vision(time);
  }

  void vision(double time) {
    lastFix = time;
    state = State.VISION;
    manualFresh = false;
    clear();
    teleopUnseeded = false;
  }

  boolean limited, held;

  boolean outside(Drive d, Pose2d target) {
    var c = d.config.placement();
    return !agree(d.pose(), target, c.metres(), c.degrees());
  }

  org.wpilib.math.kinematics.ChassisVelocities correction(
      Drive d, Pose2d target, org.wpilib.math.kinematics.ChassisVelocities v) {
    if (target != null && !outside(d, target)) limited = false;

    if (!limited) return v;
    var c = d.config.placement();
    double scale = 1 / Math.max(1, Math.hypot(v.vx, v.vy) / c.speed());
    return new org.wpilib.math.kinematics.ChassisVelocities(
        v.vx * scale, v.vy * scale, Math.clamp(v.omega, -c.omega(), c.omega()));
  }

  boolean autoStart(Drive drive, Pose2d start) {
    boolean keep = fresh || manualFresh;
    manualFresh = false;
    clearFreshVision();
    limited = false;
    held = false;
    if (start == null) return true;
    Logger.recordOutput(
        "Pose/DistanceAtAutoStart",
        drive.pose().getTranslation().getDistance(start.getTranslation()));
    if (!keep) {
      drive.resetPose(start);
      state = State.AUTO_FALLBACK;
      clear();
    }
    // With no absolute fix the selected start is our only placement estimate.
    boolean bad = outside(drive, start);
    held = bad && drive.config.placement().hold();
    limited = bad && !held;
    Logger.recordOutput("Pose/StartOutsideTolerance", bad);

    Notices.warning(
        "AutoStart",
        held ? "Placement error, holding" : "Placement error, limiting correction",
        bad);
    return !held;
  }

  void teleop() {
    manualFresh = false;
    clearFreshVision();
    teleopUnseeded = state == State.UNSEEDED;
  }

  void report(Drive drive, double now, int cameras, Pose2d start, boolean disabled) {
    if (disabled) {
      limited = false;
      held = false;
      teleopUnseeded = false;
      Notices.warning("AutoStart", "Check starting position", false);
    }
    Logger.recordOutput("Pose/CorrectionLimited", limited);
    Logger.recordOutput("Pose/AutoHeld", held);
    Logger.recordOutput(
        "Pose/DistanceToAutoStart",
        start == null ? -1 : drive.pose().getTranslation().getDistance(start.getTranslation()));
    Logger.recordOutput(
        "Pose/HeadingErrorDegrees",
        start == null ? 0 : drive.heading().minus(start.getRotation()).getDegrees());
    Notices.warning(
        "Placement",
        "Check selected auto placement and heading",
        disabled && start != null && outside(drive, start));
    Logger.recordOutput("Pose/FreshVision", fresh);
    Logger.recordOutput("Pose/SeedState", state.name());
    Logger.recordOutput(
        "Pose/LastFixAge", Double.isFinite(lastFix) ? Math.max(0, now - lastFix) : -1);
    Logger.recordOutput("Pose/CameraCount", cameras);
    Logger.recordOutput("Pose/HasAutoStart", start != null);
    Logger.recordOutput(
        "Pose/ErrorToAutoStart",
        start == null
            ? new double[0]
            : new double[] {
              drive.pose().getX() - start.getX(),
              drive.pose().getY() - start.getY(),
              drive.heading().minus(start.getRotation()).getDegrees()
            });
    Notices.show("Seed", "Pose " + state + " / cameras " + cameras, disabled, Alert.Level.LOW);
    Notices.show(
        "Unseeded",
        "Teleop started without a field pose",
        teleopUnseeded,
        drive.config.hasCameras() ? Alert.Level.MEDIUM : Alert.Level.LOW);
  }
}
