package frc.robot;

import java.util.*;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.*;
import org.wpilib.math.geometry.*;
import org.wpilib.math.kinematics.ChassisVelocities;

/** Tune on the practice floor. All timing comes from the same logged loop as Drive.read. */
final class Align implements Command {
  enum Outcome {
    SUCCESS,
    TIMEOUT,
    INTERRUPTED,
    NO_LOCALIZATION
  }

  static final String DEMO = "Checkout align 0.5 m";
  private final Drive d;
  private final Supplier<Pose2d> target;
  private final AlignConfig c;
  private Outcome outcome;
  private double start, since;

  private Align(Drive d, Supplier<Pose2d> target, AlignConfig c) {
    this.d = d;
    this.target = target;
    this.c = c;
  }

  static Align toPose(Drive drive, Supplier<Pose2d> target, AlignConfig c) {
    return new Align(drive, target, c);
  }

  Optional<Outcome> outcome() {
    return Optional.ofNullable(outcome);
  }

  public String name() {
    return "Align to pose";
  }

  public Set<Mechanism> requirements() {
    return Set.of(d);
  }

  private void publish() {
    d.alignOutcome = outcome == null ? "RUNNING" : outcome.name();
    Logger.recordOutput("Align/Outcome", d.alignOutcome);
  }

  void begin() {
    start = d.now;
    since = Double.NaN;
    outcome = null;
    d.feedback.clear();
    publish();
  }

  boolean step() {
    var goal = target.get();
    var diff = goal.getTranslation().minus(d.pose().getTranslation());
    double metres = diff.getNorm(), angle = goal.getRotation().minus(d.heading()).getRadians();
    var measured = d.measured();
    double elapsed = d.now - start;
    boolean odometryOnly = !d.config.hasCameras();
    boolean localized =
        odometryOnly
            || (d.seed.state != PoseSeeder.State.UNSEEDED
                && d.now - d.seed.lastFix <= c.alignMaxFixAge());
    boolean inside =
        localized
            && metres < c.toleranceMetres()
            && Math.abs(Math.toDegrees(angle)) < c.toleranceDegrees()
            && Math.hypot(measured.vx, measured.vy) < c.settleMps()
            && Math.abs(Math.toDegrees(measured.omega)) < c.settleDegPerSec();
    if (!inside) since = Double.NaN;
    else if (Double.isNaN(since)) since = d.now;
    boolean settled = inside && d.now - since >= c.settleSeconds();
    Logger.recordOutput("Align/Target", goal);
    Logger.recordOutput("Align/TranslationError", metres);
    Logger.recordOutput("Align/HeadingError", Math.toDegrees(angle));
    Logger.recordOutput("Align/Settled", settled);
    Logger.recordOutput("Align/Elapsed", elapsed);
    Logger.recordOutput("Align/OdometryOnly", odometryOnly);
    if (elapsed >= c.alignTimeout())
      outcome = localized ? Outcome.TIMEOUT : Outcome.NO_LOCALIZATION;
    else if (settled) outcome = Outcome.SUCCESS;
    if (outcome != null) {
      d.stop();
      publish();
      return true;
    }
    double gain = Math.min(c.alignTranslationP(), c.alignMaxMps() / Math.max(metres, 1e-12));
    double turn = Math.toRadians(c.alignMaxDegPerSec());
    var v =
        new ChassisVelocities(
            diff.getX() * gain,
            diff.getY() * gain,
            Math.clamp(angle * c.alignHeadingP(), -turn, turn));
    d.robotRelative(d.feedback.apply(d.config, d.now, v).toRobotRelative(d.heading()));
    return false;
  }

  public void run(Coroutine co) {
    begin();
    while (!step()) co.yield();
    co.yield();
  }

  public void onCancel() {
    outcome = Outcome.INTERRUPTED;
    publish();
    d.stop();
  }

  public void onExit() {
    d.stop();
  }

  static Command thenIfAligned(Align align, Command next) {
    return Command.noRequirements(
            co -> {
              if (co.await(align).successful() && align.outcome == Outcome.SUCCESS) co.await(next);
            })
        .named("Gate on alignment");
  }

  static Command demo(Drive d) {
    return Command.noRequirements(
            co -> {
              var start = d.pose();
              var goal =
                  new Pose2d(
                      Checkout.end(start).getTranslation(),
                      start.getRotation().plus(Rotation2d.fromDegrees(90)));
              if (co.await(Checkout.follow(d)).successful())
                co.await(toPose(d, () -> goal, d.config.align()));
              co.await(d.idle());
            })
        .named(DEMO);
  }
}
