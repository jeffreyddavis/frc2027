package frc.robot;

import frc.robot.Vision.Reason;
import java.util.*;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.*;
import org.wpilib.math.estimator.SwerveDrivePoseEstimator;
import org.wpilib.math.geometry.*;
import org.wpilib.math.kinematics.*;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.util.MathUtil;

final class Drive implements Mechanism, AutoCloseable {
  final RobotConfig config;
  final PoseSeeder seed = new PoseSeeder();
  private final DriveIO io;
  private final DriveInputsAutoLogged inputs = new DriveInputsAutoLogged();
  private final SwerveDriveKinematics k;
  private final SwerveDrivePoseEstimator estimator;
  final ContinuousHeading continuous;
  private boolean connected;
  private long drops, resetEvents;
  private Rotation2d gyro = Rotation2d.ZERO, integrated = Rotation2d.ZERO;
  private SwerveModulePosition[] positions = {
    new SwerveModulePosition(),
    new SwerveModulePosition(),
    new SwerveModulePosition(),
    new SwerveModulePosition()
  };
  private final double[] previousDistance = new double[4];
  private int previousMask, stopped;
  private final double[] transition = {Double.NaN, Double.NaN, Double.NaN, Double.NaN};

  private void protectSteering(double now) {
    if (config.id() != RobotConfig.Id.TEST) return;
    for (int i = 0; i < 4; i++) {
      int bit = 1 << i;
      boolean good = (inputs.absoluteValid & bit) != 0, blocked = (stopped & bit) != 0;
      if (good != blocked) transition[i] = Double.NaN;
      else if (Double.isNaN(transition[i])) transition[i] = now;
      else if (now - transition[i] >= LOSS_SECONDS) {
        stopped ^= bit;
        transition[i] = Double.NaN;
      }
      Notices.warning(
          "SteerEncoder" + i,
          "REV module stopped, check CANcoder " + DriveIORev.IDS[i].absolute(),
          (stopped & bit) != 0);
    }
    Logger.recordOutput("Drive/StoppedModules", stopped);
  }

  private final Translation2d[] locations;
  private static final double LOSS_SECONDS = .5;
  private double first = Double.POSITIVE_INFINITY, last = Double.NEGATIVE_INFINITY;
  private final double[] badSince = {
    Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN
  };
  private final FaultNames faults = new FaultNames();
  private ChassisVelocities request, driverField = new ChassisVelocities();
  private boolean field, driver;
  private double[] ff = new double[4];

  Drive(RobotConfig c, DriveIO io) {
    config = c;
    if (c.hasStart()) seed.manual();
    this.io = io;
    k = c.kinematics();
    locations = k.getModules();
    // The physical bound is independent of the driver's current speed limits.
    continuous =
        new ContinuousHeading(
            (c.competition() ? TunerConstants.MAX_MPS : RobotConfig.REV_PHYSICAL_MPS)
                / locations[0].getNorm());
    estimator = new SwerveDrivePoseEstimator(k, integrated, positions, c.startPose());
  }

  String incomplete() {
    return inputs.incomplete;
  }

  Pose2d simTruth() {
    return io instanceof DriveIOSim sim ? sim.truth : new Pose2d();
  }

  Pose2d pose() {
    return estimator.getEstimatedPosition();
  }

  Rotation2d heading() {
    return pose().getRotation();
  }

  Rotation2d gyro() {
    return gyro;
  }

  ChassisVelocities measured() {
    return k.toChassisVelocities(inputs.measured);
  }

  private final NavigableMap<Double, Double> spin = new TreeMap<>();

  double spinAt(double t) {
    var lo = spin.floorEntry(t);
    var hi = spin.ceilingEntry(t);
    if (lo == null) return hi == null ? Double.POSITIVE_INFINITY : hi.getValue();
    if (hi == null || hi.getKey().equals(lo.getKey())) return lo.getValue();
    return lo.getValue()
        + (hi.getValue() - lo.getValue()) * (t - lo.getKey()) / (hi.getKey() - lo.getKey());
  }

  double[] residual = {};
  long resets;

  void resetPose(Pose2d p) {
    resets++;
    estimator.resetPosition(integrated, positions, p);
    first = Double.POSITIVE_INFINITY;
    seed.clear();
  }

  void resetHeading(Rotation2d angle) {
    resetPose(new Pose2d(pose().getTranslation(), angle));
  }

  final Correction feedback = new Correction();
  String alignOutcome = "";
  double now;

  void track(Pose2d target) {
    Logger.recordOutput("Auto/TargetPose", target);
    Logger.recordOutput(
        "Auto/TranslationError", target.getTranslation().getDistance(pose().getTranslation()));
    Logger.recordOutput("Auto/HeadingError", target.getRotation().minus(heading()).getDegrees());
  }

  void read(double now) {
    this.now = now;
    feedback.limited = false;
    io.read(inputs, now);
    Logger.processInputs("Drive", inputs);
    protectSteering(now);
    spin.put(now, Math.abs(measured().omega));
    spin.headMap(now - 1.6).clear();
    // Phoenix reset evidence has loop granularity. Distrust the whole batch.
    boolean reset = inputs.phoenixReset || inputs.uptimeDropped;
    if (reset) {
      resetEvents++;
      continuous.resetDetected();
    }
    // The CTRE producer and scheduler are asynchronous. A single empty drain is normal.
    if (inputs.times.length == 0 && now - last > .100 + 1e-9) connection(false);
    for (int i = 0; i < inputs.times.length; i++) integrate(i, reset);
    Logger.recordOutput("Drive/Gyro/Connected", connected);
    Logger.recordOutput("Heading/PigeonDeg", gyro.getDegrees());
    Logger.recordOutput("Heading/ContinuousDeg", integrated.getDegrees());
    Logger.recordOutput("Heading/UsingWheelYaw", continuous.usingWheels());
    Logger.recordOutput("Heading/RejectedSteps", continuous.rejectedSteps());
    Logger.recordOutput("Heading/RecoveryStepDeg", continuous.lastRecoveryStepDeg());
    Logger.recordOutput("Heading/Reacquisitions", continuous.reacquisitions());
    Logger.recordOutput("Heading/SignalDrops", drops);
    Logger.recordOutput("Heading/PigeonResetEvents", resetEvents);
    Logger.recordOutput("Heading/UptimeValid", inputs.uptimeValid);
    Logger.recordOutput("Heading/PigeonUptimeSec", inputs.pigeonUptimeSec);
    Logger.recordOutput("Heading/PowerDataValid", inputs.powerDataValid);
    Logger.recordOutput("Heading/PigeonVolts", inputs.pigeonVolts);
    Logger.recordOutput("Heading/RioVolts", inputs.rioVolts);
    Logger.recordOutput("Heading/RioBrownout", inputs.rioBrownout);
    Logger.recordOutput("Heading/UndervoltageSticky", inputs.undervoltageSticky);
    Logger.recordOutput("Heading/BootEnabledSticky", inputs.bootEnabledSticky);
    boolean stale = now - last > .1;
    String[] names = {
      "Front left",
      "Front right",
      "Back left",
      "Back right",
      "Disconnected gyro, using kinematics as fallback",
      "Stale odometry"
    };
    int stable = 0;
    for (int i = 0; i < 6; i++) {
      boolean bad = stale || (i < 5 && (previousMask & (1 << i)) == 0);
      if (!bad) badSince[i] = Double.NaN;
      else if (Double.isNaN(badSince[i])) badSince[i] = now;
      boolean lost = bad && now - badSince[i] >= LOSS_SECONDS;
      if (!lost) stable |= 1 << i;
      Notices.warning(
          "Signal" + i,
          names[i] + (i < 4 ? " module signal unavailable, estimating travel" : ""),
          lost);
    }
    // A sustained gap with no samples also needs a fresh encoder and yaw baseline.
    previousMask &= stable;
    Logger.recordOutput("Drive/DebouncedValid", stable);
    Notices.warning(
        "Configuration",
        "Drive configuration incomplete " + inputs.incomplete,
        !inputs.incomplete.isBlank());
    Notices.warning(
        "Bus",
        inputs.fault.isEmpty() ? "Drive communications" : inputs.fault,
        !inputs.fault.isEmpty());
    for (int i = 0; i < inputs.phoenixFaultWords.length; i++) {
      var type =
          i == 0
              ? FaultNames.Device.PIGEON
              : !config.competition() || i % 3 == 0
                  ? FaultNames.Device.ENCODER
                  : FaultNames.Device.TALON;
      FaultNames.diagnostic("Word" + i, inputs.phoenixFaultWords[i], type);
    }
    faults.update("Drive", inputs.faults, now);
    Logger.recordOutput("Drive/MeasuredVelocity", measured());
    Logger.recordOutput("Drive/MeasuredRobot", measured());
    Logger.recordOutput("Drive/Gyro", gyro);
    Logger.recordOutput("Drive/OdometryYaw", integrated);
  }

  // Fit wheel displacement = (dx - yaw*y, dy + yaw*x) about the centroid of
  // valid modules. Supply virtual deltas for absent corners to the four-wheel estimator.
  private void inferMissing(SwerveModulePosition[] next, int usable) {
    int n = Integer.bitCount(usable);
    double cx = 0, cy = 0, mx = 0, my = 0;
    double[] x = new double[4], y = new double[4];
    for (int i = 0; i < 4; i++)
      if ((usable & (1 << i)) != 0) {
        double distance = next[i].distance - positions[i].distance;
        x[i] = distance * next[i].angle.getCos();
        y[i] = distance * next[i].angle.getSin();
        cx += locations[i].getX() / n;
        cy += locations[i].getY() / n;
        mx += x[i] / n;
        my += y[i] / n;
      }
    double numerator = 0, denominator = 0;
    for (int i = 0; i < 4; i++)
      if ((usable & (1 << i)) != 0) {
        double rx = locations[i].getX() - cx, ry = locations[i].getY() - cy;
        numerator += rx * (y[i] - my) - ry * (x[i] - mx);
        denominator += rx * rx + ry * ry;
      }
    double yaw = numerator / denominator;
    for (int i = 0; i < 4; i++)
      if ((usable & (1 << i)) == 0) {
        double dx = mx - yaw * (locations[i].getY() - cy),
            dy = my + yaw * (locations[i].getX() - cx);
        next[i] =
            new SwerveModulePosition(
                positions[i].distance + Math.hypot(dx, dy), new Rotation2d(Math.atan2(dy, dx)));
      }
  }

  long signalDrops() {
    return drops;
  }

  private void connection(boolean valid) {
    if (connected && !valid) drops++;
    connected = valid;
    if (!valid) continuous.invalidate();
  }

  private void integrate(int i, boolean reset) {
    double time = inputs.times[i];
    if (!Double.isFinite(time) || time <= last) {
      connection(false);
      return;
    }
    int mask = inputs.valid.length > i ? inputs.valid[i] : inputs.valid.length == 0 ? 31 : 0;
    var next = positions.clone();
    for (int j = 0; j < 4; j++) {
      int bit = 1 << j;
      if (4 * i + j >= inputs.positions.length) {
        mask &= ~bit;
        continue;
      }
      var p = inputs.positions[4 * i + j];
      if (!Double.isFinite(p.distance + p.angle.getRadians())) mask &= ~bit;
      if ((mask & bit) == 0) continue;
      double delta = p.distance - previousDistance[j];
      previousDistance[j] = p.distance;
      // The first good reading after a gap is a baseline. Estimated travel already covered the gap.
      if ((previousMask & bit) != 0)
        next[j] = new SwerveModulePosition(positions[j].distance + delta, p.angle);
    }
    int usable = mask & previousMask & 15;
    if (usable != 15 && Integer.bitCount(usable) >= 2) inferMissing(next, usable);
    if (i >= inputs.yaw.length
        || inputs.yaw[i] == null
        || !Double.isFinite(inputs.yaw[i].getRadians())) mask &= ~16;
    connection((mask & 16) != 0);
    if (connected) gyro = inputs.yaw[i];
    if (mask == 0) {
      previousMask = 0;
      return;
    }
    double wheelDelta =
        Integer.bitCount(usable) >= 2 ? k.toTwist2d(positions, next).dtheta : Double.NaN;
    integrated = continuous.update(time, connected && !reset ? gyro : null, wheelDelta);
    positions = next;
    previousMask = mask;
    estimator.updateWithTime(time, integrated, positions);
    last = time;
    first = Math.min(first, time);
  }

  boolean outsideGate(Vision.Measurement m) {
    return estimator.sampleAt(m.time()).map(h -> outsideGate(m, h)).orElse(false);
  }

  private boolean outsideGate(Vision.Measurement m, Pose2d history) {
    var c = config.vision();
    return m.pose().getTranslation().getDistance(history.getTranslation()) > c.visionGateMetres()
        || Double.isFinite(m.theta())
            && Math.abs(m.pose().getRotation().minus(history.getRotation()).getDegrees())
                > c.visionGateDegrees();
  }

  Reason addVision(Vision.Measurement m) {
    return addVision(m, false, false, true);
  }

  Reason addVision(Vision.Measurement m, boolean disabled, boolean trusted, boolean absolute) {
    return addVision(
        m,
        disabled,
        trusted,
        absolute,
        absolute && Double.isFinite(m.theta()) ? m.time() : Double.NEGATIVE_INFINITY);
  }

  Reason addVision(
      Vision.Measurement m,
      boolean disabled,
      boolean trusted,
      boolean absolute,
      double independentFixTime) {
    residual = new double[0];
    var c = config.vision();
    double t = m.time();
    if (!Double.isFinite(t)
        || !Double.isFinite(m.xy())
        || m.xy() <= 0
        || !(m.theta() > 0)
        || !Double.isFinite(
            m.pose().getX() + m.pose().getY() + m.pose().getRotation().getRadians()))
      return Reason.INVALID;
    if (t > last && Double.isFinite(last)) return Reason.OUTSIDE_HISTORY_NEW;
    if (t <= last && t < first) return Reason.OUTSIDE_HISTORY_OLD;
    if (!Double.isFinite(first)) return Reason.NO_HISTORY;
    if (t < last - c.visionExpiry()) return Reason.OUTSIDE_HISTORY_OLD;
    var h = estimator.sampleAt(t);
    if (h.isEmpty()) return Reason.NO_HISTORY;
    if (!Double.isFinite(m.theta())) {
      m =
          new Vision.Measurement(
              t, new Pose2d(m.pose().getTranslation(), h.get().getRotation()), m.xy(), m.theta());
      trusted = false;
    }
    boolean outlier = outsideGate(m, h.get());
    var offset =
        new Pose2d(
            m.pose().getTranslation().minus(h.get().getTranslation()),
            m.pose().getRotation().minus(h.get().getRotation()));
    residual = new double[] {offset.getX(), offset.getY(), offset.getRotation().getDegrees()};
    var error = new Vision.Measurement(t, offset, m.xy(), m.theta(), m.tagDistance());
    if (disabled && trusted && absolute) {
      boolean manual = seed.state == PoseSeeder.State.MANUAL;
      boolean initial = !manual && seed.state != PoseSeeder.State.VISION;
      boolean near = PoseSeeder.agree(offset, new Pose2d(), c.reseedMetres(), c.reseedDegrees());
      if (!initial && !manual && near) seed.fresh = true;
      var mean = seed.rescue(error, true, c);
      boolean still = Arrays.stream(inputs.measured).allMatch(w -> Math.abs(w.velocity) < .05);
      seed.observeWindow(now, mean != null, c);
      boolean eligible = still && seed.canRefine(now, c);
      boolean refine =
          eligible
              && !PoseSeeder.agree(
                  offset, new Pose2d(), config.refineMetres(), config.refineDegrees());
      if (mean != null) {
        boolean relocate =
            !PoseSeeder.agree(mean, new Pose2d(), c.reseedMetres(), c.reseedDegrees());
        boolean adjust =
            eligible
                && !PoseSeeder.agree(
                    mean, new Pose2d(), config.refineMetres(), config.refineDegrees());
        if (initial || relocate || adjust) {
          if (!initial && !relocate) seed.refined(now);
          correct(mean, t, true);
          return initial ? Reason.SEED : Reason.RESEED_DISABLED;
        }
      }
      if (manual && mean != null) {
        seed.vision(t);
        seed.fresh = true;
      }
      if (initial || !near || refine || manual && mean == null) return Reason.CHECKING_RELOCATION;
    } else if (!disabled && absolute && trusted && outlier) {
      if (Math.toDegrees(spinAt(t)) > c.reseedMaxDegPerSec()) return Reason.INNOVATION;
      var mean = seed.rescue(error, false, c);
      if (mean == null) return Reason.CHECKING_RELOCATION;
      correct(mean, t, false);
      return Reason.RESEED_ENABLED;
    }
    if (outlier) return Reason.INNOVATION;
    if (!disabled && trusted && absolute) seed.clear();
    if (absolute) seed.lastFix = Math.max(seed.lastFix, independentFixTime);
    estimator.addVisionMeasurement(m.pose(), t, VecBuilder.fill(m.xy(), m.xy(), m.theta()));
    return Reason.ACCEPTED;
  }

  private void correct(Pose2d offset, double time, boolean disabled) {
    resetPose(
        new Pose2d(
            pose().getTranslation().plus(offset.getTranslation()),
            heading().plus(offset.getRotation())));
    seed.resetFromVision(time);
    seed.fresh = disabled;
  }

  boolean testing;
  private Rotation2d point;

  void pointModules(Rotation2d angle) {
    robotRelative(new ChassisVelocities());
    point = angle;
  }

  void robotRelative(ChassisVelocities v) {
    point = null;
    request = v;
    field = false;
    driver = false;
    ff = new double[4];
  }

  void path(ChassisVelocities v, double[] volts) {
    robotRelative(v);
    ff = volts;
  }

  private double manualScale = 1;
  private boolean rawInput, red, xbox;

  static double xboxDeadband(RobotConfig config) {
    return config.competition() ? .10 : .08;
  }

  private ChassisVelocities previousInput = new ChassisVelocities();

  void manual(double x, double y, double turn, boolean red, double scale) {
    manual(x, y, turn, red, scale, false);
  }

  void manual(double x, double y, double turn, boolean red, double scale, boolean xbox) {
    this.xbox = xbox;
    if (!Double.isFinite(scale) || scale <= 0) {
      stop();
      return;
    }
    fieldRelative(new ChassisVelocities(x, y, turn));
    rawInput = true;
    this.red = red;
    manualScale = Math.min(scale, 1);
  }

  void fieldRelative(ChassisVelocities v) {
    manualScale = 1;
    rawInput = false;
    robotRelative(v);
    field = true;
    driver = true;
  }

  void stop() {
    feedback.clear();
    clearDriver();
    request = null;
    io.stop();
  }

  public Command idle() {
    return runRepeatedly(this::stop).named("Drive stopped");
  }

  private void clearDriver() {
    driverField = new ChassisVelocities();
    previousInput = new ChassisVelocities();
  }

  private static double slew(double prev, double goal, double step) {
    return prev + Math.clamp(goal - prev, -step, step);
  }

  private static double curve(double u) {
    return .35 * u + .65 * u * u * u;
  }

  private ChassisVelocities shapeManual(ChassisVelocities axes, double dt) {
    if (!config.competition()) {
      previousInput =
          new ChassisVelocities(
              slew(previousInput.vx, axes.vx, 3 * dt),
              slew(previousInput.vy, axes.vy, 3 * dt),
              slew(previousInput.omega, axes.omega, 5 * dt));
      axes = previousInput;
    }
    var v = shape(config, axes.vx, axes.vy, axes.omega, red, xbox);
    return new ChassisVelocities(v.vx * manualScale, v.vy * manualScale, v.omega * manualScale);
  }

  static ChassisVelocities shape(RobotConfig c, double x, double y, double twist, boolean red) {
    return shape(c, x, y, twist, red, false);
  }

  private static ChassisVelocities shape(
      RobotConfig c, double x, double y, double twist, boolean red, boolean xbox) {
    if (c.competition()) {
      double mag = Math.hypot(x, y),
          s = MathUtil.applyDeadband(Math.min(1, mag), .1),
          scale = mag == 0 ? 0 : s * s / mag;
      x *= scale;
      y *= scale;
      twist = MathUtil.applyDeadband(twist * .7, .1);
      twist *= Math.abs(twist);
    } else {
      double mag = Math.hypot(x, y);
      double scale =
          mag == 0
              ? 0
              : curve(MathUtil.applyDeadband(Math.min(1, mag), xbox ? xboxDeadband(c) : .025))
                  / mag;
      x *= scale;
      y *= scale;
      twist = curve(MathUtil.applyDeadband(twist, xbox ? xboxDeadband(c) : .02));
    }
    double sign = red ? -1 : 1;
    return new ChassisVelocities(x * c.speed() * sign, y * c.speed() * sign, twist * c.turn());
  }

  private static double ramp(RobotConfig c, double previous, double goal, double dt) {
    double rate =
        (goal - previous) * previous < 0 ? c.limits().braking() : c.limits().acceleration();
    return slew(previous, goal, rate * dt);
  }

  static ChassisVelocities limit(
      RobotConfig c, ChassisVelocities prev, ChassisVelocities goal, double dt) {
    double scale = 1 / Math.max(1, Math.hypot(goal.vx, goal.vy) / c.speed());
    if (!c.competition())
      return new ChassisVelocities(
          ramp(c, prev.vx, goal.vx * scale, dt),
          ramp(c, prev.vy, goal.vy * scale, dt),
          slew(
              prev.omega,
              Math.clamp(goal.omega, -c.turn(), c.turn()),
              c.limits().angularAcceleration() * dt));
    double dx = goal.vx * scale - prev.vx,
        dy = goal.vy * scale - prev.vy,
        delta = Math.hypot(dx, dy);
    double rate =
        dx * prev.vx + dy * prev.vy < 0 ? c.limits().braking() : c.limits().acceleration();
    double fraction = delta == 0 ? 1 : Math.min(1, rate * dt / delta);
    double omega = Math.clamp(goal.omega, -c.turn(), c.turn()),
        a = c.limits().angularAcceleration() * dt;
    return new ChassisVelocities(
        prev.vx + dx * fraction,
        prev.vy + dy * fraction,
        prev.omega + Math.clamp(omega - prev.omega, -a, a));
  }

  void commit(boolean enabled, double dt) {
    var requestedAngle = point;
    point = null;
    var goal = request;
    request = null;
    boolean valid =
        enabled
            && goal != null
            && Double.isFinite(goal.vx + goal.vy + goal.omega)
            && dt > 0
            && dt <= .1
            && Arrays.stream(ff).allMatch(Double::isFinite);
    if (!valid || !driver) clearDriver();
    else if (rawInput) goal = shapeManual(goal, dt);
    Logger.recordOutput("Pose/ResetCount", resets);
    Logger.recordOutput("Drive/Pose", pose());
    Logger.recordOutput("Drive/RequestedFieldRelative", goal != null && field);
    Logger.recordOutput("Drive/Requested", goal == null ? new ChassisVelocities() : goal);
    var raw = goal == null ? new ChassisVelocities() : goal;
    Logger.recordOutput("Drive/RequestedField", field ? raw : raw.toFieldRelative(heading()));
    Logger.recordOutput("Drive/RequestedRobot", field ? raw.toRobotRelative(heading()) : raw);
    if (!enabled || goal == null || driver) feedback.clear();
    var limited = new ChassisVelocities();
    var targets = new SwerveModuleVelocity[0];
    double[] volts = new double[4];
    if (!valid) io.stop();
    else {
      if (driver) {
        var v = limit(config, driverField, goal, dt);
        // Clamp on this cycle, even while braking from a higher slider setting.
        double factor = 1 / Math.max(1, Math.hypot(v.vx, v.vy) / (config.speed() * manualScale));
        double turn = config.turn() * manualScale;
        driverField =
            new ChassisVelocities(v.vx * factor, v.vy * factor, Math.clamp(v.omega, -turn, turn));
        goal = driverField;
      }
      limited = field ? goal.toRobotRelative(heading()) : goal;
      double ceiling = config.speed() * (driver ? manualScale : 1);
      if (testing) {
        double fraction = config.testSpeedFraction();
        ceiling *= fraction;
        double scale = Math.max(1, Math.hypot(limited.vx, limited.vy) / ceiling);
        double turn = config.turn() * fraction;
        limited =
            new ChassisVelocities(
                limited.vx / scale, limited.vy / scale, Math.clamp(limited.omega, -turn, turn));
      }
      targets =
          SwerveDriveKinematics.desaturateWheelVelocities(
              k.toWheelVelocities(limited.discretize(dt)), ceiling);
      for (int i = 0; i < 4; i++) {
        if (testing && requestedAngle != null) {
          targets[i] = new SwerveModuleVelocity(0, requestedAngle);
          continue;
        }
        var angle = inputs.measured[i].angle;
        var original = targets[i];
        targets[i] = original.optimize(angle).cosineScale(angle);
        volts[i] = ff[i] * original.angle.minus(angle).getCos();
      }
      io.write(targets, volts, stopped);
    }
    Logger.recordOutput("Drive/FeedforwardVolts", volts);
    Logger.recordOutput("Drive/Targets", targets);
    Logger.recordOutput("SwerveStates/SetpointsOptimized", targets);
    Logger.recordOutput("SwerveStates/Measured", inputs.measured);
    Logger.recordOutput("Speed/PeakCommandMps", peak(targets));
    Logger.recordOutput("Speed/PeakMeasuredMps", peak(inputs.measured));
    Logger.recordOutput("Heading/PoseResets", resets);
    Logger.recordOutput("Heading/EstimatedDeg", heading().getDegrees());
    Logger.recordOutput("Auto/CorrectionLimited", feedback.limited);
    Logger.recordOutput("Drive/Limited", limited);
  }

  private static double peak(SwerveModuleVelocity[] states) {
    double peak = 0;
    for (var state : states) peak = Math.max(peak, Math.abs(state.velocity));
    return peak;
  }

  public void close() {
    io.close();
  }
}
