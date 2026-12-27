package frc.robot;

import java.util.*;
import org.littletonrobotics.junction.*;
import org.wpilib.math.geometry.*;
import org.wpilib.networktables.*;

final class Vision implements AutoCloseable {
  record Measurement(double time, Pose2d pose, double xy, double theta, double tagDistance) {
    Measurement(double time, Pose2d pose, double xy, double theta) {
      this(time, pose, xy, theta, Double.POSITIVE_INFINITY);
    }
  }

  enum Reason {
    ACCEPTED,
    SEED,
    RESEED_DISABLED,
    RESEED_ENABLED,
    CHECKING_RELOCATION,
    INNOVATION,
    INVALID,
    OUTSIDE_HISTORY_OLD,
    OUTSIDE_HISTORY_NEW,
    NO_HISTORY,
    MT2_DISABLED,
    DUPLICATE,
    EXPIRED,
    FUTURE,
    FILTERED,
    PAIRED,
    RECONNECT
  }

  record Frame(
      String key,
      Measurement m,
      boolean absolute,
      boolean trusted,
      boolean capturedDisabled,
      double arrival,
      int tags,
      boolean mt2) {}

  record Parsed(Measurement m, Reason rejection) {}

  @AutoLog
  public static class CameraInputs {
    public boolean connected;
    public long heartbeatNanos;
    public long[] timestamps = {};
    public double[][] packets = {};
    public boolean[] secondary = {};
  }

  @AutoLog
  public static class VisionControls {
    public boolean calibrate;
  }

  static Optional<Measurement> decode(long stamp, double[] a, double now, double factor) {
    return decode(stamp, a, now, factor, .02, .04, false);
  }

  static Optional<Measurement> decode(
      long stamp,
      double[] a,
      double now,
      double factor,
      double linear,
      double angular,
      boolean mt2) {
    return Optional.ofNullable(
        parse(stamp, a, now, factor, linear, angular, mt2, VisionConfig.parse(new Properties())).m);
  }

  static Parsed parse(
      long stamp,
      double[] a,
      double now,
      double factor,
      double linear,
      double angular,
      boolean mt2,
      VisionConfig c) {
    if (stamp <= 0
        || a.length < 11
        || Arrays.stream(a).anyMatch(v -> !Double.isFinite(v))
        || a[6] < 0) return new Parsed(null, Reason.INVALID);
    // Local NT publication ns minus total capture + pipeline ms, exactly once.
    double t = Robot.seconds(stamp) - a[6] * .001;
    if (t < now - c.visionExpiry()) return new Parsed(null, Reason.EXPIRED);
    if (t > now + c.visionFuture()) return new Parsed(null, Reason.FUTURE);
    int tags = (int) a[7];
    if (tags != a[7] || tags < 0 || tags > 64 || a.length != 11 + 7 * tags)
      return new Parsed(null, Reason.INVALID);
    if (tags == 0
        || a[9] < .5
        || (tags == 1 && a[9] > 3)
        || Math.abs(a[2]) > .75
        || Math.abs(a[3]) > 30
        || Math.abs(a[4]) > 30) return new Parsed(null, Reason.FILTERED);
    for (int i = 11; i < a.length; i += 7)
      if (a[i] <= 0 || a[i + 6] < 0 || a[i + 6] > 1 || (tags == 1 && a[i + 6] > .3))
        return new Parsed(null, Reason.FILTERED);
    // The published span is available even though raw fiducials lack field coordinates.
    double spread = tags > 1 ? 1 + Math.clamp(1 - a[8], 0, 1) : 1;
    double scale = factor * a[9] * a[9] / tags * spread;
    if (!Double.isFinite(scale) || scale <= 0) return new Parsed(null, Reason.INVALID);
    return new Parsed(
        new Measurement(
            t,
            new Pose2d(a[0], a[1], Rotation2d.fromDegrees(a[5])),
            linear * scale,
            mt2
                ? Double.POSITIVE_INFINITY
                : angular * scale * (tags == 1 ? c.singleTagHeading() : 1),
            a[9]),
        null);
  }

  static Measurement weight(Measurement m, double spin, double age, VisionConfig c) {
    double gain = 1 + c.visionSpinGain() * Math.abs(spin) + c.visionAgeGain() * Math.max(0, age);
    return new Measurement(m.time, m.pose, m.xy * gain, m.theta * gain, m.tagDistance);
  }

  static final class PoseWatch {
    double since = Double.NaN;

    boolean missing(double now, boolean disabled, boolean connected, boolean pose) {
      if (!disabled || !connected) {
        since = Double.NaN;
        return false;
      }
      if (pose || Double.isNaN(since)) since = now;
      return now - since >= 10;
    }
  }

  private final class Camera implements AutoCloseable {
    final RobotConfig.Camera config;
    final CameraInputsAutoLogged in = new CameraInputsAutoLogged();
    final List<PubSub> resources = new ArrayList<>();
    DoubleArraySubscriber poses, orb;
    DoubleSubscriber heartbeat;
    DoubleArrayPublisher orientation;
    DoublePublisher pipeline, imu;
    final List<Set<Long>> seen = List.of(new HashSet<>(), new HashSet<>());
    final boolean simulated, virtual;
    final Random noise = new Random(7768);
    double next;

    <T extends PubSub> T own(T value) {
      resources.add(value);
      return value;
    }

    DoubleArraySubscriber subscribe(NetworkTable table, String key) {
      return own(
          table
              .getDoubleArrayTopic(key)
              .subscribe(
                  new double[0],
                  PubSubOption.SEND_ALL,
                  PubSubOption.KEEP_DUPLICATES,
                  PubSubOption.pollStorage(64)));
    }

    Camera(RobotConfig.Camera config, boolean replay, boolean sim) {
      this.config = config;
      virtual = sim;
      simulated = sim && !replay;
      if (replay || sim) return;
      var table = NetworkTableInstance.getDefault().getTable(config.name());
      if (config.mount().length != 0)
        own(table.getDoubleArrayTopic("camerapose_robotspace_set").publish()).set(config.mount());
      heartbeat = own(table.getDoubleTopic("hb").subscribe(0));
      // Both wpiblue arrays and the MegaTag2 heading use the same blue-wall frame.
      poses = subscribe(table, "botpose_wpiblue");
      if (config.mt2()) {
        orb = subscribe(table, "botpose_orb_wpiblue");
        orientation = own(table.getDoubleArrayTopic("robot_orientation_set").publish());
      }
      if (config.switchModes()) {
        pipeline = own(table.getDoubleTopic("pipeline").publish());
        imu = own(table.getDoubleTopic("imumode_set").publish());
      }
    }

    void simulate(double now, Pose2d truth) {
      in.connected = true;
      in.heartbeatNanos = Math.round(now * 1e9);
      in.timestamps = new long[0];
      in.packets = new double[0][];
      in.secondary = new boolean[0];
      if (now < next) return;
      next = now + .05;
      in.timestamps = new long[] {Math.round(now * 1e9)};
      in.secondary = new boolean[] {false};
      in.packets =
          new double[][] {
            {
              truth.getX() + noise.nextGaussian() * .005,
              truth.getY() + noise.nextGaussian() * .005,
              0,
              0,
              0,
              truth.getRotation().getDegrees() + noise.nextGaussian() * .1,
              0,
              2,
              1,
              1,
              1,
              1,
              0,
              0,
              0,
              1,
              1,
              .05,
              2,
              0,
              0,
              0,
              1,
              1,
              .05
            }
          };
    }

    void poll(Drive drive, double now, boolean disabled, boolean calibrate) {
      if (simulated) simulate(now, drive.simTruth());
      if (poses == null) return;
      if (orientation != null)
        orientation.set(
            new double[] {
              drive.heading().getDegrees(), Math.toDegrees(drive.measured().omega), 0, 0, 0, 0
            });
      if (pipeline != null) {
        boolean calibrationActive = testCalibration || disabled && calibrate;
        pipeline.set(
            calibrationActive
                ? config.calibrationPipeline()
                : disabled ? config.disabledPipeline() : config.enabledPipeline());
        imu.set(calibrationActive ? 1 : 0);
      }
      var a = poses.readQueue();
      var b = orb == null ? new TimestampedDoubleArray[0] : orb.readQueue();
      in.heartbeatNanos = heartbeat.getLastChange();
      long last = Math.max(in.heartbeatNanos, poses.getLastChange());
      in.connected = last > 0 && now - last * 1e-9 < .5;
      int n = a.length + b.length;
      in.timestamps = new long[n];
      in.packets = new double[n][];
      in.secondary = new boolean[n];
      for (int i = 0; i < n; i++) {
        boolean mt2 = i >= a.length;
        var f = mt2 ? b[i - a.length] : a[i];
        in.timestamps[i] = f.timestamp;
        in.packets[i] = f.value;
        in.secondary[i] = mt2;
      }
    }

    private final PoseWatch watch = new PoseWatch();

    double began = Double.NaN;
    boolean connectedBefore;

    void collect(double now, boolean disabled, Queue<Frame> pending) {
      String key = "Vision/" + config.name();
      Logger.processInputs(key, in);
      if (Double.isNaN(began)) began = now;
      boolean device = !virtual && config.mount().length == 0;
      Logger.recordOutput(key + "/MountSource", device ? "device" : "config");
      Notices.show(
          "MountSource-" + config.name(),
          config.name() + " uses device mount. Verify after moving.",
          device,
          org.wpilib.util.Alert.Level.LOW);
      Notices.warning(
          "Heartbeat-" + config.name(),
          config.name() + " missing heartbeat for 2 s",
          now - began >= 2
              && (in.heartbeatNanos <= 0 || now - Robot.seconds(in.heartbeatNanos) >= 2));
      if (in.connected != connectedBefore) {
        seen.forEach(Set::clear);
        recent.remove(key);
        used.remove(key);
        pending.removeIf(
            f -> {
              if (!f.key.equals(key)) return false;
              finish(f, Reason.RECONNECT, new double[0]);
              return true;
            });
        connectedBefore = in.connected;
      }
      boolean reported = false;
      for (int i = 0; i < in.timestamps.length; i++) {
        boolean mt2 = i < in.secondary.length && in.secondary[i];
        long stamp = in.timestamps[i];
        double[] a = in.packets[i];
        var parsed =
            parse(
                stamp,
                a,
                now,
                config.factor(),
                config.linear() * (mt2 ? config.mt2Linear() : 1),
                config.angular(),
                mt2,
                limits);
        var stamps = seen.get(mt2 ? 1 : 0);
        stamps.removeIf(
            s ->
                Robot.seconds(s) < now - limits.visionExpiry() - .1
                    || Robot.seconds(s) > now + limits.visionFuture() + 1);
        Reason r =
            !stamps.add(stamp)
                ? Reason.DUPLICATE
                : mt2 && disabled ? Reason.MT2_DISABLED : parsed.rejection;
        int tags = a.length > 7 ? (int) a[7] : 0;
        boolean trusted =
            r == null && !mt2 && (tags >= 2 || (disabled && a[9] < 2 && a[17] <= .15));
        var m = parsed.m;
        if (m == null)
          m =
              new Measurement(
                  a.length > 6 ? Robot.seconds(stamp) - a[6] * .001 : Double.NaN,
                  new Pose2d(),
                  Double.NaN,
                  Double.NaN);
        var frame = new Frame(key, m, true, trusted, disabled, now, tags, mt2);
        if (r != null) finish(frame, r, new double[0]);
        else {
          pending.add(frame);
          reported |= !mt2;
        }
      }
      Notices.warning(
          "NoPose-" + config.name(),
          config.name() + " connected but no valid disabled pose for 10 s. Check tags and pipeline",
          watch.missing(now, disabled, in.connected, reported));
    }

    public void close() {
      resources.forEach(PubSub::close);
    }
  }

  private final List<Camera> cameras = new ArrayList<>();
  private final Queue<Frame> pending =
      new PriorityQueue<>(Comparator.comparingDouble(f -> f.m.time()));
  private final Map<String, Measurement> recent = new HashMap<>();
  private final QuestSource quest;
  boolean testCalibration;
  private final BooleanEntry calibration;
  private final VisionControlsAutoLogged controls = new VisionControlsAutoLogged();

  private final VisionConfig limits;

  Vision(RobotConfig c, boolean replay) {
    limits = c.vision();
    for (var camera : c.cameras()) cameras.add(new Camera(camera, replay, false));
    if (c.simVision())
      cameras.add(
          new Camera(
              new RobotConfig.Camera("sim", 1, new double[0], .02, .04, 1, false, false, 0, 0, 0),
              replay,
              true));
    quest = c.quest() ? new QuestSource(c, replay) : null;
    calibration =
        replay
            ? null
            : NetworkTableInstance.getDefault()
                .getTable("Tunables")
                .getSubTable("Vision")
                .getBooleanTopic("CalibrateLimelights")
                .getEntry(false);
    if (calibration != null) calibration.setDefault(false);
  }

  boolean questConnected() {
    return quest != null && quest.connected();
  }

  int connected() {
    return (int) cameras.stream().filter(c -> c.in.connected).count();
  }

  void update(Drive drive, double now) {
    update(drive, now, false);
  }

  void update(Drive drive, double now, boolean disabled) {
    if (calibration != null) controls.calibrate = calibration.get();
    Logger.processInputs("Vision/Controls", controls);
    if (disabled != previousDisabled) {
      recent.clear();
      previousDisabled = disabled;
      drive.seed.clear();
    }
    for (Camera c : cameras) {
      c.poll(drive, now, disabled, controls.calibrate);
      c.collect(now, disabled, pending);
    }
    if (quest != null)
      quest.read(
          now,
          disabled,
          (m, absolute) ->
              queueQuest(new Frame("Quest", m, absolute, absolute, disabled, now, 0, false)));
    while (!pending.isEmpty()) {
      var first = pending.peek();
      if (first.m.time > now - limits.visionHold()) break;
      // Allow the other stream a full hold after arrival even on high-latency images.
      if (!disabled
          && pairedCamera(first.key)
          && now - first.arrival < limits.visionHold()
          && partner(first) == null) break;
      process(pending.remove(), drive, now, disabled);
    }
    pairs.forEach((key, pair) -> pair.report(key, now));
    if (quest != null) quest.align(drive, now, disabled);
    batches.forEach(
        (key, b) -> {
          Logger.recordOutput(key + "/Reasons", b.reasons.toArray(String[]::new));
          Logger.recordOutput(key + "/Frames", b.rows.toArray(double[][]::new));
          b.rows.clear();
          b.reasons.clear();
        });
  }

  private static final class Batch {
    final EnumMap<Reason, Long> counts = new EnumMap<>(Reason.class);
    final List<String> reasons = new ArrayList<>();
    final List<double[]> rows = new ArrayList<>();
  }

  private final Map<String, Batch> batches = new HashMap<>();

  long count(String key, Reason reason) {
    return batches.computeIfAbsent(key, k -> new Batch()).counts.getOrDefault(reason, 0L);
  }

  private int tags;
  private double acceptedAt = Double.NEGATIVE_INFINITY;

  int tags(double now) {
    return now - acceptedAt < .5 ? tags : 0;
  }

  private void finish(Frame f, Reason r, double[] residual) {
    String k = f.key;
    var m = f.m;
    var b = batches.computeIfAbsent(k, x -> new Batch());
    long n = b.counts.merge(r, 1L, Long::sum);
    Logger.recordOutput(k + "/Counts/" + r, n);
    Logger.recordOutput(k + "/Result", r.name());
    Logger.recordOutput(k + "/CaptureSeconds", m.time);
    Logger.recordOutput(k + "/ArrivalSeconds", f.arrival);
    Logger.recordOutput(k + "/AgeSeconds", f.arrival - m.time);
    Logger.recordOutput(k + "/Observation", m.pose);
    Logger.recordOutput(k + "/Residual", residual);
    Logger.recordOutput(k + "/StdDev", new double[] {m.xy, m.xy, m.theta});
    b.reasons.add(r.name());
    b.rows.add(
        new double[] {
          m.time,
          f.arrival,
          f.arrival - m.time,
          f.mt2 ? 2 : 1,
          f.tags,
          m.xy,
          m.theta,
          residual.length == 3 ? residual[0] : Double.NaN,
          residual.length == 3 ? residual[1] : Double.NaN,
          residual.length == 3 ? residual[2] : Double.NaN
        });
  }

  private boolean previousDisabled;
  private final Map<String, List<Frame>> used = new HashMap<>();

  boolean pairedCamera(String key) {
    return cameras.stream()
        .anyMatch(c -> c.config.mt2() && key.equals("Vision/" + c.config.name()));
  }

  boolean matches(Frame a, Frame b) {
    return a.key.equals(b.key)
        && a.mt2 != b.mt2
        && Math.abs(a.m.time - b.m.time) <= limits.mt2MatchSeconds();
  }

  Frame partner(Frame f) {
    return pending.stream()
        .filter(g -> matches(f, g))
        .min(Comparator.comparingDouble(g -> Math.abs(g.m.time - f.m.time)))
        .orElse(null);
  }

  private final Map<String, Disagreement> pairs = new HashMap<>();

  private boolean compare(Frame f, boolean disabled, double now) {
    double fixTime = Double.NEGATIVE_INFINITY;
    Frame source = f;
    boolean trust = f.trusted;
    for (var e : recent.entrySet()) {
      if (e.getKey().equals(f.key)) continue;
      var other = e.getValue();
      double dt = Math.abs(other.time - f.m.time);
      if (disabled && dt <= .15 && PoseSeeder.agree(other.pose, f.m.pose, .2, 5)) trust = true;
      if (dt <= .05) {
        String a = e.getKey().substring(7), b = f.key.substring(7);
        String name = a.compareTo(b) < 0 ? a + "-" + b : b + "-" + a;
        pairs.computeIfAbsent(name, x -> new Disagreement()).add(name, now, other.pose, f.m.pose);
      }
    }
    recent.put(f.key, f.m);
    return trust;
  }

  private void queueQuest(Frame f) {
    if (!Double.isFinite(f.m.time)) finish(f, Reason.INVALID, new double[0]);
    else if (f.m.time > f.arrival + limits.visionFuture()) finish(f, Reason.FUTURE, new double[0]);
    else pending.add(f);
  }

  private void process(Frame f, Drive drive, double now, boolean disabled) {
    if (f.m.time < now - limits.visionExpiry()) {
      finish(f, Reason.EXPIRED, new double[0]);
      return;
    }
    if (f.m.time > now + limits.visionFuture()) {
      finish(f, Reason.FUTURE, new double[0]);
      return;
    }
    if (disabled && f.mt2) {
      finish(f, Reason.MT2_DISABLED, new double[0]);
      return;
    }
    if (disabled && !f.capturedDisabled) {
      finish(f, Reason.FILTERED, new double[0]);
      return;
    }
    double fixTime = Double.NEGATIVE_INFINITY;
    Frame source = f;
    boolean trust = f.trusted;
    Measurement m = f.m;
    if (f.key.equals("Quest")) {
      if (!f.absolute && (disabled || !quest.afterPush(m.time))) {
        finish(f, Reason.FILTERED, new double[0]);
        return;
      }
      if (!f.absolute && !quest.aligned(drive))
        m = new Measurement(m.time, m.pose, m.xy * 5, m.theta * 5);
    } else {
      Frame other = null;
      if (!disabled && pairedCamera(f.key)) {
        var history = used.computeIfAbsent(f.key, x -> new ArrayList<>());
        history.removeIf(g -> g.m.time < now - limits.visionExpiry());
        if (history.stream().anyMatch(g -> matches(f, g))) {
          finish(f, Reason.PAIRED, new double[0]);
          return;
        }
        other = partner(f);
        history.add(f);
        if (other != null) {
          pending.remove(other);
        }
      }
      Frame primary = f.mt2 ? other : f, secondary = f.mt2 ? f : other;
      trust = primary != null && compare(primary, disabled, now) && (disabled || primary.tags >= 2);
      if (primary != null) {
        m = primary.m;
        fixTime = primary.m.time;
      }
      if (secondary != null
          && (primary == null
              || Math.toDegrees(drive.spinAt(m.time)) <= limits.reseedMaxDegPerSec())) {
        var orb = secondary.m;
        // Never pass orbital yaw into even the SE(2) innovation. Use MT1 yaw or historical yaw in
        // Drive.
        m =
            primary == null
                ? orb
                : new Measurement(
                    orb.time,
                    new Pose2d(orb.pose.getTranslation(), primary.m.pose.getRotation()),
                    orb.xy,
                    primary.m.theta);
        // When both estimates fail the gate, only independent MT1 can supply recovery evidence.
        if (trust && drive.outsideGate(m) && drive.outsideGate(primary.m)) m = primary.m;
        else trust = false;
      }
      if (other != null) {
        // Charge the fusion to the stream supplying translation, preserving its capture and
        // arrival.
        source = m == primary.m ? primary : secondary;
        finish(source == f ? other : f, Reason.PAIRED, new double[0]);
      }
      m = weight(m, drive.spinAt(m.time), now - m.time, limits);
    }
    var result = drive.addVision(m, disabled, trust, f.absolute, fixTime);
    if (!source.key.equals("Quest")
        && (result == Reason.ACCEPTED
            || result == Reason.SEED
            || result == Reason.RESEED_DISABLED
            || result == Reason.RESEED_ENABLED)) {
      tags = source.tags;
      acceptedAt = now;
    }
    finish(
        new Frame(
            source.key,
            m,
            source.absolute,
            trust,
            source.capturedDisabled,
            source.arrival,
            source.tags,
            source.mt2),
        result,
        drive.residual);
  }

  public void close() {
    cameras.forEach(Camera::close);
    if (calibration != null) calibration.close();
  }
}
