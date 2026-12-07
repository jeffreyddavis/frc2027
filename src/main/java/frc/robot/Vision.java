package frc.robot;

import java.util.*;
import org.littletonrobotics.junction.*;
import org.wpilib.math.geometry.*;
import org.wpilib.networktables.*;

final class Vision implements AutoCloseable {
  record Measurement(double time, Pose2d pose, double xy, double theta) {}

  record Frame(
      String key,
      Measurement m,
      boolean absolute,
      boolean trusted,
      boolean capturedDisabled,
      double arrival) {}

  @AutoLog
  public static class CameraInputs {
    public boolean connected;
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
    if (a.length < 11 || Arrays.stream(a).anyMatch(v -> !Double.isFinite(v)))
      return Optional.empty();
    // Local NT publication ns minus total capture + pipeline ms, exactly once.
    double t = Robot.seconds(stamp) - a[6] * .001;
    int tags = (int) a[7];
    if (stamp <= 0
        || a[6] < 0
        || t < now - 1
        || t > now + .02
        || tags < 1
        || tags != a[7]
        || tags > 64
        || a[9] < .5
        || (tags == 1 && a[9] > 3)
        || Math.abs(a[2]) > .75
        || Math.abs(a[3]) > 30
        || Math.abs(a[4]) > 30
        || a.length != 11 + 7 * tags) return Optional.empty();
    for (int i = 11; i < a.length; i += 7)
      if (a[i] <= 0 || a[i + 6] < 0 || a[i + 6] > 1 || (tags == 1 && a[i + 6] > .3))
        return Optional.empty();
    double scale = factor * a[9] * a[9] / tags;
    if (!Double.isFinite(scale) || scale <= 0) return Optional.empty();
    return Optional.of(
        new Measurement(
            t,
            new Pose2d(a[0], a[1], Rotation2d.fromDegrees(a[5])),
            linear * scale * (mt2 ? 50 : 1),
            mt2 ? Double.POSITIVE_INFINITY : angular * scale));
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

  private static final class Camera implements AutoCloseable {
    final RobotConfig.Camera config;
    final CameraInputsAutoLogged in = new CameraInputsAutoLogged();
    final List<PubSub> resources = new ArrayList<>();
    DoubleArraySubscriber poses, orb;
    DoubleSubscriber heartbeat;
    DoubleArrayPublisher orientation;
    DoublePublisher pipeline, imu;
    final List<Set<Long>> seen = List.of(new HashSet<>(), new HashSet<>());
    final boolean simulated;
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
      simulated = sim && !replay;
      if (replay || sim) return;
      var table = NetworkTableInstance.getDefault().getTable(config.name());
      if (config.mount().length != 0)
        own(table.getDoubleArrayTopic("camerapose_robotspace_set").publish()).set(config.mount());
      heartbeat = own(table.getDoubleTopic("hb").subscribe(0));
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
        pipeline.set(
            disabled && !calibrate
                ? config.disabledPipeline()
                : disabled ? 0 : config.enabledPipeline());
        imu.set(disabled && calibrate ? 1 : 0);
      }
      var a = poses.readQueue();
      var b = orb == null ? new TimestampedDoubleArray[0] : orb.readQueue();
      long last = Math.max(heartbeat.getLastChange(), poses.getLastChange());
      in.connected = last > 0 && now - last * 1e-9 < .5;
      int n = a.length + (disabled ? 0 : b.length);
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

    void collect(double now, boolean disabled, Queue<Frame> pending) {
      String key = "Vision/" + config.name();
      Logger.processInputs(key, in);
      int rejected = 0;
      boolean reported = false;
      for (int i = 0; i < in.timestamps.length; i++) {
        boolean mt2 = i < in.secondary.length && in.secondary[i];
        int stream = mt2 ? 1 : 0;
        double[] a = in.packets[i];
        var m =
            decode(
                in.timestamps[i], a, now, config.factor(), config.linear(), config.angular(), mt2);
        if (m.isEmpty() || !seen.get(stream).add(in.timestamps[i]) || (mt2 && disabled)) {
          rejected++;
          continue;
        }
        seen.get(stream).removeIf(stamp -> stamp * 1e-9 < now - 1.1);
        reported |= !mt2;
        boolean trusted = !mt2 && (a[7] >= 2 || (a[9] < 2 && a[17] <= .15));
        pending.add(new Frame(key, m.get(), !mt2, trusted, disabled, now));
      }
      Notices.warning(
          "NoPose-" + config.name(),
          config.name() + " connected but no valid disabled pose for 10 s. Check tags and pipeline",
          watch.missing(now, disabled, in.connected, reported));
      Logger.recordOutput(key + "/InvalidPackets", rejected);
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
  private final BooleanEntry calibration;
  private final VisionControlsAutoLogged controls = new VisionControlsAutoLogged();

  Vision(RobotConfig c, boolean replay) {
    for (var camera : c.cameras()) cameras.add(new Camera(camera, replay, false));
    if (c.simVision())
      cameras.add(
          new Camera(
              new RobotConfig.Camera("sim", 1, new double[0], .02, .04, false, false, 0, 0),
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

  int connected() {
    return (int) cameras.stream().filter(c -> c.in.connected).count();
  }

  void update(Drive drive, double now) {
    update(drive, now, false);
  }

  void update(Drive drive, double now, boolean disabled) {
    if (calibration != null) controls.calibrate = calibration.get();
    Logger.processInputs("Vision/Controls", controls);
    for (Camera c : cameras) {
      c.poll(drive, now, disabled, controls.calibrate);
      c.collect(now, disabled, pending);
    }
    if (quest != null)
      quest.read(
          now,
          disabled,
          m -> {
            if (m.time() >= now - 1 && m.time() <= now + .02)
              pending.add(new Frame("Quest", m, false, false, false, now));
          });
    while (!pending.isEmpty() && pending.peek().m.time() <= now - .06) {
      Frame f = pending.remove();
      Measurement m = f.m;
      if (!f.absolute && disabled) continue;
      boolean trusted = f.trusted;
      if (f.absolute && disabled && f.capturedDisabled) {
        for (var other : recent.entrySet())
          if (!other.getKey().equals(f.key)
              && Math.abs(other.getValue().time() - m.time()) <= .15
              && PoseSeeder.agree(other.getValue().pose(), m.pose(), .2, 5)) trusted = true;
        recent.put(f.key, m);
      }
      Logger.recordOutput(f.key + "/ArrivalSeconds", f.arrival);
      Logger.recordOutput(f.key + "/AgeSeconds", f.arrival - m.time());
      Logger.recordOutput(f.key + "/CaptureSeconds", m.time());
      Logger.recordOutput(f.key + "/Observation", m.pose());
      Logger.recordOutput(f.key + "/StdDev", new double[] {m.xy(), m.xy(), m.theta()});
      Logger.recordOutput(
          f.key + "/Result",
          drive.addVision(m, disabled, trusted && f.capturedDisabled, f.absolute));
    }
    if (!disabled) recent.clear();
    if (quest != null) quest.align(drive, now, disabled);
  }

  public void close() {
    cameras.forEach(Camera::close);
    if (calibration != null) calibration.close();
  }
}
