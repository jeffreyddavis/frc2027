package frc.robot;

import frc.robot.field.FieldGeometry.Symmetry;
import java.io.*;
import java.util.*;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.geometry.*;
import org.wpilib.math.kinematics.SwerveDriveKinematics;

/** Validated before any hardware factory runs. SIM uses TEST geometry. */
record RobotConfig(
    Id id,
    String driveBus,
    CANPort mechanismBus,
    Integer motor,
    boolean ignoredSpindexer,
    boolean legacyTestController,
    List<Camera> cameras,
    boolean testAuto,
    Optional<Symmetry> fieldSymmetry,
    boolean strictStick,
    List<String> driverStickNames,
    double testSpeedFraction,
    boolean hasStart,
    Map<String, Pose2d> presets,
    Pose2d startPose,
    Limits limits,
    Placement placement,
    double pathFeedforwardScale,
    boolean simVision,
    boolean quest,
    double correctionAcceleration,
    double correctionAngularAcceleration,
    ReadyConfig ready,
    AlignConfig align,
    VisionConfig vision,
    double questWait,
    double refineMetres,
    double refineDegrees,
    Transform3d questMount) {
  record Placement(boolean hold, double metres, double degrees, double speed, double omega) {}

  record Limits(
      double fraction,
      double acceleration,
      double braking,
      double angularAcceleration,
      boolean fastTurn) {}

  enum Id {
    TEST,
    COMPETITION,
    SIM
  }

  record Camera(
      String name,
      double factor,
      double[] mount,
      double linear,
      double angular,
      double mt2Linear,
      boolean mt2,
      boolean switchModes,
      int disabledPipeline,
      int enabledPipeline,
      int calibrationPipeline) {}

  static final String SIM =
      "robot=SIM\ndriveBus=SIM\nmechanismBus=NONE\nmotor=OFF\ncameras=\ntestAuto=true";
  static final String CANIVORE = "CANivore:";

  static RobotConfig parse(String text, String physicalId) throws IOException {
    Properties p =
        new Properties() {
          @Override
          public synchronized Object put(Object key, Object value) {
            if (containsKey(key)) throw new IllegalArgumentException("Duplicate " + key);
            return super.put(key, value);
          }
        };
    p.load(new StringReader(text));
    Id id = Id.valueOf(take(p, "robot"));
    String bus = take(p, "driveBus");
    if (id == Id.SIM) {
      require(physicalId == null && bus.equals("SIM"), "SIM only on desktop");
    } else {
      String serial = take(p, "controller");
      require(
          serial.matches("[a-f0-9]{32}")
              && !serial.equals("0".repeat(32))
              && (physicalId == null || serial.equals(physicalId)),
          "Controller identity mismatch");
      if (bus.startsWith(CANIVORE))
        require(
            id == Id.COMPETITION
                && bus.substring(CANIVORE.length()).matches("[A-Za-z0-9_-]+")
                && !bus.substring(CANIVORE.length()).toLowerCase(Locale.ROOT).startsWith("can_"),
            "Expected named competition CANivore");
      else nativePort(bus);
    }
    String m = take(p, "mechanismBus");
    CANPort port = m.equals("NONE") ? null : nativePort(m);
    require(!bus.equals(m), "Use a separate mechanism port");
    String device = take(p, "motor");
    Integer motor = device.equals("OFF") ? null : Integer.valueOf(device);
    boolean ignoredSpindexer = id == Id.COMPETITION && motor != null && motor == 50;
    if (ignoredSpindexer) motor = null;
    require(
        motor == null || (motor >= 0 && motor <= 62 && (port != null || id == Id.SIM)),
        "Motor needs a valid ID and bus");
    String auto = take(p, "testAuto");
    require(Set.of("true", "false").contains(auto), "testAuto must be true or false");
    List<Camera> cameras = new ArrayList<>();
    String names = take(p, "cameras");
    if (!names.isEmpty())
      for (String name : names.split(",", -1)) {
        require(name.matches("[a-zA-Z0-9_-]+"), "Bad camera name");
        String[] fields = take(p, "camera." + name).split(",", -1);
        double factor = Double.parseDouble(fields[0]);
        require(Double.isFinite(factor) && factor > 0, "Invalid uncertainty factor");
        double[] mount = {};
        if (fields.length != 2 || !fields[1].equals("device")) {
          require(fields.length == 7, "Expected factor,forward,left,up,roll,pitch,yaw");
          mount = Arrays.stream(fields, 1, 7).mapToDouble(Double::parseDouble).toArray();
          require(Arrays.stream(mount).allMatch(Double::isFinite), "Invalid camera mount");
        }
        cameras.add(
            new Camera(
                name,
                factor,
                mount,
                positive(p, "linear." + name, .02),
                positive(p, "angular." + name, .04),
                positive(p, "mt2Linear." + name, 1),
                flag(p, "mt2." + name),
                flag(p, "switchModes." + name),
                pipeline(p, "disabledPipeline." + name),
                pipeline(p, "enabledPipeline." + name),
                pipeline(p, "calibrationPipeline." + name)));
      }
    boolean hasStart = p.containsKey("startPose");
    Pose2d start = hasStart ? pose(take(p, "startPose")) : new Pose2d();
    Map<String, Pose2d> presets = new TreeMap<>();
    for (String key : p.stringPropertyNames())
      if (key.startsWith("posePreset.")) {
        String name = key.substring(11);
        require(!name.isBlank(), "Empty preset");
        presets.put(name, pose(take(p, key)));
      }
    boolean ctre = id == Id.COMPETITION;
    Limits limits =
        new Limits(
            positive(p, "speedFraction", 1),
            positive(p, "acceleration", ctre ? Double.POSITIVE_INFINITY : 7),
            positive(p, "braking", ctre ? Double.POSITIVE_INFINITY : 15),
            positive(p, "angularAcceleration", ctre ? Double.POSITIVE_INFINITY : 12),
            !ctre && flag(p, "fastTurn"));
    require(limits.fraction() <= 1, "speedFraction exceeds hardware ceiling");
    boolean simulated = flag(p, "simVision");
    require(!simulated || id == Id.SIM, "simVision requires SIM");
    String quest = p.containsKey("quest") ? take(p, "quest") : "off";
    require(Set.of("off", "on").contains(quest), "quest must be on or off");
    double[] q = {.254, .0254, .1651, 0, 0, 180};
    if (p.containsKey("questMount"))
      q =
          Arrays.stream(take(p, "questMount").split(",", -1))
              .mapToDouble(Double::parseDouble)
              .toArray();
    require(q.length == 6 && Arrays.stream(q).allMatch(Double::isFinite), "Invalid Quest mount");
    var mount =
        new Transform3d(
            q[0],
            q[1],
            q[2],
            new Rotation3d(Math.toRadians(q[3]), Math.toRadians(q[4]), Math.toRadians(q[5])));
    String mode = p.containsKey("autoStartMode") ? take(p, "autoStartMode") : "run";
    require(Set.of("run", "hold").contains(mode), "autoStartMode must be run or hold");
    var guard =
        new Placement(
            mode.equals("hold"),
            positive(p, "autoStartMetres", .5),
            positive(p, "autoStartDegrees", 15),
            positive(p, "autoCorrectionMps", 1),
            Math.toRadians(positive(p, "autoCorrectionDegPerSec", 90)));
    double scale =
        p.containsKey("pathFeedforwardScale")
            ? Double.parseDouble(take(p, "pathFeedforwardScale"))
            : id == Id.COMPETITION ? 1 : .5;
    require(scale >= 0 && scale <= 1, "pathFeedforwardScale must be between 0 and 1");
    double ca = positive(p, "correctionAcceleration", 3),
        cw = positive(p, "correctionAngularAcceleration", 6);
    Optional<Symmetry> symmetry = Optional.empty();
    if (p.containsKey("fieldSymmetry")) {
      symmetry =
          Optional.of(
              switch (take(p, "fieldSymmetry")) {
                case "rotational" -> Symmetry.ROTATIONAL;
                case "mirrored" -> Symmetry.MIRRORED;
                default ->
                    throw new IllegalArgumentException(
                        "fieldSymmetry must be rotational or mirrored");
              });
    }
    String models =
        p.containsKey("driverStickNames") ? take(p, "driverStickNames") : "T.16000M,T16000M";
    var stickNames =
        Arrays.stream(models.split(",", -1))
            .map(s -> s.strip().toUpperCase(Locale.ROOT))
            .distinct()
            .toList();
    require(!stickNames.contains(""), "driverStickNames needs nonempty model names");
    String stick = p.containsKey("driverStick") ? take(p, "driverStick") : "any";
    require(Set.of("any", "strict").contains(stick), "driverStick must be any or strict");
    boolean legacyTestController = flag(p, "testController");
    double testSpeed = positive(p, "testSpeedFraction", .25);
    require(testSpeed <= 1, "testSpeedFraction exceeds 1");
    var ready = ReadyConfig.parse(p);
    var align = AlignConfig.parse(p);
    var vision = VisionConfig.parse(p);
    double wait = positive(p, "questResetWait", .25);
    double refineM = positive(p, "refineMetres", .05), refineD = positive(p, "refineDegrees", 2);
    require(p.isEmpty(), "Unexpected settings " + p.keySet());
    return new RobotConfig(
        id,
        bus,
        port,
        motor,
        ignoredSpindexer,
        legacyTestController,
        List.copyOf(cameras),
        Boolean.parseBoolean(auto),
        symmetry,
        stick.equals("strict"),
        stickNames,
        testSpeed,
        hasStart,
        Map.copyOf(presets),
        start,
        limits,
        guard,
        scale,
        simulated,
        quest.equals("on"),
        ca,
        cw,
        ready,
        align,
        vision,
        wait,
        refineM,
        refineD,
        mount);
  }

  static Pose2d pose(String text) {
    return pose(Arrays.stream(text.split(",", -1)).mapToDouble(Double::parseDouble).toArray());
  }

  static Pose2d pose(double[] xyz) {
    require(
        xyz.length == 3 && Arrays.stream(xyz).allMatch(Double::isFinite),
        "Expected x,y,yawDegrees");
    return new Pose2d(xyz[0], xyz[1], Rotation2d.fromDegrees(xyz[2]));
  }

  private static int pipeline(Properties p, String key) {
    int index = p.containsKey(key) ? Integer.parseInt(take(p, key)) : 0;
    require(index >= 0 && index <= 9, "Invalid " + key);
    return index;
  }

  private static boolean flag(Properties p, String key) {
    if (!p.containsKey(key)) return false;
    String v = take(p, key);
    require(Set.of("true", "false").contains(v), "Invalid " + key);
    return Boolean.parseBoolean(v);
  }

  static double nonnegative(Properties p, String key, double fallback) {
    if (!p.containsKey(key)) return fallback;
    double v = Double.parseDouble(take(p, key));
    require(Double.isFinite(v) && v >= 0, "Invalid " + key);
    return v;
  }

  static double positive(Properties p, String key, double fallback) {
    if (!p.containsKey(key)) return fallback;
    double value = Double.parseDouble(take(p, key));
    require(Double.isFinite(value) && value > 0, "Invalid " + key);
    return value;
  }

  private static CANPort nativePort(String s) {
    require(s.matches("CAN_S[0-4]"), "Select an actual Systemcore S port");
    return CANPort.valueOf(s);
  }

  private static String take(Properties p, String key) {
    if (!p.containsKey(key)) throw new IllegalArgumentException("Missing " + key);
    return p.remove(key).toString().trim();
  }

  private static void require(boolean ok, String reason) {
    if (!ok) throw new IllegalArgumentException(reason);
  }

  boolean hasCameras() {
    return simVision || !cameras.isEmpty();
  }

  boolean competition() {
    return id == Id.COMPETITION;
  }

  double halfWidth() {
    return competition() ? TunerConstants.HALF_INCHES * 0.0254 : 0.432;
  }

  static final double REV_MPS = 5.0; // Nominal driver scale.
  // Planning and physical plausibility bound. Replace with measured REV free speed.
  static final double REV_PHYSICAL_MPS = 4.4196;

  double speed() {
    return limits.fraction() * (competition() ? TunerConstants.MAX_MPS : REV_MPS);
  }

  double turn() {
    return competition()
        ? speed() / Math.hypot(halfWidth(), halfWidth())
        : limits.fraction() * Math.PI * (limits.fastTurn() ? 4 : 1);
  }

  SwerveDriveKinematics kinematics() {
    double r = halfWidth();
    return new SwerveDriveKinematics(
        new Translation2d(r, r),
        new Translation2d(r, -r),
        new Translation2d(-r, r),
        new Translation2d(-r, -r));
  }

  DriveIO drive(boolean replay) {
    if (replay) return new DriveIO() {};
    return switch (id) {
      case TEST -> new DriveIORev(CANPort.valueOf(driveBus));
      case COMPETITION -> new DriveIOCTRE(driveBus);
      case SIM -> new DriveIOSim(kinematics());
    };
  }
}
