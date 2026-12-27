package frc.robot;

import frc.robot.field.FieldGeometry;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.function.Supplier;
import org.littletonrobotics.junction.*;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.*;
import org.wpilib.command3.*;
import org.wpilib.driverstation.*;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.opmode.OpMode;

public final class Robot extends LoggedOpModeRobot {
  @AutoLog
  public static class SetupInputs {
    public String properties = "", symmetry = "ROTATIONAL";
    public double length = FieldGeometry.PRACTICE.length(), width = FieldGeometry.PRACTICE.width();
    public String fieldSource = "recorded dimensions", layoutJson = "", fieldWarning = "";
  }

  @AutoLog
  public static class DriverInputs {
    public boolean connected, red, reset, known;
    public double forward, left, twist;
  }

  private final SetupInputsAutoLogged setup = new SetupInputsAutoLogged();
  private final DriverInputsAutoLogged driver = new DriverInputsAutoLogged();
  private final Scheduler scheduler = Scheduler.getDefault();
  private final boolean replay = isSimulation() && System.getenv("AKIT_LOG_PATH") != null;
  private Drive drive;
  private Vision vision;
  private ExampleMotor motor;
  private double now, previous;
  private final Dashboard dashboard = new Dashboard();
  private org.wpilib.math.geometry.Pose2d start;

  // AK captures HAL monotonic nanoseconds once per loop, including the recorded replay loop.
  static double seconds(long nanos) {
    return nanos * 1e-9;
  }

  private boolean red() {
    return driver.red;
  }

  private Runnable pendingStart;
  private PosePanel panel;
  private DriverControls joystick;
  private TestControls tests;
  private Command normal;
  private final Selection selection = new Selection();
  private String failure = "";

  public Robot() {
    Logger.recordMetadata("Team", "7768");
    Logger.recordMetadata("Mode", isReal() ? "REAL" : replay ? "REPLAY" : "SIM");
    if (replay) {
      setUseTiming(false);
      String path = System.getenv("AKIT_LOG_PATH");
      Logger.setReplaySource(new CompleteReplay(path));
      Logger.addDataReceiver(
          new WPILOGWriter(LogFileUtil.addPathSuffix(path, "_replay")).withNoCompression());
    } else {
      Logger.addDataReceiver(new NT4Publisher());
      if (isSimulation()) {
        // Windows cannot rename the open beta log. Give it a unique final name up front.
        new java.io.File("logs").mkdirs();
        String path = "logs/akit_sim_" + java.util.UUID.randomUUID() + ".wpilog";
        Logger.addDataReceiver(new WPILOGWriter(path).withNoCompression());
      } else {
        Logger.addDataReceiver(new WPILOGWriter().withNoCompression());
      }
    }
    Logger.start();
    final RobotConfig config;
    try {
      String physical = null;
      if (isReal()) {
        physical = Files.readString(Path.of("/etc/machine-id")).trim();
        setup.properties = Files.readString(Path.of("/home/systemcore/7768.properties"));
      } else if (!replay) {
        Path sim = Path.of(System.getenv().getOrDefault("FRC_SIM_CONFIG", "config/SIM.properties"));
        setup.properties = Files.exists(sim) ? Files.readString(sim) : RobotConfig.SIM;
        if (System.getenv("FRC_SIM_VISION") != null)
          setup.properties =
              setup.properties.replaceAll("(?m)^\\s*simVision\\s*=.*$", "")
                  + "\nsimVision="
                  + System.getenv("FRC_SIM_VISION");
      }
      // Preserve the raw file even if parsing fails. Replay restores the recorded field too.
      Logger.processInputs("Setup", setup);
      config = RobotConfig.parse(setup.properties, physical);
      if (!replay) {
        var field =
            FieldGeometry.load(org.wpilib.system.Filesystem.getDeployDirectory().toPath())
                .withSymmetry(config.fieldSymmetry());
        captureField(field);
        Logger.processInputs("Setup", setup);
      }
      installField();
      Logger.recordOutput("Field/Symmetry", setup.symmetry);
      Logger.recordOutput("Field/Source", setup.fieldSource);
      Notices.warning("FieldSize", setup.fieldWarning, !setup.fieldWarning.isBlank());
      if (isSimulation() && !replay && config.id() != RobotConfig.Id.SIM)
        throw new IllegalArgumentException("Desktop requires SIM");
    } catch (java.io.IOException | RuntimeException e) {
      failure = "Startup inhibited: " + e;
      Notices.show("Startup", failure, true, org.wpilib.util.Alert.Level.HIGH);
      DriverStationErrors.reportError(failure, true);
      System.err.println(failure);
      return;
    }
    System.out.println("Team 7768 " + (replay ? "REPLAY " : "") + setup.properties);
    Notices.configuration(config);
    Logger.recordOutput("Configuration/Robot", config.id().name());
    Logger.recordOutput(
        "Configuration/DriverStickNames", config.driverStickNames().toArray(String[]::new));
    Logger.recordOutput("Configuration/MotorInstalled", config.motor() != null);
    Logger.recordOutput(
        "Configuration/Cameras",
        config.cameras().stream().map(RobotConfig.Camera::name).toArray(String[]::new));
    drive =
        new Drive(
            config,
            isReal() ? new RecoveringDrive(() -> config.drive(false)) : config.drive(replay));
    motor = new ExampleMotor(config, replay);
    vision = new Vision(config, replay);
    panel = new PosePanel(replay);
    joystick = new DriverControls(drive, panel);
    tests = new TestControls(drive, vision, panel, scheduler, joystick.ports[1]);
    addOpMode(
        RobotMode.UTILITY, TestControls.MODE, () -> mode(TestControls.MODE, drive::idle, false));
    addOpMode(RobotMode.TELEOPERATED, "Drive", () -> mode("Drive", this::manual, true));
    addOpMode(RobotMode.AUTONOMOUS, "00 Hold", () -> mode("00 Hold", drive::idle, false));
    var source = AutoSource.open(drive, this::red);
    for (var auto : source.autos()) {
      dashboard.autos.put(auto.name(), auto);
      addOpMode(RobotMode.AUTONOMOUS, auto.name(), () -> mode(auto.name(), auto::command, false));
    }
    if (config.testAuto())
      addOpMode(
          RobotMode.AUTONOMOUS,
          AutoSource.RELATIVE,
          () -> mode(AutoSource.RELATIVE, () -> Checkout.follow(drive), false));
    if (config.testAuto())
      addOpMode(
          RobotMode.AUTONOMOUS, Align.DEMO, () -> mode(Align.DEMO, () -> Align.demo(drive), false));
    publishOpModes();
  }

  private OpMode mode(String name, Supplier<Command> factory, boolean teleop) {
    return selection.new Mode(name) {
      private Command command;

      public void start() {
        pendingStart = this::begin;
      }

      // Read this cycle's logged alliance before choosing fallback and constructing the command.
      private void begin() {
        boolean run = true;
        if (teleop) drive.seed.teleop();
        else if (!name.equals(TestControls.MODE)) run = drive.seed.autoStart(drive, start);
        try {
          command = run ? factory.get() : drive.idle();
          Notices.warning("AutoLoad", "Auto loaded", false);
        } catch (RuntimeException | LinkageError e) {
          Notices.warning("AutoLoad", "Cannot start selected auto, holding " + e, true);
          command = drive.idle();
        }
        normal = command;
        scheduler.schedule(command);
      }

      public void end() {
        pendingStart = null;
        normal = null;
        tests.end();
        if (command != null) scheduler.cancel(command);
        stop();
      }
    };
  }

  private Command manual() {
    return drive.runRepeatedly(joystick::driveStick).whenExited(drive::stop).named("Field drive");
  }

  private void controls() {
    if (!replay) {
      driver.known = MatchState.getAlliance().isPresent();
      driver.red = MatchState.getAlliance().orElse(Alliance.BLUE) == Alliance.RED;
    }
    joystick.read(replay, driver);
  }

  // A mode can end during partial startup, before both outputs exist.
  private void stop() {
    if (drive != null) drive.stop();
    if (motor != null) motor.stop();
  }

  @Override
  public void robotPeriodic() {
    Logger.processInputs("Setup", setup);
    Logger.recordOutput("Configuration/Error", failure);
    if (!failure.isEmpty()) {
      Dashboard.failure(failure, replay);
      return;
    }
    now = seconds(Logger.getTimestampNanos());
    boolean enabled = RobotState.isEnabled() && RobotState.isDSAttached();
    try {
      drive.read(now);
      controls();
      start = dashboard.read(selection.name(), replay, driver.red);
      if (enabled && pendingStart != null) {
        var begin = pendingStart;
        pendingStart = null;
        begin.run();
      }
      panel.read();
      String name = dashboard.in.selectedAuto;
      boolean teleop = enabled && RobotState.isTeleopEnabled() && name.equals("Drive");
      boolean utility = enabled && RobotState.isUtilityEnabled() && name.equals(TestControls.MODE);
      tests.remember(name, dashboard.autos.get(name), driver.red, driver.known);
      boolean fms = RobotState.isFMSAttached();
      boolean testing = tests.update(utility, fms);
      joystick.update(
          RobotState.isDSAttached() && RobotState.isDisabled(),
          teleop && !testing,
          driver.red,
          name,
          start);
      if (!testing
          && (teleop || utility)
          && normal != null
          && !scheduler.isScheduledOrRunning(normal)) scheduler.schedule(normal);
      Logger.recordOutput("Test/Active", drive.testing);
      Logger.recordOutput("Test/Calibration", vision.testCalibration);
      vision.update(drive, now, !enabled);
      motor.read();
      scheduler.run();
      dashboard.report(drive, vision, start, driver.known, driver.red, !enabled, replay, fms);
      drive.commit(enabled, now - previous);
      motor.commit(enabled && now > previous && now - previous <= 0.1);
      previous = now;
    } catch (RuntimeException | Error e) {
      stop();
      throw e;
    }
  }

  @Override
  public void disabledStart() {
    if (drive != null) drive.seed.clearFreshVision();
    if (tests != null) tests.end();
    scheduler.cancelAll();
    stop();
  }

  @Override
  public void close() {
    stop();
    if (panel != null) panel.close();
    if (vision != null) vision.close();
    if (motor != null) motor.close();
    if (drive != null) drive.close();
    super.close();
  }

  private void captureField(FieldGeometry field) {
    setup.symmetry = field.symmetry().name();
    setup.length = field.length();
    setup.width = field.width();
    setup.fieldSource = field.source();
    setup.layoutJson = field.layoutJson();
    setup.fieldWarning = field.warning();
  }

  private void installField() {
    FieldGeometry.install(
        setup.length,
        setup.width,
        setup.fieldSource,
        setup.layoutJson,
        setup.fieldWarning,
        setup.symmetry);
  }

  // The DS can construct a replacement before closing the previous instance.
  // Compare ownership by identity so reselecting even the same name is safe.
  static final class Selection {
    private Mode current;

    String name() {
      return current == null ? "" : current.label;
    }

    class Mode implements OpMode {
      private final String label;

      Mode(String label) {
        this.label = label;
        current = this;
      }

      @Override
      public final void close() {
        if (current == this) current = null;
      }
    }
  }
}
