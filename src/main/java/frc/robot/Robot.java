package frc.robot;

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
    public String properties = "";
    public double length = FieldSize.PRACTICE.length(), width = FieldSize.PRACTICE.width();
  }

  @AutoLog
  public static class DriverInputs {
    public boolean connected, red, reset;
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
  private AutoSource.Auto selected;

  // AK captures HAL monotonic nanoseconds once per loop, including the recorded replay loop.
  static double seconds(long nanos) {
    return nanos * 1e-9;
  }

  private boolean red() {
    return driver.red;
  }

  private Runnable pendingStart;
  private PosePanel panel;
  private String selectedName = "";
  private String failure = "";

  public Robot() {
    Logger.recordMetadata("Team", "7768");
    Logger.recordMetadata("Mode", isReal() ? "REAL" : replay ? "REPLAY" : "SIM");
    if (replay) {
      setUseTiming(false);
      String path = System.getenv("AKIT_LOG_PATH");
      Logger.setReplaySource(new CompleteReplay(path));
      Logger.addDataReceiver(new WPILOGWriter(LogFileUtil.addPathSuffix(path, "_replay")));
    } else {
      Logger.addDataReceiver(new NT4Publisher());
      if (isSimulation()) new java.io.File("logs").mkdirs();
      Logger.addDataReceiver(isReal() ? new WPILOGWriter() : new WPILOGWriter("logs"));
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
      if (!replay) {
        var field =
            FieldSize.load(
                org.wpilib.system.Filesystem.getDeployDirectory()
                    .toPath()
                    .resolve("pathplanner/field.json"));
        setup.length = field.length();
        setup.width = field.width();
      }
      Logger.processInputs("Setup", setup);
      FieldSize.current = new FieldSize(setup.length, setup.width);
      config = RobotConfig.parse(setup.properties, physical);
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
    Logger.recordOutput("Configuration/Robot", config.id().name());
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
    addOpMode(RobotMode.TELEOPERATED, "Drive", () -> mode("Drive", null, this::manual, true));
    addOpMode(RobotMode.AUTONOMOUS, "00 Hold", () -> mode("00 Hold", null, drive::idle, false));
    var source = AutoSource.open(drive, this::red);
    for (var auto : source.autos())
      addOpMode(
          RobotMode.AUTONOMOUS, auto.name(), () -> mode(auto.name(), auto, auto::command, false));
    if (config.testAuto())
      addOpMode(
          RobotMode.AUTONOMOUS,
          AutoSource.RELATIVE,
          () -> mode(AutoSource.RELATIVE, null, () -> Checkout.follow(drive), false));
    if (config.testAuto())
      addOpMode(
          RobotMode.AUTONOMOUS,
          Align.DEMO,
          () -> mode(Align.DEMO, null, () -> Align.demo(drive), false));
    publishOpModes();
  }

  private OpMode mode(
      String name, AutoSource.Auto auto, Supplier<Command> factory, boolean teleop) {
    selectedName = name;
    selected = auto;
    return new OpMode() {
      private Command command;

      public void start() {
        pendingStart = this::begin;
      }

      // Read this cycle's logged alliance before choosing fallback and constructing the command.
      private void begin() {
        boolean run = true;
        if (teleop) drive.seed.teleop();
        else run = drive.seed.autoStart(drive, auto == null ? null : auto.start(red()));
        try {
          command = run ? factory.get() : drive.idle();
          Notices.warning("AutoLoad", "Auto loaded", false);
        } catch (RuntimeException | LinkageError e) {
          Notices.warning("AutoLoad", "Cannot start selected auto, holding " + e, true);
          command = drive.idle();
        }
        scheduler.schedule(command);
      }

      public void close() {
        selectedName = "";
        selected = null;
      }

      public void end() {
        pendingStart = null;
        if (command != null) scheduler.cancel(command);
        stop();
      }
    };
  }

  private Command manual() {
    return drive
        .runRepeatedly(
            () -> {
              if (!driver.connected || !RobotState.isTeleopEnabled()) {
                drive.stop();
                return;
              }
              drive.fieldRelative(
                  Drive.shape(drive.config, driver.forward, driver.left, driver.twist, driver.red));
            })
        .whenExited(drive::stop)
        .named("Field drive");
  }

  private void controls() {
    if (!replay) {
      var stick = DriverStation.getGenericHID(0);
      driver.connected =
          stick.isConnected()
              && stick.getAxesMaximumIndex() >= 2
              && (stick.getAxesAvailable() & 7) == 7;
      driver.red = MatchState.getAlliance().orElse(Alliance.BLUE) == Alliance.RED;
      driver.reset =
          driver.connected && stick.getButtonsMaximumIndex() >= 8 && stick.getRawButton(8);
      driver.forward = driver.connected ? -stick.getRawAxis(1) : 0;
      driver.left = driver.connected ? -stick.getRawAxis(0) : 0;
      driver.twist = driver.connected ? -stick.getRawAxis(2) : 0;
    }
    Logger.processInputs("Driver", driver);
  }

  @Override
  public void robotPeriodic() {
    Logger.recordOutput("Configuration/Error", failure);
    if (!failure.isEmpty()) return;
    Logger.processInputs("Setup", setup);
    now = seconds(Logger.getTimestamp());
    boolean enabled = RobotState.isEnabled() && RobotState.isDSAttached();
    try {
      drive.read(now);
      controls();
      if (enabled && pendingStart != null) {
        var begin = pendingStart;
        pendingStart = null;
        begin.run();
      }
      panel.read();
      panel.act(
          drive,
          RobotState.isDisabled(),
          driver.reset,
          driver.red,
          selectedName,
          selected == null ? null : selected.start(driver.red));
      vision.update(drive, now, !enabled);
      Logger.recordOutput("Pose/SelectedAuto", selected == null ? "" : selected.name());
      drive.seed.report(
          drive,
          now,
          vision.connected(),
          selected == null ? null : selected.start(driver.red),
          !enabled);
      motor.read();
      scheduler.run();
      drive.commit(enabled, now - previous);
      motor.commit(enabled && now > previous && now - previous <= 0.1);
      previous = now;
    } catch (RuntimeException | Error e) {
      stop();
      throw e;
    }
  }

  private void stop() {
    if (drive != null) drive.stop();
    if (motor != null) motor.stop();
  }

  @Override
  public void disabledInit() {
    if (drive != null) drive.seed.clearFreshVision();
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
}
