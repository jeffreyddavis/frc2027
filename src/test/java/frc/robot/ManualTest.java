package frc.robot;

import static org.junit.jupiter.api.Assertions.*;

import org.junit.jupiter.api.*;
import org.littletonrobotics.junction.LogTable;
import org.wpilib.math.geometry.*;

class ManualTest {
  @Test
  void tapInvalidatesFreshHeadingButNeverRunsInAuto() throws Exception {
    try (var d = new Drive(RobotTest.sim(), new MigrationTest.Fake());
        var p = new PosePanel(true)) {
      var buttons = new DriverControls(d, p);
      ControllerTest.arm(buttons, d, false);
      var start = new Pose2d(7, 2, Rotation2d.ZERO);
      MigrationTest.seed(d, 1, 4);
      d.read(2);
      buttons.in.buttons = 2;
      buttons.update(true, false, true, "auto", start);
      d.read(3.9);
      buttons.in.buttons = 0;
      buttons.update(true, false, true, "auto", start);
      assertEquals(4, d.pose().getX(), 1e-9);
      assertEquals(180, d.heading().getDegrees(), 1e-9);
      assertEquals(PoseSeeder.State.VISION, d.seed.state);
      assertFalse(d.seed.fresh);
      d.seed.autoStart(d, start);
      assertEquals(start, d.pose());
      buttons.in.buttons = 2;
      buttons.update(false, false, true, "auto", start);
      assertEquals(start, d.pose());
      buttons.in.buttons = 0;
      buttons.update(false, false, true, "auto", start);
      ControllerTest.arm(buttons, d, true);
      buttons.in.buttons = 2;
      buttons.update(false, true, true, "Drive", null);
      assertEquals(180, d.heading().getDegrees(), 1e-9);
    }
  }

  @BeforeAll
  static void init() {
    assertTrue(org.wpilib.hardware.hal.HAL.initialize());
  }

  @Test
  void bothProfiles() throws Exception {
    for (String id : new String[] {"TEST", "COMPETITION"}) {
      String text =
          RobotTest.profile(id)
              .replaceFirst("cameras=", "cameras=x")
              .replaceFirst("quest=off", "quest=on");
      var c =
          RobotConfig.parse(
              text
                  + "\n"
                  + "camera.x=3,1,2,3,4,5,6\n"
                  + "linear.x=.1\n"
                  + "angular.x=.2\n"
                  + "mt2.x=true\n"
                  + "switchModes.x=true\n"
                  + "enabledPipeline.x=2\n"
                  + "disabledPipeline.x=3\n"
                  + "questMount=1,2,3,4,5,6",
              RobotTest.ID);
      assertTrue(c.quest() && c.cameras().getFirst().mt2());
      assertEquals(2, c.cameras().getFirst().enabledPipeline());
    }
  }

  @Test
  void loggedActionsAndFallback() throws Exception {
    var c = RobotConfig.parse(RobotConfig.SIM + "\nposePreset.Side=2,4,90\nstartPose=1,1,0", null);
    var start =
        new AutoSource.Auto("Example", new Pose2d(2, 2, Rotation2d.ZERO), () -> null).start(true);
    try (var d = new Drive(c, new MigrationTest.Fake());
        var panel = new PosePanel(true)) {
      var buttons = new DriverControls(d, panel);
      ControllerTest.arm(buttons, d, false);
      assertEquals(PoseSeeder.State.MANUAL, d.seed.state);
      d.seed.autoStart(d, start);
      assertEquals(1, d.pose().getX());
      d.seed.autoStart(d, start);
      assertEquals(start, d.pose());
      d.read(1);
      buttons.in.buttons = 2;
      buttons.update(true, false, false, "Example", start);
      buttons.in.buttons = 0;
      buttons.update(true, false, false, "Example", start);
      assertEquals(0, d.heading().getDegrees(), 1e-8);
      assertEquals(start.getTranslation(), d.pose().getTranslation());
      assertEquals(PoseSeeder.State.AUTO_FALLBACK, d.seed.state);
      buttons.in.buttons = 128;
      buttons.update(true, false, true, "Example", start);
      d.read(3);
      buttons.in.buttons = 128;
      buttons.update(true, false, true, "Example", start);
      assertEquals(start, d.pose());
      assertEquals(PoseSeeder.State.MANUAL, d.seed.state);
      buttons.in.buttons = 0;
      buttons.update(true, false, true, "Example", start);
      var input = new PoseInputsAutoLogged();
      for (int i = 0; i < 3; i++) {
        input.apply = i == 0;
        input.manual = new double[] {3, 5, 90};
        input.preset = i == 1 ? "Side" : "";
        input.setStart = i == 2;
        var table = new LogTable(i);
        input.toLog(table);
        panel.in.fromLog(table);
        buttons.in.buttons = 0;
        buttons.update(true, false, true, "Example", start);
        assertEquals(i == 0 ? 3 : i == 1 ? 2 : start.getX(), d.pose().getX(), 1e-9);
      }
      MigrationTest.seed(d, 4, 5);
      assertEquals(PoseSeeder.State.VISION, d.seed.state);
    }
  }

  @Test
  void printedEightUsesBitSevenOnly() throws Exception {
    try (var d =
            new Drive(
                RobotConfig.parse(RobotTest.profile("COMPETITION"), RobotTest.ID),
                new MigrationTest.Fake());
        var p = new PosePanel(true)) {
      var stick = new DriverControls(d, p);
      ControllerTest.arm(stick, d, true);
      stick.in.buttons = 256;
      stick.update(false, true, true, "Drive", null);
      assertEquals(0, d.heading().getDegrees(), 1e-9);
      stick.in.buttons = 128;
      stick.update(false, true, true, "Drive", null);
      assertEquals(180, d.heading().getDegrees(), 1e-9);
      assertThrows(IllegalArgumentException.class, () -> Controls.labelToBit(0));
      assertThrows(IllegalArgumentException.class, () -> Controls.labelToBit(65));
    }
  }

  @Test
  void manualHeadingChangeRequiresNewPlacement() throws Exception {
    var c = RobotConfig.parse(RobotConfig.SIM + "\nstartPose=1,2,90", null);
    try (var d = new Drive(c, new MigrationTest.Fake());
        var panel = new PosePanel(true)) {
      var stick = new DriverControls(d, panel);
      ControllerTest.arm(stick, d, false);
      var start = new Pose2d(5, 2, Rotation2d.PI);
      assertTrue(d.seed.manualFresh);
      stick.in.buttons = 2;
      stick.update(true, false, false, "File", start);
      stick.in.buttons = 0;
      stick.update(true, false, false, "File", start);
      assertFalse(d.seed.manualFresh);
      assertEquals(PoseSeeder.State.MANUAL, d.seed.state);
      d.seed.autoStart(d, start);
      assertEquals(start, d.pose());
      d.seed.manual();
      stick.in.buttons = 2;
      stick.update(true, false, true, "File", start);
      stick.in.buttons = 0;
      stick.update(true, false, true, "File", start);
      assertTrue(d.seed.manualFresh);
      MigrationTest.seed(d, 4, 5);
      assertFalse(d.seed.manualFresh);
      assertEquals(PoseSeeder.State.VISION, d.seed.state);
    }
  }
}
