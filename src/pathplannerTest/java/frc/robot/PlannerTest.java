package frc.robot;

import static org.junit.jupiter.api.Assertions.*;

import com.pathplanner.lib.command3.AutoBuilder;
import com.pathplanner.lib.path2.*;
import java.nio.file.*;
import java.util.*;
import org.junit.jupiter.api.*;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.*;
import org.wpilib.math.kinematics.*;

class PlannerTest {
  @BeforeAll
  static void init() {
    assertTrue(HAL.initialize());
  }

  @Test
  void allDeployedFilesLoadWithPinnedLibrary() throws Exception {
    AutoBuilder.resetForTesting();
    try (var d = new Drive(RobotTest.sim(), new MigrationTest.Fake())) {
      Paths.configure(d, () -> false);
      var root = Paths.root();
      assertTrue(Files.isRegularFile(root.resolve("settings.json")));
      var gui = com.pathplanner.lib.config.RobotConfig.fromGUISettings();
      assertEquals(74.088, gui.massKG, 1e-9);
      try (var files = Files.walk(root)) {
        for (var file : files.filter(Files::isRegularFile).toList()) {
          String name = file.getFileName().toString();
          if (name.endsWith(".path"))
            assertNotNull(
                PathGraph.fromPathFile(
                        root.resolve("paths")
                            .relativize(file)
                            .toString()
                            .replace('\\', '/')
                            .replaceFirst("\\.path$", ""))
                    .getStartNode());
          if (name.endsWith(".auto"))
            assertNotNull(
                Paths.load(
                        root.resolve("autos")
                            .relativize(file)
                            .toString()
                            .replace('\\', '/')
                            .replaceFirst("\\.auto$", ""))
                    .command());
        }
      }
      var auto = Paths.load("Test - Forward 0.5m");
      assertEquals(2, auto.start(false).getX(), 1e-8);
      assertEquals(14.54, auto.start(true).getX(), 1e-8);
      assertEquals(Math.PI, Math.abs(auto.start(true).getRotation().getRadians()), 1e-8);
      assertTrue(auto.command().requires(d));
      var original = d.pose();
      AutoBuilder.resetOdom(auto.start(true)).run(null);
      assertEquals(original, d.pose());
    } finally {
      AutoBuilder.resetForTesting();
    }
  }
}
