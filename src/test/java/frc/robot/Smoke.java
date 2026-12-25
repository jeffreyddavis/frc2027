package frc.robot;

import org.littletonrobotics.junction.Logger;
import org.wpilib.framework.RobotBase;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.hardware.hal.simulation.DriverStationDataJNI;
import org.wpilib.simulation.DriverStationSim;

/** Standalone finite desktop test. The normal entry point never injects DS packets. */
public final class Smoke {
  public static void main(String[] args) {
    RobotBase.startRobot(
        () -> {
          Robot robot = new Robot();
          Thread.ofPlatform()
              .daemon()
              .start(
                  () -> {
                    try {
                      DriverStationSim.setAllianceStationId(
                          Boolean.parseBoolean(System.getenv("FRC_SIM_RED"))
                              ? org.wpilib.hardware.hal.AllianceStationID.RED_1
                              : org.wpilib.hardware.hal.AllianceStationID.BLUE_1);
                      Thread.sleep(500);
                      if (Boolean.parseBoolean(System.getenv("FRC_INVALID_CONFIG"))) {
                        Logger.end();
                        System.exit(0);
                      }
                      var options = DriverStationSim.getOpModeOptions();
                      for (var option : options) System.out.println("DS option " + option.name);
                      boolean off = Boolean.parseBoolean(System.getenv("FRC_NO_PLANNER"));
                      if (off
                          && java.util.Arrays.stream(options)
                              .anyMatch(o -> o.name.equals("Test - Forward 0.5m")))
                        throw new AssertionError("Planner still loaded");
                      boolean align = Boolean.parseBoolean(System.getenv("FRC_ALIGN_DEMO"));
                      if (align) {
                        long file =
                            java.util.Arrays.stream(options)
                                .filter(o -> o.name.equals("Test - Forward 0.5m"))
                                .findFirst()
                                .orElseThrow()
                                .id;
                        var panel =
                            org.wpilib.networktables.NetworkTableInstance.getDefault()
                                .getTable("Tunables")
                                .getSubTable("Pose");
                        try (var preset = panel.getStringTopic("Preset").publish();
                            var manual = panel.getDoubleArrayTopic("Manual").publish();
                            var apply = panel.getBooleanTopic("ApplyManual").publish()) {
                          for (int i = 0; i < 170; i++) {
                            DriverStationSim.setDsAttached(true);
                            DriverStationSim.setRobotMode(RobotMode.AUTONOMOUS);
                            DriverStationSim.setOpMode(i >= 10 && i < 20 ? 0 : file);
                            DriverStationSim.setEnabled(false);
                            DriverStationSim.setJoystickName(0, "T.16000M");
                            DriverStationSim.setJoystickAxesAvailable(0, 15);
                            DriverStationSim.setJoystickButtonsMaximumIndex(0, 8);
                            DriverStationSim.setJoystickButtonsAvailable(0, 0x1ff);
                            DriverStationSim.setJoystickButton(0, 7, i >= 40 && i < 155);
                            if (i == 22) preset.set("Side");
                            if (i == 30) {
                              manual.set(new double[] {3, 3, 0});
                              apply.set(true);
                            }
                            DriverStationDataJNI.notifyNewData();
                            Thread.sleep(20);
                          }
                        }
                      }
                      for (String name :
                          align
                              ? new String[] {Align.DEMO}
                              : off
                                  ? new String[] {"00 Hold", AutoSource.RELATIVE}
                                  : Boolean.parseBoolean(System.getenv("FRC_REPEAT_AUTO"))
                                      ? new String[] {
                                        "Test - Forward 0.5m",
                                        "Test - Forward 0.5m",
                                        AutoSource.RELATIVE
                                      }
                                      : new String[] {"Test - Forward 0.5m", AutoSource.RELATIVE}) {
                        long id =
                            java.util.Arrays.stream(options)
                                .filter(o -> o.name.equals(name))
                                .findFirst()
                                .orElseThrow()
                                .id;
                        for (int i = 0; i < (align ? 320 : 230); i++) {
                          DriverStationSim.setDsAttached(true);
                          DriverStationSim.setRobotMode(RobotMode.AUTONOMOUS);
                          DriverStationSim.setOpMode(id);
                          DriverStationSim.setEnabled(i >= 40 && i < (align ? 300 : 210));
                          DriverStationDataJNI.notifyNewData();
                          Thread.sleep(20);
                        }
                      }
                      if (align) {
                        long utility =
                            java.util.Arrays.stream(options)
                                .filter(o -> o.name.equals(TestControls.MODE))
                                .findFirst()
                                .orElseThrow()
                                .id;
                        DriverStationSim.setJoystickIsGamepad(1, true);
                        DriverStationSim.setJoystickGamepadType(1, 3);
                        DriverStationSim.setJoystickButtonsAvailable(1, 3);
                        for (int i = 0; i < 65; i++) {
                          DriverStationSim.setDsAttached(true);
                          DriverStationSim.setRobotMode(RobotMode.UTILITY);
                          DriverStationSim.setOpMode(utility);
                          DriverStationSim.setEnabled(i >= 10 && i < 55);
                          DriverStationSim.setJoystickButton(1, 1, i >= 20 && i < 50);
                          DriverStationSim.setFmsAttached(i >= 35 && i < 48);
                          DriverStationDataJNI.notifyNewData();
                          Thread.sleep(20);
                        }
                        DriverStationSim.setJoystickButtonsAvailable(1, 0);
                      }
                      long teleop =
                          java.util.Arrays.stream(options)
                              .filter(o -> o.name.equals("Drive"))
                              .findFirst()
                              .orElseThrow()
                              .id;
                      for (int i = 0; i < 65; i++) {
                        DriverStationSim.setDsAttached(true);
                        DriverStationSim.setRobotMode(RobotMode.TELEOPERATED);
                        DriverStationSim.setOpMode(teleop);
                        DriverStationSim.setJoystickName(0, "T.16000M");
                        DriverStationSim.setJoystickAxesAvailable(0, i < 45 ? 15 : 0);
                        DriverStationSim.setJoystickButtonsAvailable(0, i < 45 ? 0xffff : 0);
                        // Standalone drives via USB 1 with the flight stick fully throttled back.
                        if (off) {
                          DriverStationSim.setJoystickGamepadType(1, 3);
                          DriverStationSim.setJoystickIsGamepad(1, true);
                          DriverStationSim.setJoystickAxesAvailable(1, i < 45 ? 7 : 0);
                          DriverStationSim.setJoystickButtonsAvailable(1, i < 45 ? 15 : 0);
                          DriverStationSim.setJoystickAxis(1, 2, i >= 23 ? -.55 : 0);
                          DriverStationSim.setJoystickButton(1, 1, i >= 23 && i < 40);
                        }
                        DriverStationSim.setJoystickAxis(0, 3, off ? 1 : -1);
                        DriverStationSim.setJoystickAxis(0, 2, i >= 23 ? -.55 : 0);
                        DriverStationSim.setEnabled(i >= 10 && i < 55);
                        // Deliver the packet without refreshing the robot thread DS cache
                        // mid-cycle.
                        DriverStationDataJNI.notifyNewData();
                        Thread.sleep(20);
                      }
                      Logger.end();
                      System.exit(0);
                    } catch (Throwable t) {
                      t.printStackTrace();
                      System.exit(1);
                    }
                  });
          return robot;
        });
  }
}
