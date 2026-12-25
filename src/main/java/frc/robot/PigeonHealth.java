package frc.robot;

import com.ctre.phoenix6.*;
import com.ctre.phoenix6.hardware.Pigeon2;
import org.wpilib.system.RobotController;
import org.wpilib.units.measure.*;

/** Read only in hardware adapters. A later uptime drop may repeat a Phoenix indication. */
final class PigeonHealth {
  private final Pigeon2 pigeon;
  private final StatusSignal<Time> uptime;
  private final StatusSignal<Voltage> supply;
  private final StatusSignal<Boolean> low, boot;
  private double previous = Double.NaN;

  PigeonHealth(Pigeon2 pigeon, Retry retry) {
    this.pigeon = pigeon;
    uptime = pigeon.getUpTime();
    supply = pigeon.getSupplyVoltage();
    low = pigeon.getStickyFault_Undervoltage();
    boot = pigeon.getStickyFault_BootDuringEnable();
    retry.add(
        "Pigeon diagnostics",
        () -> BaseStatusSignal.setUpdateFrequencyForAll(10, uptime, supply, low, boot).isOK());
    pigeon.hasResetOccurred();
  }

  static boolean fresh(double seconds) {
    return seconds >= -.002 && seconds <= .030;
  }

  static boolean fresh(BaseStatusSignal signal) {
    var stamp = signal.getTimestamp();
    return signal.getStatus().isOK()
        && stamp.isValid()
        && fresh(stamp.getLatency())
        && Double.isFinite(signal.getValueAsDouble());
  }

  private static boolean diagnostic(BaseStatusSignal s) {
    var t = s.getTimestamp();
    double age = t.getLatency();
    return s.getStatus().isOK()
        && t.isValid()
        && age >= -.002
        && age <= .3
        && Double.isFinite(s.getValueAsDouble());
  }

  void read(DriveIO.DriveInputs in) {
    BaseStatusSignal.refreshAll(uptime, supply, low, boot);
    in.phoenixReset = pigeon.hasResetOccurred();
    in.uptimeValid = diagnostic(uptime);
    in.pigeonUptimeSec = uptime.getValueAsDouble();
    in.uptimeDropped = in.uptimeValid && in.pigeonUptimeSec < previous;
    if (in.uptimeValid) previous = in.pigeonUptimeSec;
    in.powerDataValid = diagnostic(supply) && diagnostic(low) && diagnostic(boot);
    in.pigeonVolts = supply.getValueAsDouble();
    in.undervoltageSticky = low.getValueAsDouble() != 0;
    in.bootEnabledSticky = boot.getValueAsDouble() != 0;
    in.rioVolts = RobotController.getBatteryVoltage();
    in.rioBrownout = RobotController.isBrownedOut();
  }
}
