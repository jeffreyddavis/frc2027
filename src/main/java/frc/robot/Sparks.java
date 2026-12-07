package frc.robot;

import com.revrobotics.spark.*;
import org.wpilib.hardware.bus.CANPort;

final class Sparks {
  static SparkMax spark(CANPort port, int id) {
    return new SparkMax(port, id, SparkLowLevel.MotorType.kBrushless);
  }

  // REVLib alpha 9 still exposes this signal as getOutputCurrent.
  static com.revrobotics.util.Signal<Double> getMotorCurrent(SparkMax motor) {
    return motor.getOutputCurrent();
  }

  static void faults(SparkMax motor, int id, java.util.List<String> out) {
    var signal = motor.getFaults();
    String name = "SPARK " + id + " ";
    if (!signal.isValid()) {
      out.add(name + "disconnected");
      return;
    }
    var bits = signal.get();
    if (bits.other) out.add(name + "other");
    if (bits.motorType) out.add(name + "motorType");
    if (bits.sensor) out.add(name + "sensor");
    if (bits.can) out.add(name + "can");
    if (bits.temperature) out.add(name + "temperature");
    if (bits.gateDriver) out.add(name + "gateDriver");
    if (bits.escEeprom) out.add(name + "escEeprom");
    if (bits.firmware) out.add(name + "firmware");
  }

  static boolean ok(SparkMax m) {
    var f = m.hasActiveFault();
    return f.isValid() && !f.get();
  }
}
