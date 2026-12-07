package frc.robot;

import com.ctre.phoenix6.*;
import com.ctre.phoenix6.hardware.*;
import java.util.*;
import org.littletonrobotics.junction.Logger;

/**
 * Phoenix 26.70 device-specific fault words. Preserve raw words and unknown bits for comparison
 * with Tuner when firmware changes. SPN numbers are not bit indices.
 */
final class FaultNames {
  enum Device {
    TALON,
    ENCODER,
    PIGEON
  }

  private static final String[] COMMON = {
    "Hardware",
    "ProcTemp",
    "DeviceTemp",
    "Undervoltage",
    "BootDuringEnable",
    "UnlicensedFeatureInUse"
  };
  private static final String[] TALON =
      "BridgeBrownout RemoteSensorReset MissingDifferentialFX RemoteSensorPosOverflow OverSupplyV UnstableSupplyV ReverseHardLimit ForwardHardLimit ReverseSoftLimit ForwardSoftLimit MissingSoftLimitRemote MissingHardLimitRemote RemoteSensorDataInvalid FusedSensorOutOfSync StatorCurrLimit SupplyCurrLimit UsingFusedCANcoderWhileUnlicensed StaticBrakeDisabled RotorFault1 RotorFault2"
          .split(" ");
  private static final String[] PIGEON =
      "BootupAccelerometer BootupGyroscope BootupMagnetometer BootIntoMotion DataAcquiredLate LoopTimeSlow SaturatedMagnetometer SaturatedAccelerometer SaturatedGyroscope"
          .split(" ");
  private static final String[] ENCODER = {"BadMagnet"};

  // The pinned API does not specify the aggregate bit order. Never feed guesses to update().
  record Phoenix(Device device, Map<String, StatusSignal<Boolean>> signals) {
    void read(List<String> out, String name, int bits) {
      if (bits == 0) return;
      signals.forEach(
          (label, signal) -> {
            signal.refresh();
            if (signal.getStatus().isOK() && signal.getValue()) out.add(name + " " + label);
          });
    }
  }

  static Phoenix named(TalonFX d) {
    var signals = new LinkedHashMap<String, StatusSignal<Boolean>>();
    signals.put("Hardware", d.getFault_Hardware(false));
    signals.put("ProcTemp", d.getFault_ProcTemp(false));
    signals.put("DeviceTemp", d.getFault_DeviceTemp(false));
    signals.put("Undervoltage", d.getFault_Undervoltage(false));
    signals.put("BootDuringEnable", d.getFault_BootDuringEnable(false));
    signals.put("UnlicensedFeatureInUse", d.getFault_UnlicensedFeatureInUse(false));
    signals.put("BridgeBrownout", d.getFault_BridgeBrownout(false));
    signals.put("RemoteSensorReset", d.getFault_RemoteSensorReset(false));
    signals.put("MissingDifferentialFX", d.getFault_MissingDifferentialFX(false));
    signals.put("RemoteSensorPosOverflow", d.getFault_RemoteSensorPosOverflow(false));
    signals.put("OverSupplyV", d.getFault_OverSupplyV(false));
    signals.put("UnstableSupplyV", d.getFault_UnstableSupplyV(false));
    signals.put("ReverseHardLimit", d.getFault_ReverseHardLimit(false));
    signals.put("ForwardHardLimit", d.getFault_ForwardHardLimit(false));
    signals.put("ReverseSoftLimit", d.getFault_ReverseSoftLimit(false));
    signals.put("ForwardSoftLimit", d.getFault_ForwardSoftLimit(false));
    signals.put("MissingSoftLimitRemote", d.getFault_MissingSoftLimitRemote(false));
    signals.put("MissingHardLimitRemote", d.getFault_MissingHardLimitRemote(false));
    signals.put("RemoteSensorDataInvalid", d.getFault_RemoteSensorDataInvalid(false));
    signals.put("FusedSensorOutOfSync", d.getFault_FusedSensorOutOfSync(false));
    signals.put("StatorCurrLimit", d.getFault_StatorCurrLimit(false));
    signals.put("SupplyCurrLimit", d.getFault_SupplyCurrLimit(false));
    signals.put(
        "UsingFusedCANcoderWhileUnlicensed", d.getFault_UsingFusedCANcoderWhileUnlicensed(false));
    signals.put("StaticBrakeDisabled", d.getFault_StaticBrakeDisabled(false));
    signals.put("RotorFault1", d.getFault_RotorFault1(false));
    signals.put("RotorFault2", d.getFault_RotorFault2(false));
    return new Phoenix(Device.TALON, signals);
  }

  static Phoenix named(Pigeon2 d) {
    var signals = new LinkedHashMap<String, StatusSignal<Boolean>>();
    signals.put("Hardware", d.getFault_Hardware(false));
    signals.put("Undervoltage", d.getFault_Undervoltage(false));
    signals.put("BootDuringEnable", d.getFault_BootDuringEnable(false));
    signals.put("UnlicensedFeatureInUse", d.getFault_UnlicensedFeatureInUse(false));
    signals.put("BootupAccelerometer", d.getFault_BootupAccelerometer(false));
    signals.put("BootupGyroscope", d.getFault_BootupGyroscope(false));
    signals.put("BootupMagnetometer", d.getFault_BootupMagnetometer(false));
    signals.put("BootIntoMotion", d.getFault_BootIntoMotion(false));
    signals.put("DataAcquiredLate", d.getFault_DataAcquiredLate(false));
    signals.put("LoopTimeSlow", d.getFault_LoopTimeSlow(false));
    signals.put("SaturatedMagnetometer", d.getFault_SaturatedMagnetometer(false));
    signals.put("SaturatedAccelerometer", d.getFault_SaturatedAccelerometer(false));
    signals.put("SaturatedGyroscope", d.getFault_SaturatedGyroscope(false));
    return new Phoenix(Device.PIGEON, signals);
  }

  static Phoenix named(CANcoder d) {
    var signals = new LinkedHashMap<String, StatusSignal<Boolean>>();
    signals.put("Hardware", d.getFault_Hardware(false));
    signals.put("Undervoltage", d.getFault_Undervoltage(false));
    signals.put("BootDuringEnable", d.getFault_BootDuringEnable(false));
    signals.put("UnlicensedFeatureInUse", d.getFault_UnlicensedFeatureInUse(false));
    signals.put("BadMagnet", d.getFault_BadMagnet(false));
    return new Phoenix(Device.ENCODER, signals);
  }

  static void diagnostic(String name, int bits, Device device) {
    var labels = new ArrayList<String>();
    add(labels, name, bits, device);
    Logger.recordOutput("Drive/TentativeBits/" + name, labels.toArray(String[]::new));
  }

  static void add(List<String> out, String name, int bits, Device device) {
    String[] extra =
        switch (device) {
          case TALON -> TALON;
          case PIGEON -> PIGEON;
          case ENCODER -> ENCODER;
        };
    for (int i = 0; i < 32; i++)
      if ((bits & (1 << i)) != 0) {
        int j = i - COMMON.length;
        String label = j < 0 ? COMMON[i] : j < extra.length ? extra[j] : "UnknownBit" + i;
        out.add(name + " " + label);
      }
  }

  static String kind(String f) {
    return f.substring(f.lastIndexOf(' ') + 1);
  }

  static boolean hardware(String f) {
    return switch (kind(f)) {
      case "Hardware",
          "BootDuringEnable",
          "UnlicensedFeatureInUse",
          "UsingFusedCANcoderWhileUnlicensed",
          "RemoteSensorReset",
          "MissingDifferentialFX",
          "RemoteSensorPosOverflow",
          "MissingSoftLimitRemote",
          "MissingHardLimitRemote",
          "RemoteSensorDataInvalid",
          "FusedSensorOutOfSync",
          "RotorFault1",
          "RotorFault2",
          "BadMagnet",
          "BootupAccelerometer",
          "BootupGyroscope",
          "BootupMagnetometer",
          "BootIntoMotion",
          "disconnected",
          "motorType",
          "sensor",
          "can",
          "gateDriver",
          "escEeprom",
          "extEeprom",
          "firmware" ->
          true;
      default -> false;
    };
  }

  private final Map<String, Double> since = new HashMap<>();
  private final Set<String> previous = new HashSet<>();
  private final Map<String, Long> counts = new TreeMap<>();

  boolean alerting(String f, double now) {
    return since.containsKey(f) && now - since.get(f) >= .5;
  }

  long count(String kind) {
    return counts.getOrDefault(kind, 0L);
  }

  void update(String group, String[] faults, double now) {
    var current = new HashSet<>(Arrays.asList(faults));
    for (String old : previous)
      if (!current.contains(old) && since.remove(old) != null) Notices.warning(old, old, false);
    for (String f : current) {
      if (!previous.contains(f)) counts.merge(kind(f), 1L, Long::sum);
      if (hardware(f)) {
        since.putIfAbsent(f, now);
        Notices.warning(f, f, alerting(f, now));
      }
    }
    counts.forEach(
        (name, count) -> Logger.recordOutput(group + "/FaultCounts/" + name, count.longValue()));
    previous.clear();
    previous.addAll(current);
  }
}
