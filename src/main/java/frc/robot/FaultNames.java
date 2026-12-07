package frc.robot;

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
