package frc.robot;

import com.ctre.phoenix6.*;
import com.ctre.phoenix6.hardware.*;
import java.util.*;
import org.littletonrobotics.junction.Logger;

/**
 * Phoenix 27.0 device-specific fault words. Preserve raw words and unknown bits for comparison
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

  static final Map<String, java.util.function.Function<TalonFX, StatusSignal<Boolean>>>
      TALON_SIGNALS =
          Map.ofEntries(
              Map.entry("Hardware", d -> d.getFault_Hardware(false)),
              Map.entry("ProcTemp", d -> d.getFault_ProcTemp(false)),
              Map.entry("DeviceTemp", d -> d.getFault_DeviceTemp(false)),
              Map.entry("Undervoltage", d -> d.getFault_Undervoltage(false)),
              Map.entry("BootDuringEnable", d -> d.getFault_BootDuringEnable(false)),
              Map.entry("UnlicensedFeatureInUse", d -> d.getFault_UnlicensedFeatureInUse(false)),
              Map.entry("BridgeBrownout", d -> d.getFault_BridgeBrownout(false)),
              Map.entry("RemoteSensorReset", d -> d.getFault_RemoteSensorReset(false)),
              Map.entry("MissingDifferentialFX", d -> d.getFault_MissingDifferentialFX(false)),
              Map.entry("RemoteSensorPosOverflow", d -> d.getFault_RemoteSensorPosOverflow(false)),
              Map.entry("OverSupplyV", d -> d.getFault_OverSupplyV(false)),
              Map.entry("UnstableSupplyV", d -> d.getFault_UnstableSupplyV(false)),
              Map.entry("ReverseHardLimit", d -> d.getFault_ReverseHardLimit(false)),
              Map.entry("ForwardHardLimit", d -> d.getFault_ForwardHardLimit(false)),
              Map.entry("ReverseSoftLimit", d -> d.getFault_ReverseSoftLimit(false)),
              Map.entry("ForwardSoftLimit", d -> d.getFault_ForwardSoftLimit(false)),
              Map.entry("MissingSoftLimitRemote", d -> d.getFault_MissingSoftLimitRemote(false)),
              Map.entry("MissingHardLimitRemote", d -> d.getFault_MissingHardLimitRemote(false)),
              Map.entry("RemoteSensorDataInvalid", d -> d.getFault_RemoteSensorDataInvalid(false)),
              Map.entry("FusedSensorOutOfSync", d -> d.getFault_FusedSensorOutOfSync(false)),
              Map.entry("StatorCurrLimit", d -> d.getFault_StatorCurrLimit(false)),
              Map.entry("SupplyCurrLimit", d -> d.getFault_SupplyCurrLimit(false)),
              Map.entry("UsingFusedCANcoderWhileUnlicensed",
                  d -> d.getFault_UsingFusedCANcoderWhileUnlicensed(false)),
              Map.entry("FollowerMissingLeader", d -> d.getFault_FollowerMissingLeader(false)),
              Map.entry("StaticBrakeDisabled", d -> d.getFault_StaticBrakeDisabled(false)),
              Map.entry("RotorFault1", d -> d.getFault_RotorFault1(false)),
              Map.entry("RotorFault2", d -> d.getFault_RotorFault2(false)));

  static Phoenix named(TalonFX d) {
    var signals = new LinkedHashMap<String, StatusSignal<Boolean>>();
    TALON_SIGNALS.forEach((label, get) -> signals.put(label, get.apply(d)));
    return new Phoenix(Device.TALON, signals);
  }

  static final Map<String, java.util.function.Function<Pigeon2, StatusSignal<Boolean>>>
      PIGEON_SIGNALS =
          Map.ofEntries(
              Map.entry("Hardware", d -> d.getFault_Hardware(false)),
              Map.entry("Undervoltage", d -> d.getFault_Undervoltage(false)),
              Map.entry("BootDuringEnable", d -> d.getFault_BootDuringEnable(false)),
              Map.entry("UnlicensedFeatureInUse", d -> d.getFault_UnlicensedFeatureInUse(false)),
              Map.entry("BootupAccelerometer", d -> d.getFault_BootupAccelerometer(false)),
              Map.entry("BootupGyroscope", d -> d.getFault_BootupGyroscope(false)),
              Map.entry("BootupMagnetometer", d -> d.getFault_BootupMagnetometer(false)),
              Map.entry("BootIntoMotion", d -> d.getFault_BootIntoMotion(false)),
              Map.entry("DataAcquiredLate", d -> d.getFault_DataAcquiredLate(false)),
              Map.entry("LoopTimeSlow", d -> d.getFault_LoopTimeSlow(false)),
              Map.entry("SaturatedMagnetometer", d -> d.getFault_SaturatedMagnetometer(false)),
              Map.entry("SaturatedAccelerometer", d -> d.getFault_SaturatedAccelerometer(false)),
              Map.entry("SaturatedGyroscope", d -> d.getFault_SaturatedGyroscope(false)));

  static Phoenix named(Pigeon2 d) {
    var signals = new LinkedHashMap<String, StatusSignal<Boolean>>();
    PIGEON_SIGNALS.forEach((label, get) -> signals.put(label, get.apply(d)));
    return new Phoenix(Device.PIGEON, signals);
  }

  static final Map<String, java.util.function.Function<CANcoder, StatusSignal<Boolean>>>
      ENCODER_SIGNALS =
          Map.ofEntries(
              Map.entry("Hardware", d -> d.getFault_Hardware(false)),
              Map.entry("Undervoltage", d -> d.getFault_Undervoltage(false)),
              Map.entry("BootDuringEnable", d -> d.getFault_BootDuringEnable(false)),
              Map.entry("UnlicensedFeatureInUse", d -> d.getFault_UnlicensedFeatureInUse(false)),
              Map.entry("BadMagnet", d -> d.getFault_BadMagnet(false)));

  static Phoenix named(CANcoder d) {
    var signals = new LinkedHashMap<String, StatusSignal<Boolean>>();
    ENCODER_SIGNALS.forEach((label, get) -> signals.put(label, get.apply(d)));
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
          "FollowerMissingLeader",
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
