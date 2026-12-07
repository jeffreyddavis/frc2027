package frc.robot;

import com.ctre.phoenix6.hardware.*;
import java.util.*;

final class FaultNames {
  static void add(List<String> faults, String name, TalonFX device) {
    int before = faults.size();
    if (Boolean.TRUE.equals(device.getFault_Hardware().getValue())) faults.add(name + " Hardware");
    if (Boolean.TRUE.equals(device.getFault_ProcTemp().getValue())) faults.add(name + " ProcTemp");
    if (Boolean.TRUE.equals(device.getFault_DeviceTemp().getValue()))
      faults.add(name + " DeviceTemp");
    if (Boolean.TRUE.equals(device.getFault_Undervoltage().getValue()))
      faults.add(name + " Undervoltage");
    if (Boolean.TRUE.equals(device.getFault_BootDuringEnable().getValue()))
      faults.add(name + " BootDuringEnable");
    if (Boolean.TRUE.equals(device.getFault_UnlicensedFeatureInUse().getValue()))
      faults.add(name + " UnlicensedFeatureInUse");
    if (Boolean.TRUE.equals(device.getFault_BridgeBrownout().getValue()))
      faults.add(name + " BridgeBrownout");
    if (Boolean.TRUE.equals(device.getFault_RemoteSensorReset().getValue()))
      faults.add(name + " RemoteSensorReset");
    if (Boolean.TRUE.equals(device.getFault_MissingDifferentialFX().getValue()))
      faults.add(name + " MissingDifferentialFX");
    if (Boolean.TRUE.equals(device.getFault_RemoteSensorPosOverflow().getValue()))
      faults.add(name + " RemoteSensorPosOverflow");
    if (Boolean.TRUE.equals(device.getFault_OverSupplyV().getValue()))
      faults.add(name + " OverSupplyV");
    if (Boolean.TRUE.equals(device.getFault_UnstableSupplyV().getValue()))
      faults.add(name + " UnstableSupplyV");
    if (Boolean.TRUE.equals(device.getFault_ReverseHardLimit().getValue()))
      faults.add(name + " ReverseHardLimit");
    if (Boolean.TRUE.equals(device.getFault_ForwardHardLimit().getValue()))
      faults.add(name + " ForwardHardLimit");
    if (Boolean.TRUE.equals(device.getFault_ReverseSoftLimit().getValue()))
      faults.add(name + " ReverseSoftLimit");
    if (Boolean.TRUE.equals(device.getFault_ForwardSoftLimit().getValue()))
      faults.add(name + " ForwardSoftLimit");
    if (Boolean.TRUE.equals(device.getFault_MissingSoftLimitRemote().getValue()))
      faults.add(name + " MissingSoftLimitRemote");
    if (Boolean.TRUE.equals(device.getFault_MissingHardLimitRemote().getValue()))
      faults.add(name + " MissingHardLimitRemote");
    if (Boolean.TRUE.equals(device.getFault_RemoteSensorDataInvalid().getValue()))
      faults.add(name + " RemoteSensorDataInvalid");
    if (Boolean.TRUE.equals(device.getFault_FusedSensorOutOfSync().getValue()))
      faults.add(name + " FusedSensorOutOfSync");
    if (Boolean.TRUE.equals(device.getFault_StatorCurrLimit().getValue()))
      faults.add(name + " StatorCurrLimit");
    if (Boolean.TRUE.equals(device.getFault_SupplyCurrLimit().getValue()))
      faults.add(name + " SupplyCurrLimit");
    if (Boolean.TRUE.equals(device.getFault_UsingFusedCANcoderWhileUnlicensed().getValue()))
      faults.add(name + " UsingFusedCANcoderWhileUnlicensed");
    if (Boolean.TRUE.equals(device.getFault_StaticBrakeDisabled().getValue()))
      faults.add(name + " StaticBrakeDisabled");
    if (Boolean.TRUE.equals(device.getFault_RotorFault1().getValue()))
      faults.add(name + " RotorFault1");
    if (Boolean.TRUE.equals(device.getFault_RotorFault2().getValue()))
      faults.add(name + " RotorFault2");
    if (faults.size() == before)
      faults.add(name + " fault bits " + device.getFaultField().getValue());
  }

  static void add(List<String> faults, String name, CANcoder device) {
    int before = faults.size();
    if (Boolean.TRUE.equals(device.getFault_Hardware().getValue())) faults.add(name + " Hardware");
    if (Boolean.TRUE.equals(device.getFault_Undervoltage().getValue()))
      faults.add(name + " Undervoltage");
    if (Boolean.TRUE.equals(device.getFault_BootDuringEnable().getValue()))
      faults.add(name + " BootDuringEnable");
    if (Boolean.TRUE.equals(device.getFault_UnlicensedFeatureInUse().getValue()))
      faults.add(name + " UnlicensedFeatureInUse");
    if (Boolean.TRUE.equals(device.getFault_BadMagnet().getValue()))
      faults.add(name + " BadMagnet");
    if (faults.size() == before)
      faults.add(name + " fault bits " + device.getFaultField().getValue());
  }

  static void add(List<String> faults, String name, Pigeon2 device) {
    int before = faults.size();
    if (Boolean.TRUE.equals(device.getFault_Hardware().getValue())) faults.add(name + " Hardware");
    if (Boolean.TRUE.equals(device.getFault_Undervoltage().getValue()))
      faults.add(name + " Undervoltage");
    if (Boolean.TRUE.equals(device.getFault_BootDuringEnable().getValue()))
      faults.add(name + " BootDuringEnable");
    if (Boolean.TRUE.equals(device.getFault_UnlicensedFeatureInUse().getValue()))
      faults.add(name + " UnlicensedFeatureInUse");
    if (Boolean.TRUE.equals(device.getFault_BootupAccelerometer().getValue()))
      faults.add(name + " BootupAccelerometer");
    if (Boolean.TRUE.equals(device.getFault_BootupGyroscope().getValue()))
      faults.add(name + " BootupGyroscope");
    if (Boolean.TRUE.equals(device.getFault_BootupMagnetometer().getValue()))
      faults.add(name + " BootupMagnetometer");
    if (Boolean.TRUE.equals(device.getFault_BootIntoMotion().getValue()))
      faults.add(name + " BootIntoMotion");
    if (Boolean.TRUE.equals(device.getFault_DataAcquiredLate().getValue()))
      faults.add(name + " DataAcquiredLate");
    if (Boolean.TRUE.equals(device.getFault_LoopTimeSlow().getValue()))
      faults.add(name + " LoopTimeSlow");
    if (Boolean.TRUE.equals(device.getFault_SaturatedMagnetometer().getValue()))
      faults.add(name + " SaturatedMagnetometer");
    if (Boolean.TRUE.equals(device.getFault_SaturatedAccelerometer().getValue()))
      faults.add(name + " SaturatedAccelerometer");
    if (Boolean.TRUE.equals(device.getFault_SaturatedGyroscope().getValue()))
      faults.add(name + " SaturatedGyroscope");
    if (faults.size() == before)
      faults.add(name + " fault bits " + device.getFaultField().getValue());
  }
}
