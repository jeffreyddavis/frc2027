package frc.robot;

import java.util.*;
import org.littletonrobotics.junction.Logger;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.util.Alert;

final class Disagreement {
  record Sample(double time, double distance, double degrees) {}

  private final Deque<Sample> samples = new ArrayDeque<>();

  void add(String name, double now, Pose2d a, Pose2d b) {
    var delta = a.minus(b);
    var s =
        new Sample(
            now, delta.getTranslation().getNorm(), Math.abs(delta.getRotation().getDegrees()));
    samples.add(s);
    Logger.recordOutput("Vision/Disagreement/" + name, new double[] {s.distance, s.degrees});
  }

  static double median(double[] v) {
    Arrays.sort(v);
    return (v[v.length / 2] + v[(v.length - 1) / 2]) / 2;
  }

  boolean report(String name, double now) {
    while (!samples.isEmpty() && samples.getFirst().time < now - 5) samples.removeFirst();
    boolean bad =
        !samples.isEmpty()
            && (median(samples.stream().mapToDouble(Sample::distance).toArray()) > .15
                || median(samples.stream().mapToDouble(Sample::degrees).toArray()) > 5);
    Notices.show("Mount-" + name, "Check calibration and mounts " + name, bad, Alert.Level.LOW);
    return bad;
  }
}
