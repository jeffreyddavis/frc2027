package frc.robot;

import java.nio.*;
import java.util.*;
import org.wpilib.datalog.DataLogReader;

/** WPILOG only stores changes. Compare both signals at every change in either stream. */
public final class CheckLog {
  record Result(NavigableMap<Long, double[]> pose, NavigableMap<Long, double[]> velocity) {}

  static Result read(String path, String prefix) throws Exception {
    Map<Integer, String> names = new HashMap<>();
    String root = prefix.substring(0, prefix.length() - "Drive/".length());
    boolean sawPath = false, sawTarget = false, selectedDisabled = false, enabled = false;
    String seed = "";
    boolean repeat = Boolean.parseBoolean(System.getenv("FRC_REPEAT_AUTO"));
    double repeatStart = Double.NaN, repeatEnd = Double.NaN;
    int enables = 0;
    double firstEnd = Double.NaN, startY = Double.NaN, endY = Double.NaN;
    Result result = new Result(new TreeMap<>(), new TreeMap<>());
    for (var record : new DataLogReader(path)) {
      if (record.isStart()) {
        var data = record.getStartData();
        names.put(data.entry, data.name);
        continue;
      }
      String name = names.get(record.getEntry());
      if ("/DriverStation/Enabled".equals(name)) {
        boolean next = record.getBoolean();
        if (next && !enabled) {
          if (enables == 0) startY = result.pose.lastEntry().getValue()[1];
          enables++;
        }
        if (enabled && !next && enables == 1) endY = result.pose.lastEntry().getValue()[1];
        if (enabled && !next && enables == 1) firstEnd = result.pose.lastEntry().getValue()[0];
        if (repeat && enabled && !next && enables == 2)
          repeatEnd = result.pose.lastEntry().getValue()[0];
        enabled = next;
      }
      if ((root + "Pose/SelectedAuto").equals(name)
          && !enabled
          && record.getString().equals("Test - Forward 0.5m")) selectedDisabled = true;
      if ((root + "Pose/SeedState").equals(name) && !record.getString().equals("UNSEEDED")) {
        seed = record.getString();
        if (seed.equals("VISION") && enables > 0)
          throw new AssertionError("Expected disabled vision seed");
      }
      if ((root + "Auto/Trajectory").equals(name) && record.getSize() > 0) sawPath = true;
      if ((root + "Auto/TargetPose").equals(name)) sawTarget = true;
      if (!(prefix + "Pose").equals(name) && !(prefix + "Limited").equals(name)) continue;
      // Pose2d and ChassisVelocities each serialize three little-endian SI doubles.
      ByteBuffer b = ByteBuffer.wrap(record.getRaw()).order(ByteOrder.LITTLE_ENDIAN);
      double[] xyz = {b.getDouble(), b.getDouble(), b.getDouble()};
      if (repeat && enables == 2 && enabled && name.endsWith("Pose") && Double.isNaN(repeatStart))
        repeatStart = xyz[0];
      if (b.hasRemaining() || !Arrays.stream(xyz).allMatch(Double::isFinite))
        throw new AssertionError("Invalid " + name);
      (name.endsWith("Pose") ? result.pose : result.velocity).put(record.getTimestamp(), xyz);
    }
    double[] pose = result.pose.lastEntry().getValue(), v = result.velocity.lastEntry().getValue();
    double peak = result.velocity.values().stream().mapToDouble(a -> a[0]).max().orElseThrow();
    System.out.println(
        prefix
            + " final pose "
            + Arrays.toString(pose)
            + " peak vx "
            + peak
            + " final velocity "
            + Arrays.toString(v));
    boolean red = Boolean.parseBoolean(System.getenv("FRC_SIM_RED"));
    double turn = Math.IEEEremainder(pose[2] - (red ? Math.PI : 0), 2 * Math.PI);
    String expected =
        Boolean.parseBoolean(System.getenv("FRC_SIM_VISION")) ? "VISION" : "AUTO_FALLBACK";
    System.out.println(
        "Seed "
            + seed
            + ", first auto end "
            + firstEnd
            + ", disabled selection "
            + selectedDisabled);
    if (Boolean.parseBoolean(System.getenv("FRC_SIM_OFFSET"))) {
      System.out.println("Cross-track Y " + startY + " -> " + endY);
      if (!(Math.abs(startY - 2.3) < .03 && Math.abs(endY - 2) < .035))
        throw new AssertionError("No lateral convergence");
    }
    if (Boolean.parseBoolean(System.getenv("FRC_NO_PLANNER"))) {
      if (!sawPath
          || !sawTarget
          || enables != (repeat ? 4 : 3)
          || Math.abs(firstEnd) > .001
          || Math.abs(pose[0] - .5) > .04
          || turn < .1
          || Arrays.stream(v).anyMatch(x -> x != 0))
        throw new AssertionError("Standalone checkout failed");
      return result;
    }
    if (repeat) {
      System.out.println("Repeat X " + repeatStart + " -> " + repeatEnd);
      if (!(Math.abs(repeatStart - 2) < .04 && Math.abs(repeatEnd - 2.5) < .04))
        throw new AssertionError("Second run did not restart and finish");
    }
    if (!sawPath
        || !sawTarget
        || !selectedDisabled
        || !seed.equals(expected)
        || enables != (repeat ? 4 : 3)
        || !Double.isFinite(firstEnd)
        || Math.abs(firstEnd - (red ? 14.04 : 2.5)) > .04
        || Math.abs(pose[0] - firstEnd - (red ? -.5 : .5)) > .04
        || Math.abs(pose[1] - (red ? 6.07 : 2)) > .04
        || turn < .1
        || peak < .2
        || Arrays.stream(v).anyMatch(x -> x != 0)) throw new AssertionError("Checkout failed");
    return result;
  }

  static void compare(String name, NavigableMap<Long, double[]> a, NavigableMap<Long, double[]> b) {
    var times = new TreeSet<>(a.keySet());
    times.addAll(b.keySet());
    for (long time : times) {
      var left = a.floorEntry(time);
      var right = b.floorEntry(time);
      if (left == null || right == null) throw new AssertionError(name + " missing at " + time);
      for (int i = 0; i < 3; i++) {
        // Rotation2d reconstruction can change roundoff and produce an extra change record.
        if (Math.abs(left.getValue()[i] - right.getValue()[i]) > 1e-9)
          throw new AssertionError(
              name
                  + " diverged at "
                  + time
                  + " component "
                  + i
                  + " "
                  + left.getValue()[i]
                  + " vs "
                  + right.getValue()[i]);
      }
    }
    System.out.println(name + " matched at " + times.size() + " change timestamps");
  }

  static long lastCycle(String path) throws Exception {
    int stamp = -1;
    long last = -1;
    for (var r : new DataLogReader(path)) {
      if (r.isStart() && r.getStartData().name.equals("/Timestamp")) stamp = r.getStartData().entry;
      else if (r.getEntry() == stamp) last = r.getInteger();
    }
    if (last < 0) throw new AssertionError("Missing cycle timestamps");
    return last;
  }

  public static void main(String[] args) throws Exception {
    if (lastCycle(args[0]) != lastCycle(args[1]))
      throw new AssertionError("Replay lost the final cycle");
    Result a = read(args[0], "/RealOutputs/Drive/"), b = read(args[1], "/ReplayOutputs/Drive/");
    compare("pose", a.pose, b.pose);
    compare("velocity", a.velocity, b.velocity);
  }
}
