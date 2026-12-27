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
    boolean selectedPad = false;
    boolean aligned = false, preset = false, manual = false;
    var fieldRobot = new TreeMap<Long, double[]>();
    var fms = new TreeMap<Long, Boolean>();
    var active = new TreeMap<Long, Boolean>();
    var held = new TreeMap<Long, Boolean>();
    List<String> selections = new ArrayList<>();
    String seed = "", symmetry = "";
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
      if ((root + "Driver/Selected").equals(name) && record.getString().equals("Xbox USB 1"))
        selectedPad = true;
      if ("/Setup/Symmetry".equals(name)) symmetry = record.getString();
      if ("/DriverStation/FMSAttached".equals(name))
        fms.put(record.getTimestamp(), record.getBoolean());
      if ((root + "Test/Active").equals(name))
        active.put(record.getTimestamp(), record.getBoolean());
      if ("/Xbox/Buttons".equals(name))
        held.put(record.getTimestamp(), (record.getInteger() & 2) != 0);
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
      if ((root + "Dashboard/SelectedAuto").equals(name)) selections.add(record.getString());
      if ((root + "Align/Outcome").equals(name) && record.getString().equals("SUCCESS"))
        aligned = true;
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
      boolean dashboard = (root + "Dashboard/Field/Robot").equals(name);
      if (!dashboard && !(prefix + "Pose").equals(name) && !(prefix + "Limited").equals(name))
        continue;
      // Pose2d and ChassisVelocities each serialize three little-endian SI doubles.
      ByteBuffer b = ByteBuffer.wrap(record.getRaw()).order(ByteOrder.LITTLE_ENDIAN);
      double[] xyz = {b.getDouble(), b.getDouble(), b.getDouble()};
      if (b.hasRemaining() || !Arrays.stream(xyz).allMatch(Double::isFinite))
        throw new AssertionError("Invalid " + name);
      if (dashboard) {
        fieldRobot.put(record.getTimestamp(), xyz);
        continue;
      }
      if (name.endsWith("Pose")) {
        preset |= Math.abs(xyz[1] - 4) < 1e-6;
        manual |= Math.abs(xyz[1] - 3) < 1e-6;
      }
      if (repeat && enables == 2 && enabled && name.endsWith("Pose") && Double.isNaN(repeatStart))
        repeatStart = xyz[0];
      (name.endsWith("Pose") ? result.pose : result.velocity).put(record.getTimestamp(), xyz);
    }
    compare("blue-wall dashboard", result.pose, fieldRobot);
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
    // Older recordings predate the setup field and always used rotational symmetry.
    if (symmetry.isEmpty() && System.getProperty("expectedSymmetry") == null)
      symmetry = "ROTATIONAL";
    boolean mirrored = symmetry.equals("MIRRORED");
    if (!symmetry.equals(System.getProperty("expectedSymmetry", symmetry)))
      throw new AssertionError("Unexpected field symmetry " + symmetry);
    System.out.println("Recorded field symmetry " + symmetry);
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
    if (Boolean.parseBoolean(System.getenv("FRC_ALIGN_DEMO"))) {
      // WPILOG can write changes in either order within a cycle.
      boolean locked = false;
      var times = new TreeSet<>(fms.keySet());
      times.addAll(active.keySet());
      times.addAll(held.keySet());
      for (long time : times) {
        if (!fms.floorEntry(time).getValue()) continue;
        if (active.floorEntry(time).getValue()) throw new AssertionError("Test active under FMS");
        var before = active.lowerEntry(time);
        if (before != null && before.getValue() && held.floorEntry(time).getValue()) locked = true;
      }
      if (!locked) throw new AssertionError("Expected Utility to stop on FMS attach with B held");
      String file = "Test - Forward 0.5m";
      System.out.println(
          "Selections "
              + selections
              + " aligned "
              + aligned
              + " preset "
              + preset
              + " manual "
              + manual);
      if (!String.join("|", selections).contains(file + "||" + file)
          || !aligned
          || !preset
          || !manual
          || !seed.equals("MANUAL")
          || Math.abs(firstEnd - 2.5) > .04
          || Math.abs(pose[1] - 2) > .04
          || Arrays.stream(v).anyMatch(x -> x != 0))
        throw new AssertionError("Selection, placement or alignment failed");
      return result;
    }
    if (Boolean.parseBoolean(System.getenv("FRC_SIM_OFFSET"))) {
      System.out.println("Cross-track Y " + startY + " -> " + endY);
      if (!(Math.abs(startY - 2.3) < .03 && Math.abs(endY - 2) < .035))
        throw new AssertionError("No lateral convergence");
    }
    if (Boolean.parseBoolean(System.getenv("FRC_NO_PLANNER"))) {
      if (!selectedPad
          || active.containsValue(true)
          || !sawPath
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
        || Math.abs(pose[1] - (red && !mirrored ? 6.07 : 2)) > .04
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

  static Map<Long, String> strings(String path, String key) throws Exception {
    var result = new TreeMap<Long, String>();
    int entry = -1;
    for (var r : new DataLogReader(path)) {
      if (r.isStart() && r.getStartData().name.equals(key)) entry = r.getStartData().entry;
      else if (r.getEntry() == entry) result.put(r.getTimestamp(), r.getString());
    }
    return result;
  }

  static List<Long> cycles(String path) throws Exception {
    int stamp = -1;
    var times = new ArrayList<Long>();
    for (var r : new DataLogReader(path)) {
      if (r.isStart() && r.getStartData().name.equals("/Timestamp")) stamp = r.getStartData().entry;
      else if (r.getEntry() == stamp) times.add(r.getInteger());
    }
    if (times.isEmpty() || times.getLast() < 0) throw new AssertionError("Missing cycle timestamps");
    return times;
  }

  public static void main(String[] args) throws Exception {
    if (!cycles(args[0]).equals(cycles(args[1])))
      throw new AssertionError("Replay cycle timestamps differ (including final cycle)");
    if (Boolean.parseBoolean(System.getenv("FRC_INVALID_CONFIG"))) {
      for (int i = 0; i < 2; i++) {
        String root = i == 0 ? "/RealOutputs/" : "/ReplayOutputs/";
        if (strings(args[i], "/Setup/Properties").values().stream()
                .noneMatch(v -> v.contains("driverStickTypo=true"))
            || strings(args[i], root + "Configuration/Error").values().stream()
                .noneMatch(v -> v.contains("Unexpected settings") && v.contains("driverStickTypo")))
          throw new AssertionError("Missing startup setting or parse error " + root);
      }
      System.out.println("Invalid profile and startup error preserved in replay");
      return;
    }
    var names = strings(args[0], "/RealOutputs/Dashboard/SelectedAuto");
    if (names.isEmpty() || !names.equals(strings(args[1], "/ReplayOutputs/Dashboard/SelectedAuto")))
      throw new AssertionError("Dashboard selection diverged");
    Result a = read(args[0], "/RealOutputs/Drive/"), b = read(args[1], "/ReplayOutputs/Drive/");
    compare("pose", a.pose, b.pose);
    compare("velocity", a.velocity, b.velocity);
  }
}
