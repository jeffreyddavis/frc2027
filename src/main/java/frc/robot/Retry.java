package frc.robot;

import java.util.concurrent.*;
import java.util.function.BooleanSupplier;

/** Retry independent configuration writes away from the scheduler. Remove each successful write. */
final class Retry implements AutoCloseable {
  private final ConcurrentMap<String, BooleanSupplier> pending = new ConcurrentHashMap<>();
  private final ScheduledExecutorService worker =
      Executors.newSingleThreadScheduledExecutor(
          Thread.ofPlatform().daemon().name("CAN configuration").factory());

  private final ConcurrentMap<String, BooleanSupplier> finalizers = new ConcurrentHashMap<>(),
      due = new ConcurrentHashMap<>();

  void afterConfiguration(String name, BooleanSupplier action) {
    finalizers.put(name, action);
    due.put(name, action);
  }

  void add(String device, BooleanSupplier action) {
    due.putAll(finalizers);
    pending.put(device, action);
  }

  void start() {
    worker.scheduleWithFixedDelay(this::attempt, 0, 1, TimeUnit.SECONDS);
  }

  void attempt() {
    runPending(pending);
    if (pending.isEmpty()) runPending(due);
  }

  private static void runPending(ConcurrentMap<String, BooleanSupplier> pending) {
    pending.forEach(
        (name, action) -> {
          try {
            if (action.getAsBoolean()) pending.remove(name, action);
          } catch (RuntimeException | LinkageError e) {
            System.err.println(name + " " + e);
          }
        });
  }

  String remaining() {
    var names = new java.util.TreeSet<>(pending.keySet());
    if (names.isEmpty()) names.addAll(due.keySet());
    return String.join(", ", names);
  }

  public void close() {
    worker.shutdownNow();
    worker.close();
  }
}
