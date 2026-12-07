package frc.robot;

import java.util.concurrent.*;
import java.util.function.BooleanSupplier;

/** Retry independent configuration writes away from the scheduler. Remove each successful write. */
final class Retry implements AutoCloseable {
  private final ConcurrentMap<String, BooleanSupplier> pending = new ConcurrentHashMap<>();
  private final ScheduledExecutorService worker =
      Executors.newSingleThreadScheduledExecutor(
          Thread.ofPlatform().daemon().name("CAN configuration").factory());

  void add(String device, BooleanSupplier action) {
    pending.put(device, action);
  }

  void start() {
    worker.scheduleWithFixedDelay(this::attempt, 0, 1, TimeUnit.SECONDS);
  }

  void attempt() {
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
    return String.join(", ", new java.util.TreeSet<>(pending.keySet()));
  }

  public void close() {
    worker.shutdownNow();
    worker.close();
  }
}
