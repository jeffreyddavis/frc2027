package frc.robot;

import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.wpilog.WPILOGReader;

/**
 * AdvantageKit 27.0.0-beta-1 fills the last table but returns whether another record follows. Logger
 * exits immediately on false. Deliver that advanced table exactly once. Recheck on upgrade.
 */
final class CompleteReplay extends WPILOGReader {
  private boolean done;

  CompleteReplay(String path) {
    super(path);
  }

  @Override
  public boolean updateTable(LogTable table) {
    if (done) return false;
    long previous = table.getTimestampNanos();
    done = !super.updateTable(table);
    return !done || table.getTimestampNanos() > previous;
  }
}
