package frc.robot;

import org.wpilib.math.geometry.*;

interface QuestIO {
  void read(QuestSource.QuestInputs in, double now, Transform3d mount);

  void push(Pose3d pose);

  static QuestIO open() {
    for (String name : new String[] {"QuestIOVendored", "QuestIOVendordep"}) {
      try {
        return Class.forName("frc.robot." + name)
            .asSubclass(QuestIO.class)
            .getDeclaredConstructor()
            .newInstance();
      } catch (ClassNotFoundException absent) {
        continue;
      } catch (ReflectiveOperationException | LinkageError e) {
        System.err.println(e);
        break;
      }
    }
    return new QuestIODisconnected();
  }
}

final class QuestIODisconnected implements QuestIO {
  public void read(QuestSource.QuestInputs in, double now, Transform3d mount) {
    in.connected = false;
    in.tracking = false;
    in.times = new double[0];
  }

  public void push(Pose3d pose) {}
}
