package frc.robot;

import static org.junit.jupiter.api.Assertions.*;

import org.junit.jupiter.api.Test;
import org.wpilib.math.kinematics.ChassisVelocities;

class CorrectionTest {
  @Test
  void feedbackMayCancelFeedforwardImmediately() throws Exception {
    var v = new Correction().apply(RobotTest.sim(), 1, new ChassisVelocities(-.5, 0, 0), .5, 0);
    assertEquals(0, .5 + v.vx, 1e-10);
  }

  @Test
  void brakingDistance() throws Exception {
    var c = RobotConfig.parse(RobotConfig.SIM + "\nacceleration=2\nbraking=8", null);
    var v = new ChassisVelocities();
    for (int i = 0; i < 150; i++)
      v = Drive.limit(c, v, new ChassisVelocities(c.speed(), 0, 0), .02);
    assertEquals(c.speed(), v.vx, 1e-8);
    double distance = 0;
    for (int i = 0; i < 150; i++) {
      var next = Drive.limit(c, v, new ChassisVelocities(), .02);
      distance += (v.vx + next.vx) * .01;
      v = next;
    }
    double expected = c.speed() * c.speed() / 16;
    assertEquals(expected, distance, .1 * expected);
    assertEquals(0, v.vx, 1e-9);
  }

  @Test
  void limitsVectorButStopsImmediately() throws Exception {
    var c = RobotTest.sim();
    var f = new Correction();
    var v = f.apply(c, 1, new ChassisVelocities(3, 4, 2));
    assertEquals(.06, Math.hypot(v.vx, v.vy), 1e-9);
    assertEquals(.12, v.omega, 1e-9);
    v = f.apply(c, 1.01, new ChassisVelocities());
    assertEquals(0, Math.hypot(v.vx, v.vy));
    assertEquals(0, v.omega);
  }
}
