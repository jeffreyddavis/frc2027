// Adapted from PathPlanner GraphController, copyright 2022 Michael Jansen.
// See third_party/pathplanner/LICENSE. Keep the pinned GraphFollower binary interface.
package com.pathplanner.lib.path2;

import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.trajectory.PathPlannerTrajectoryState;
import java.util.*;
import java.util.function.*;
import org.wpilib.math.geometry.*;
import org.wpilib.math.kinematics.ChassisVelocities;

/**
 * Retain graph branching, events, handoff and setpoint generation. Track the active segment with a
 * bounded lookahead and field pose feedback before wheel feedforward.
 */
public class GraphController {
  public static final double PERIOD_SECONDS = .02;

  public record Target(GraphWaypoint waypoint, double handoffDistanceMeters) {
    Translation2d position() {
      return waypoint.position();
    }
  }

  @FunctionalInterface
  public interface Guard {
    ChassisVelocities apply(Pose2d target, ChassisVelocities velocity, GraphWaypoint waypoint);
  }

  public static Guard guard = (p, v, w) -> v;
  public static Consumer<Pose2d> logTarget = p -> {};
  private final PPHolonomicDriveController feedback =
      new PPHolonomicDriveController(new PIDConstants(5, 0, 0), new PIDConstants(5, 0, 0));
  private List<Target> nodes;
  private int index;
  private Translation2d from;
  private Rotation2d held;
  private final double metres, radians;
  private double omega;
  private boolean finished;

  public GraphController(
      List<Target> nodes,
      double metres,
      double radians,
      Pose2d pose,
      ChassisVelocities speeds,
      boolean first) {
    this.nodes = List.copyOf(nodes);
    this.metres = metres;
    this.radians = radians;
    index = first || nodes.size() == 1 ? 0 : 1;
    from = first ? pose.getTranslation() : nodes.getFirst().position();
    held = pose.getRotation();
    omega = speeds.omega;
    feedback.reset(pose, speeds);
  }

  public int getTargetWaypointIndex() {
    return index;
  }

  public List<Target> getWaypoints() {
    return nodes;
  }

  public void setWaypoints(List<Target> next) {
    nodes = List.copyOf(next);
    finished = false;
  }

  public boolean isFinished() {
    return finished && index == nodes.size() - 1;
  }

  private Rotation2d heading(Pose2d pose, GraphWaypoint w) {
    if (w.pointTowardsTarget() != null) {
      var delta = w.pointTowardsTarget().minus(pose.getTranslation());
      return delta.getNorm() < 1e-9
          ? pose.getRotation()
          : delta.getAngle().orElseThrow().plus(w.pointTowardsRotationOffset());
    }
    for (int i = index; i < nodes.size(); i++)
      if (nodes.get(i).waypoint().rotation() != null) return nodes.get(i).waypoint().rotation();
    return held;
  }

  private double progress(Translation2d p, Translation2d end) {
    var line = end.minus(from);
    double length = line.getNorm();
    if (length < 1e-9) return 0;
    var delta = p.minus(from);
    return (delta.getX() * line.getX() + delta.getY() * line.getY()) / length;
  }

  public ChassisVelocities calculate(Pose2d pose, ChassisVelocities measured) {
    var p = pose.getTranslation();
    var node = nodes.get(index);
    var end = node.position();
    if (index + 1 < nodes.size()
        && (end.getDistance(p) <= node.handoffDistanceMeters()
            || (end.getDistance(from) > 1e-6
                && progress(p, end) > end.getDistance(from) - node.handoffDistanceMeters()))) {
      from = end;
      held = pose.getRotation();
      node = nodes.get(++index);
      end = node.position();
    }
    var w = node.waypoint();
    var yaw = heading(pose, w);
    finished =
        end.getDistance(p) <= metres
            && Math.abs(yaw.minus(pose.getRotation()).getRadians()) <= radians;
    double length = end.getDistance(from),
        along = Math.clamp(progress(p, end), 0, length),
        max = w.maxVelocityMPS();
    // P=5 turns a max/5 metre lookahead into the requested cruise speed.
    var nearest = length < 1e-9 ? end : from.interpolate(end, along / length);
    var aim = length < 1e-9 ? end : from.interpolate(end, Math.min(1, (along + max / 5) / length));
    var state = new PathPlannerTrajectoryState();
    state.pose = new Pose2d(aim, yaw);
    state.fieldSpeeds = new ChassisVelocities();
    logTarget.accept(state.pose);
    var v = feedback.calculateRobotRelativeSpeeds(pose, state);
    double speed = Math.hypot(v.vx, v.vy), scale = speed > max ? max / speed : 1;
    double limit = w.maxAngularVelocityRadPerSec(),
        step = w.maxAngularAccelerationRadPerSecSq() * PERIOD_SECONDS;
    double goal = Math.clamp(v.omega, -limit, limit);
    // Shed speed immediately, including the braking portion of a reversal.
    double retained =
        Math.copySign(Math.clamp(Math.copySign(1, goal) * omega, 0, Math.abs(goal)), goal);
    omega = w.unprofiled() ? goal : Math.clamp(goal, retained - step, retained + step);
    var bounded =
        guard.apply(
            new Pose2d(nearest, yaw), new ChassisVelocities(v.vx * scale, v.vy * scale, omega), w);
    omega = bounded.omega;
    return bounded;
  }
}
